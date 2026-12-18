/* ============================================================================
 * MAG160Core 热成像 → ESP32-S31 → STM32F103 + ILI9341
 *
 * 数据流：
 *   USB Bulk 取帧(160×120 raw16)
 *     → FFC 快门校正
 *     → 1%~99% 百分位拉伸归一化
 *     → 256 色伪彩索引（铁红）
 *     → 叠加最高/最低温十字与温度数字
 *     → 按行打包(6B 头 + 160B 索引, 共 166B) 经 UART 发给 STM32
 *
 * STM32 端负责查调色板、160×120 原生 1:1 居中写 ILI9341。
 * 采用 8bit 索引而非 RGB565，是为了让链路带宽减半：
 *   160×120 索引 = 19200 B/帧，4.5Mbps 下约 44ms；
 *   若传 240×180 RGB565 要 86400 B/帧，只有约 4fps，必然丢帧。
 *
 * 相对参考工程 STM-ESP-MAG160 的唯一改动：物理层 SPI -> UART，
 * 包格式/索引语义/测温/伪彩/FFC 全部照搬，不降采样、不重造协议。
 *
 * 温度读数说明：绝对值仍有 ±1℃ 量级误差（原厂每机标定系数 a、b 拿不到），
 * 相对温差和极值位置可信，不可用于计量场合。
 * ========================================================================== */

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "driver/gpio.h"

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "usb/usb_host.h"
#include "usb/usb_helpers.h"

#include "link_uart.h"
#include "uart_link.h"
#include "temp_glyphs_small.h"
#include "temp_lut.h"
#include "thermal_preview.h"
#include "web_monitor.h"
#include "guard.h"

static const char *TAG = "THERMAL";

/* ---------------- MAG160 USB Bulk 协议常量 ---------------- */

#define MAG160_VID              0x833C
#define MAG160_PID_1            0x0001
#define MAG160_PID_2            0x0002

#define EP_CMD_OUT              0x03
#define EP_CMD_IN               0x82
#define EP_IMG_IN               0x81

#define CMD_GET_PARAM1          0x6BB6B66BU
#define CMD_SET_SHUTTER         0x6BB6B672U
#define CMD_START_XFER          0x6BB6B673U
#define CMD_STOP_XFER           0x6BB6B674U

#define ACK_GET_PARAM1          0x5BB5B55BU

#define IMG_W                   160
#define IMG_H                   120
#define IMG_PIXELS              (IMG_W * IMG_H)
#define HDR_LEN                 28
#define TAIL_LEN                28
#define PAYLOAD_BYTES           (IMG_W * IMG_H * 2)
#define FRAME_PERIOD            (HDR_LEN + PAYLOAD_BYTES + TAIL_LEN)

#define FRAME_MAGIC_B0          0x1B
#define FRAME_MAGIC_B1          0xB1
#define FRAME_MAGIC_B2          0xB1
#define FRAME_MAGIC_B3          0x1B

#define TAIL_MAGIC_B0           0x1C
#define TAIL_MAGIC_B1           0xB1
#define TAIL_MAGIC_B2           0xB1
#define TAIL_MAGIC_B3           0x1B

#define STREAM_CHUNK            4096
#define COMMAND_PACKET_SIZE     8
#define PARAM1_RESPONSE_BYTES   64

#define PARAM1_RETRY_TIMES      6
#define PARAM1_RETRY_DELAY_MS   150

#define FFC_WARMUP_FRAMES       10
#define FFC_CAPTURE_FRAMES      5
#define FFC_INTERVAL_MS         30000

/* ---------------- 链路引脚（乐鑫 Core Board J2） ----------------
 * UART1 TX=GPIO38(J2-22) / RX=GPIO43(J2-17)，见 uart_link.c。
 * 按键沿用参考工程 IO56，若 Core Board 上该脚不可用可改。 */

/* 按键脚：原来是 56，但 GPIO56 是 I2S 的放音数据脚（DOUT，接 codec DSDIN），
 * 被这里配成输入上拉后 I2S 拿不到 56，放音写不进去、喇叭不出声（开机日志 gpio: conflict found for GPIO[56]）。
 * 现在改为 -1 = 不用按键（显示方向仍可由网页 dir 参数控制）；要恢复按键请换一个真正空闲的 GPIO。 */
#define LINK_PIN_KEY            (-1)    /* -1：禁用，把 GPIO56 让给 I2S 放音 */

/* ---------------- 温度校准 ---------------- */

/* 单点整体偏移，单位 0.1℃。测什么都偏高/偏低差不多度数时只改这一项。
 * 当前 0 = 不额外偏移，实测房间 25℃ 时读数 27~29℃，偏高约 2~4℃，
 * 需要时填 -25 左右（-2.5℃）再复测。 */
#define TEMP_CAL_OFF            0

/* 周期打极值日志：1 = 约 3 秒一条（标定用），0 = 约 30 秒一条 */
#define TEMP_CAL_LOG_FAST       0

/* ---------------- 百分位直方图 ---------------- */

#define HIST_BUCKETS            4096
#define HIST_SHIFT              4

/* ---------------- 叠加层 ---------------- */

#define OVL_MAX_CHARS           8
#define OVL_LABEL_W             (OVL_MAX_CHARS * TGS_W + 2)
#define OVL_LABEL_H             (TGS_H + 2)
#define CROSS_ARM               6
#define OVL_CROSS_SZ            (CROSS_ARM * 2 + 1)

/* 掩模取值：0 透明 / 1 黑描边 / 2 前景色 */
typedef struct {
    int16_t        x, y;
    uint16_t       w, h;
    const uint8_t *mask;
    uint8_t        fg_idx;      /* 索引值，STM32 端查表后自然变成对应颜色 */
} ovl_t;

/* ---------------- 运行上下文 ---------------- */

typedef struct {
    usb_host_client_handle_t client_hdl;
    usb_device_handle_t      dev_hdl;
    EventGroupHandle_t       events;
    uint32_t                 frame_count;
    volatile bool            stream_stop;
    bool                     ffc_capturing;
    bool                     ffc_done;
    bool                     ffc_initial_done;
    uint32_t                 ffc_captured;
    TickType_t               last_ffc_tick;
    uint8_t                  dev_addr;

    uint8_t *frame_buf;
    uint32_t frame_len;
    uint32_t magic_shift;
    bool     in_frame;

    /* 供发送端使用的最新一帧 */
    volatile bool     frame_ready;
    volatile uint32_t frame_seq;
} th_ctx_t;

/* ---------------- 静态缓冲（全部放 PSRAM） ---------------- */

static uint16_t *s_raw;        /* 原始帧           */
static uint16_t *s_corr;       /* FFC 校正后       */
static uint16_t *s_ffc_ref;    /* 参考帧           */
static uint32_t *s_ffc_sum;    /* 参考帧累加       */
static uint8_t  *s_idx;        /* 160×120 索引图（已镜像） */
static uint8_t  *s_rot;        /* 按方向旋转后的输出图 */
static uint16_t *s_hist;
/* 发送包缓冲改为整帧连续大缓冲 s_tx_frame（见 th_send_frame 上方） */

static uint32_t s_fpa_raw = 25000;
static bool     s_temp_ready;
static uint16_t s_ffc_ref_mean;

/* 极值点 */
typedef struct {
    int      x, y;
    uint16_t raw;
    int32_t  mc;      /* 0.01℃ */
    bool     valid;
} temp_point_t;

static temp_point_t s_pt_max, s_pt_min;

/* 叠加层 */
static uint8_t s_ovl_label_mask[2][OVL_LABEL_W * OVL_LABEL_H];
static uint8_t s_ovl_cross_mask[2][OVL_CROSS_SZ * OVL_CROSS_SZ];
static ovl_t   s_ovl[4];
static uint8_t s_ovl_len;


/* 事件位 */
#define EV_FFC_CLOSE   (1U << 0)
#define EV_FFC_OPEN    (1U << 1)

/* ---------------- 小工具 ---------------- */

static uint32_t th_read_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static const char *th_speed_name(usb_speed_t speed)
{
    switch (speed) {
    case USB_SPEED_LOW:  return "LOW";
    case USB_SPEED_FULL: return "FULL";
    case USB_SPEED_HIGH: return "HIGH";
    default:             return "?";
    }
}

static const char *th_xfer_status_name(usb_transfer_status_t st)
{
    switch (st) {
    case USB_TRANSFER_STATUS_COMPLETED: return "COMPLETED";
    case USB_TRANSFER_STATUS_ERROR:     return "ERROR";
    case USB_TRANSFER_STATUS_TIMED_OUT: return "TIMED_OUT";
    case USB_TRANSFER_STATUS_CANCELED:  return "CANCELED";
    case USB_TRANSFER_STATUS_STALL:     return "STALL";
    case USB_TRANSFER_STATUS_OVERFLOW:  return "OVERFLOW";
    case USB_TRANSFER_STATUS_SKIPPED:   return "SKIPPED";
    case USB_TRANSFER_STATUS_NO_DEVICE: return "NO_DEVICE";
    default:                            return "?";
    }
}

/* ---------------- 温度换算 ---------------- */

/* 双线性查表 T(raw, fpa)，返回 0.01℃。越界取端点，不外推。 */
static int32_t th_temp_mc(uint16_t raw, uint32_t fpa)
{
    int32_t rx, fx, ri, rf, fi, ff, a, b, c, d, top, bot, num;
    const int32_t den = TEMP_RAW_STEP * TEMP_FPA_STEP;

    rx = (int32_t)raw - TEMP_RAW_MIN;
    if (rx < 0) rx = 0;
    if (rx > (TEMP_RAW_N - 1) * TEMP_RAW_STEP) rx = (TEMP_RAW_N - 1) * TEMP_RAW_STEP;
    ri = rx / TEMP_RAW_STEP;
    rf = rx % TEMP_RAW_STEP;
    if (ri >= TEMP_RAW_N - 1) { ri = TEMP_RAW_N - 2; rf = TEMP_RAW_STEP; }

    fx = (int32_t)fpa - TEMP_FPA_MIN;
    if (fx < 0) fx = 0;
    if (fx > (TEMP_FPA_N - 1) * TEMP_FPA_STEP) fx = (TEMP_FPA_N - 1) * TEMP_FPA_STEP;
    fi = fx / TEMP_FPA_STEP;
    ff = fx % TEMP_FPA_STEP;
    if (fi >= TEMP_FPA_N - 1) { fi = TEMP_FPA_N - 2; ff = TEMP_FPA_STEP; }

    a = s_temp_lut[fi][ri];
    b = s_temp_lut[fi][ri + 1];
    c = s_temp_lut[fi + 1][ri];
    d = s_temp_lut[fi + 1][ri + 1];

    top = a * (TEMP_RAW_STEP - rf) + b * rf;
    bot = c * (TEMP_RAW_STEP - rf) + d * rf;
    num = top * (TEMP_FPA_STEP - ff) + bot * ff;

    return (num >= 0) ? ((num + den / 2) / den) : -((-num + den / 2) / den);
}

static int32_t th_temp_tenths(int32_t mc)
{
    int32_t t = (mc >= 0) ? ((mc + 5) / 10) : -((-mc + 5) / 10);
    return t + TEMP_CAL_OFF;
}

/* 格式化 "23.5" / "-3.2"，返回字符数 */
static int th_fmt_temp(char *buf, int32_t tenths)
{
    int n = 0;
    uint32_t a, ip, fp;

    if (tenths < 0) { buf[n++] = '-'; a = (uint32_t)(-tenths); }
    else            { a = (uint32_t)tenths; }

    ip = a / 10u;
    fp = a % 10u;

    if (ip >= 100u) buf[n++] = (char)('0' + (ip / 100u) % 10u);
    if (ip >= 10u)  buf[n++] = (char)('0' + (ip / 10u) % 10u);
    buf[n++] = (char)('0' + ip % 10u);
    buf[n++] = '.';
    buf[n++] = (char)('0' + fp);
    buf[n]   = '\0';
    return n;
}

/* ---------------- 极值查找 ---------------- */

static void th_find_extremes(const uint16_t *img, uint32_t fpa)
{
    uint32_t best_max = 0;
    uint32_t best_min = 0xFFFFFFFFu;
    int maxx = IMG_W / 2, maxy = IMG_H / 2;
    int minx = IMG_W / 2, miny = IMG_H / 2;

    /* 裁最外 14 圈：四角有成片非均匀区，不裁标记会钉在边缘伪影上 */
    const int MARGIN = 14;
    const int DIFF_LIMIT = 600;

    for (int y = MARGIN; y < IMG_H - MARGIN; y += 2) {
        const uint16_t *r0 = img + (uint32_t)(y - 1) * IMG_W;
        const uint16_t *r1 = img + (uint32_t)y * IMG_W;
        const uint16_t *r2 = img + (uint32_t)(y + 1) * IMG_W;
        for (int x = MARGIN; x < IMG_W - MARGIN; x += 2) {
            uint32_t s = (uint32_t)r0[x - 1] + r0[x] + r0[x + 1]
                       + (uint32_t)r1[x - 1] + r1[x] + r1[x + 1]
                       + (uint32_t)r2[x - 1] + r2[x] + r2[x + 1];
            uint32_t avg = s / 9u;
            int32_t dif = (int32_t)r1[x] - (int32_t)avg;

            if (dif < 0) dif = -dif;
            if (dif > DIFF_LIMIT) continue;      /* 孤立坏点 */

            if (s > best_max) { best_max = s; maxx = x; maxy = y; }
            if (s < best_min) { best_min = s; minx = x; miny = y; }
        }
    }

    s_pt_max.x = maxx; s_pt_max.y = maxy;
    s_pt_max.raw = (uint16_t)(best_max / 9u);
    s_pt_max.mc = th_temp_mc(s_pt_max.raw, fpa);
    s_pt_max.valid = true;

    s_pt_min.x = minx; s_pt_min.y = miny;
    s_pt_min.raw = (uint16_t)(best_min / 9u);
    s_pt_min.mc = th_temp_mc(s_pt_min.raw, fpa);
    s_pt_min.valid = true;
}

/* ---------------- 字模与掩模 ---------------- */

static int th_glyph_index(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    switch (c) {
    case '.':        return TGS_DOT;
    case '-':        return TGS_MINUS;
    case (char)0xB0: return TGS_DEG;
    case 'C':        return TGS_C;
    default:         return -1;
    }
}

static void th_mask_cross(uint8_t *mask)
{
    const int sz = OVL_CROSS_SZ;
    const int c  = CROSS_ARM;

    memset(mask, 0, (size_t)sz * sz);
    for (int i = 0; i < sz; i++) {
        mask[(uint32_t)c * sz + i] = 2;
        mask[(uint32_t)i * sz + c] = 2;
    }
}

/* 生成温度数字掩模：字符填 2，外围补一圈 1 当描边（否则亮色压亮底看不清） */
static void th_mask_label(uint8_t *mask, const uint8_t *idx, int n,
                          int *out_w, int *out_h)
{
    const int w = n * TGS_W + 2;
    const int h = TGS_H + 2;
    const int row_bytes = TGS_W / 8;      /* 8 宽 = 1 字节/行 */

    memset(mask, 0, (size_t)w * h);

    for (int k = 0; k < n; k++) {
        const uint8_t *g = s_temp_glyphs_sm[idx[k]];
        for (int r = 0; r < TGS_H; r++) {
            const uint8_t *src = g + (uint32_t)r * row_bytes;
            uint8_t *dst = mask + (uint32_t)(r + 1) * w + 1 + (uint32_t)k * TGS_W;
            for (int i = 0; i < TGS_W; i++) {
                if ((src[i >> 3] >> (7 - (i & 7))) & 1u) {
                    dst[i] = 2;
                }
            }
        }
    }

    /* 描边：凡是"本身透明但四邻有前景"的位置补 1 */
    for (int r = 0; r < h; r++) {
        for (int c = 0; c < w; c++) {
            if (mask[(uint32_t)r * w + c] == 2) continue;
            bool near = false;
            for (int dr = -1; dr <= 1 && !near; dr++) {
                for (int dc = -1; dc <= 1; dc++) {
                    int rr = r + dr, cc = c + dc;
                    if (rr < 0 || rr >= h || cc < 0 || cc >= w) continue;
                    if (mask[(uint32_t)rr * w + cc] == 2) { near = true; break; }
                }
            }
            if (near) mask[(uint32_t)r * w + c] = 1;
        }
    }

    *out_w = w;
    *out_h = h;
}

/* 给标签找个不压住另一个极值点的位置：优先右上，越界则翻转 */
static void th_place_label(int sx, int sy, int mw, int mh, int skip_x, int skip_y,
                           int *tx, int *ty)
{
    int x = sx + 8;
    int y = sy - mh - 4;

    if (x + mw > IMG_W) x = sx - mw - 8;
    if (x < 0) x = 0;
    if (y < 0) y = sy + 8;
    if (y + mh > IMG_H) y = IMG_H - mh;
    if (y < 0) y = 0;

    /* 和另一个极值点重叠就整体下移 */
    if (skip_x >= 0 && skip_y >= 0) {
        if (x < skip_x + 12 && x + mw > skip_x - 12 &&
            y < skip_y + 12 && y + mh > skip_y - 12) {
            y = sy + 8;
            if (y + mh > IMG_H) y = IMG_H - mh;
            if (y < 0) y = 0;
        }
    }

    *tx = x;
    *ty = y;
}

static void th_add_marker(int mi, int sx, int sy, int32_t tenths, uint8_t fg_idx,
                          int skip_x, int skip_y)
{
    char txt[12];
    uint8_t gidx[OVL_MAX_CHARS];
    int n, nc = 0, mw, mh, tx, ty;

    if (mi < 0 || mi > 1) return;

    /* 十字 */
    if (s_ovl_len < 4) {
        th_mask_cross(s_ovl_cross_mask[mi]);
        s_ovl[s_ovl_len].x = (int16_t)(sx - CROSS_ARM);
        s_ovl[s_ovl_len].y = (int16_t)(sy - CROSS_ARM);
        s_ovl[s_ovl_len].w = OVL_CROSS_SZ;
        s_ovl[s_ovl_len].h = OVL_CROSS_SZ;
        s_ovl[s_ovl_len].mask = s_ovl_cross_mask[mi];
        s_ovl[s_ovl_len].fg_idx = fg_idx;
        s_ovl_len++;
    }

    /* 数字："23.5°C" */
    n = th_fmt_temp(txt, tenths);
    txt[n++] = (char)0xB0;
    txt[n++] = 'C';
    txt[n] = '\0';

    for (int i = 0; i < n && nc < OVL_MAX_CHARS; i++) {
        int gi = th_glyph_index(txt[i]);
        if (gi >= 0) gidx[nc++] = (uint8_t)gi;
    }
    if (nc == 0 || s_ovl_len >= 4) return;

    th_mask_label(s_ovl_label_mask[mi], gidx, nc, &mw, &mh);
    th_place_label(sx, sy, mw, mh, skip_x, skip_y, &tx, &ty);

    s_ovl[s_ovl_len].x = (int16_t)tx;
    s_ovl[s_ovl_len].y = (int16_t)ty;
    s_ovl[s_ovl_len].w = (uint16_t)mw;
    s_ovl[s_ovl_len].h = (uint16_t)mh;
    s_ovl[s_ovl_len].mask = s_ovl_label_mask[mi];
    s_ovl[s_ovl_len].fg_idx = fg_idx;
    s_ovl_len++;
}

static uint8_t th_build_overlay(void)
{
    s_ovl_len = 0;

    if (!s_pt_max.valid || !s_pt_min.valid) return 0;
    if (!s_temp_ready) return 0;      /* FFC 未完成时读数不可信 */

    /* s_idx 在归一化时做了 X 取反，所以叠加坐标也要跟着镜像，
     * 否则标记会跑到左右对称的反方向。 */
    int mx = IMG_W - 1 - s_pt_max.x;
    int mn = IMG_W - 1 - s_pt_min.x;

    /* 两个极值几乎重合（画面均匀）时只标最高，否则数字叠在一起 */
    bool apart = (abs(mx - mn) > 34) || (abs(s_pt_max.y - s_pt_min.y) > 34);

    th_add_marker(0, mx, s_pt_max.y, th_temp_tenths(s_pt_max.mc),
                  LINK_IDX_MAX, apart ? mn : -1, apart ? s_pt_min.y : -1);
    if (apart) {
        th_add_marker(1, mn, s_pt_min.y, th_temp_tenths(s_pt_min.mc),
                      LINK_IDX_MIN, mx, s_pt_max.y);
    }
    return s_ovl_len;
}

/* 把叠加层合进索引图（就地覆写） */
static void th_apply_overlay(uint8_t *idx)
{
    for (int k = 0; k < s_ovl_len; k++) {
        const ovl_t *o = &s_ovl[k];
        for (int r = 0; r < o->h; r++) {
            int py = o->y + r;
            if (py < 0 || py >= IMG_H) continue;
            const uint8_t *mrow = o->mask + (uint32_t)r * o->w;
            uint8_t *drow = idx + (uint32_t)py * IMG_W;
            for (int c = 0; c < o->w; c++) {
                int px = o->x + c;
                if (px < 0 || px >= IMG_W) continue;
                uint8_t m = mrow[c];
                if (m == 2)      drow[px] = o->fg_idx;
                else if (m == 1) drow[px] = LINK_IDX_BORDER;
            }
        }
    }
}

/* ---------------- 生成索引图 ---------------- */

/* 1%~99% 百分位拉伸 → 0..253 索引，同时做 X 轴镜像（模组输出左右反） */
static void th_build_indices(const uint16_t *pixels)
{
    uint32_t lo_count = (IMG_PIXELS * 1U) / 100U;
    uint32_t hi_count = (IMG_PIXELS * 99U) / 100U;
    uint32_t acc, lo_bin, hi_bin, lo, hi, span;

    memset(s_hist, 0, sizeof(uint16_t) * HIST_BUCKETS);
    for (int i = 0; i < IMG_PIXELS; i++) {
        s_hist[pixels[i] >> HIST_SHIFT]++;
    }

    acc = 0; lo_bin = 0;
    for (int b = 0; b < HIST_BUCKETS; b++) {
        acc += s_hist[b];
        if (acc >= lo_count) { lo_bin = (uint32_t)b; break; }
    }
    acc = 0; hi_bin = HIST_BUCKETS - 1;
    for (int b = 0; b < HIST_BUCKETS; b++) {
        acc += s_hist[b];
        if (acc >= hi_count) { hi_bin = (uint32_t)b; break; }
    }

    lo = lo_bin << HIST_SHIFT;
    hi = (hi_bin << HIST_SHIFT) | ((1U << HIST_SHIFT) - 1U);
    if (hi <= lo) hi = lo + 1;
    span = hi - lo;

    /* 映射到 0..253：254/255 留给温度标记，避免和图像像素撞色 */
    for (int y = 0; y < IMG_H; y++) {
        const uint16_t *row = pixels + (uint32_t)y * IMG_W;
        uint8_t *dst = s_idx + (uint32_t)y * IMG_W;
        for (int x = 0; x < IMG_W; x++) {
            uint32_t v = row[x];
            uint32_t idx;
            if (v <= lo)      idx = 0;
            else              idx = ((v - lo) * 253U) / span;
            if (idx > 253U)   idx = 253U;
            dst[IMG_W - 1 - x] = (uint8_t)idx;    /* X 取反 */
        }
    }

    th_find_extremes(pixels, s_fpa_raw);
    if (th_build_overlay() > 0) {
        th_apply_overlay(s_idx);
    }

    /* 极值诊断日志：raw 和温度一起打，用来判断温度偏低是「raw 本身低」
     * 还是「查表/FFC 把温度压掉了」。
     *   热水 60℃ 时如果 raw 只有 32000 左右 → 模组输出就这样，表量程/斜率不匹配
     *   如果 raw 有 38000+ 但显示 35℃ → 查表或 FFC 的问题 */
    {
        static uint32_t logged;
        if ((++logged % 30u) == 0u) {
            int32_t tm = th_temp_tenths(s_pt_max.mc);
            int32_t tn = th_temp_tenths(s_pt_min.mc);
            ESP_LOGI(TAG, "极值 max raw=%u → %s%d.%d℃ @(%d,%d)  "
                          "min raw=%u → %s%d.%d℃  fpa=%" PRIu32,
                     s_pt_max.raw,
                     tm < 0 ? "-" : "", (tm < 0 ? -tm : tm) / 10, (tm < 0 ? -tm : tm) % 10,
                     s_pt_max.x, s_pt_max.y,
                     s_pt_min.raw,
                     tn < 0 ? "-" : "", (tn < 0 ? -tn : tn) / 10, (tn < 0 ? -tn : tn) % 10,
                     s_fpa_raw);
        }
    }
}

/* ---------------- 按方向旋转 ---------------- */

/* s_idx 是 160×120 的正视图（已做左右镜像），按 dir 旋转到 s_rot。
 * 旋转必须在这里做：STM32 只有 20KB RAM，放不下整帧缓冲。 */
static void th_rotate(uint8_t dir)
{
    const uint8_t *src = s_idx;
    uint8_t *dst = s_rot;

    switch (dir) {
    case LINK_DIR_90:
        /* 顺时针 90°：源 (sx,sy) → 目标 (119-sy, sx)，目标 120 宽 × 160 高 */
        for (int sy = 0; sy < IMG_H; sy++) {
            const uint8_t *s = src + (uint32_t)sy * IMG_W;
            for (int sx = 0; sx < IMG_W; sx++) {
                dst[(IMG_H - 1 - sy) + (uint32_t)sx * IMG_H] = s[sx];
            }
        }
        break;

    case LINK_DIR_180:
        for (int i = 0; i < IMG_PIXELS; i++) {
            dst[IMG_PIXELS - 1 - i] = src[i];
        }
        break;

    case LINK_DIR_270:
        /* 逆时针 90°：源 (sx,sy) → 目标 (sy, 159-sx) */
        for (int sy = 0; sy < IMG_H; sy++) {
            const uint8_t *s = src + (uint32_t)sy * IMG_W;
            for (int sx = 0; sx < IMG_W; sx++) {
                dst[sy + (uint32_t)(IMG_W - 1 - sx) * IMG_H] = s[sx];
            }
        }
        break;

    case LINK_DIR_0:
    default:
        memcpy(dst, src, IMG_PIXELS);
        break;
    }
}

/* ---------------- 按键 ---------------- */

static void th_key_init(void)
{
#if LINK_PIN_KEY >= 0
    gpio_config_t k = {
        .pin_bit_mask = (1ULL << LINK_PIN_KEY),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&k));
#endif
}

/* 每帧调用一次，返回 1 表示检测到一次「按下」边沿（已消抖） */
static uint8_t th_key_scan(void)
{
#if LINK_PIN_KEY < 0
    return 0;   /* 未指定按键脚：GPIO56 留给 I2S 放音 */
#else
    static int last = 1, stable = 1, cnt = 0;
    int lv = gpio_get_level((gpio_num_t)LINK_PIN_KEY);

    if (lv != last) {
        last = lv;
        cnt = 0;
        return 0;
    }
    if (cnt < 2) {
        cnt++;
        return 0;
    }
    if (lv != stable) {
        stable = lv;
        if (lv == 0) return 1;      /* 按下 = 低电平 */
    }
    return 0;
#endif
}

/* ---------------- UART 链路（原 SPI 链路的唯一改动点）---------------- */

/* 整帧打包缓冲：最多 160 行 × 166 B = 26560 B。
 * dir 1/3 时每行只有 126 B，实际用 20160 B；不再用 0 补齐，省 25% 带宽。 */
static uint8_t s_tx_frame[LINK_PKT_BYTES_MAX * LINK_PIX_W];

/* true = 对端 STM32 还是旧固件（1.5Mbps + 固定 166B 补零包） */
static bool s_link_legacy;

static esp_err_t th_link_init(void)
{
    esp_err_t err = uart_link_init();
    if (err != ESP_OK) return err;

    /* 自动探测对端速率：两档各试一次并分别打日志（先 1.5M 再 3M，
     * 这样能确认到底是哪一档在应答，避免"3M 貌似通其实是误判"）。 */
    uint32_t ok_legacy = uart_link_probe(LINK_UART_BAUD_LEGACY);
    uint32_t ok_modern = uart_link_probe(LINK_UART_BAUD);
    ESP_LOGI(TAG, "速率探测: 1.5M=%s  3M=%s",
             ok_legacy ? "ACK" : "no-ack", ok_modern ? "ACK" : "no-ack");

    if (ok_modern) {
        s_link_legacy = false;
        ESP_LOGI(TAG, "使用 3Mbps + 变长包（STM32 新固件）");
    } else if (ok_legacy) {
        s_link_legacy = true;
        memset(s_tx_frame, 0, sizeof(s_tx_frame));   /* 旧协议要靠补 0 撑到 166B */
        ESP_LOGW(TAG, "使用 1.5Mbps + 166B 定长包（STM32 旧固件）");
    } else {
        /* 两边都不应答：按 3M 继续发，日志留证据 */
        uart_link_set_baud(LINK_UART_BAUD);
        ESP_LOGE(TAG, "对端在 3M/1.5M 都不应答：请检查 ESP32 IO38->PA10、"
                      "IO43<-PA9 与共地");
    }
    return ESP_OK;
}


/* 按方向把一整帧打成连续包，一次灌给 UART。
 * 新固件：包长 = 6 + 行宽（dir 1/3 是 126，dir 0/2 是 166）。
 * 旧固件：一律 166B，旋转行补 0 撑满（s_link_legacy）。
 * 异或只算有效行字节，补 0 不改变结果，所以两种模式异或值完全一样。 */
static esp_err_t th_send_frame(uint8_t frame_id, uint8_t dir, const uint8_t *buf)
{
    bool rot = (dir == LINK_DIR_90 || dir == LINK_DIR_270);
    uint16_t rows  = (uint16_t)(rot ? LINK_PIX_W : LINK_PIX_H);   /* 160 / 120 */
    uint16_t rb    = (uint16_t)(rot ? LINK_PIX_H : LINK_PIX_W);   /* 120 / 160 */
    uint16_t pklen = s_link_legacy ? (uint16_t)LINK_PKT_BYTES : (uint16_t)LINK_PKT_LEN(dir);
    uint32_t off   = 0;

    for (uint16_t row = 0; row < rows; row++) {
        uint8_t *p = s_tx_frame + off;
        const uint8_t *src = buf + (uint32_t)row * rb;
        uint8_t xr = (uint8_t)(LINK_MAGIC1 ^ LINK_MAGIC2 ^ frame_id ^ (uint8_t)row ^ dir);

        p[0] = LINK_MAGIC1;
        p[1] = LINK_MAGIC2;
        p[2] = frame_id;
        p[3] = (uint8_t)row;
        p[4] = dir;
        memcpy(p + LINK_HDR_BYTES, src, rb);
        for (uint16_t i = 0; i < rb; i++) xr ^= src[i];
        p[5] = xr;

        off += pklen;
    }
    return uart_link_send_frame(s_tx_frame, off);
}

/* ---------------- USB transfer 封装 ---------------- */

typedef struct {
    volatile bool           completed;
    usb_transfer_status_t   status;
    int                     actual_num_bytes;
    SemaphoreHandle_t       sem;
} th_xfer_result_t;

static void th_transfer_cb(usb_transfer_t *transfer)
{
    th_xfer_result_t *r = (th_xfer_result_t *)transfer->context;

    r->status = transfer->status;
    r->actual_num_bytes = transfer->actual_num_bytes;
    r->completed = true;
    if (r->sem) {
        BaseType_t hp = pdFALSE;
        xSemaphoreGiveFromISR(r->sem, &hp);
        if (hp) portYIELD_FROM_ISR();
    }
}

static esp_err_t th_submit_and_wait(usb_transfer_t *transfer, th_xfer_result_t *result)
{
    SemaphoreHandle_t sem = result->sem;

    memset(result, 0, sizeof(*result));
    result->sem = sem;
    result->status = USB_TRANSFER_STATUS_ERROR;

    if (sem) xSemaphoreTake(sem, 0);

    transfer->context  = result;
    transfer->callback = th_transfer_cb;

    esp_err_t err = usb_host_transfer_submit(transfer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "提交 transfer 失败: %s", esp_err_to_name(err));
        return err;
    }

    if (sem) xSemaphoreTake(sem, portMAX_DELAY);

    if (!result->completed) {
        ESP_LOGE(TAG, "transfer 回调未完成");
        return ESP_FAIL;
    }
    if (result->status != USB_TRANSFER_STATUS_COMPLETED) {
        ESP_LOGE(TAG, "transfer 失败: %s (%d bytes)",
                 th_xfer_status_name(result->status), result->actual_num_bytes);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t th_bulk_out(th_ctx_t *ctx, uint8_t ep, const uint8_t *data, size_t len,
                             th_xfer_result_t *res)
{
    usb_transfer_t *tr = NULL;
    esp_err_t err = usb_host_transfer_alloc(COMMAND_PACKET_SIZE, 0, &tr);
    if (err != ESP_OK || tr == NULL) return err == ESP_OK ? ESP_ERR_NO_MEM : err;

    memset(tr->data_buffer, 0, COMMAND_PACKET_SIZE);
    memcpy(tr->data_buffer, data, len);
    tr->device_handle     = ctx->dev_hdl;
    tr->bEndpointAddress  = ep;
    tr->num_bytes         = (int)len;
    tr->actual_num_bytes  = 0;
    tr->timeout_ms        = 0;

    err = th_submit_and_wait(tr, res);
    usb_host_transfer_free(tr);
    return err;
}

static esp_err_t th_bulk_in(th_ctx_t *ctx, uint8_t ep, uint8_t *out, size_t out_size,
                            size_t *actual, th_xfer_result_t *res)
{
    usb_transfer_t *tr = NULL;
    esp_err_t err = usb_host_transfer_alloc(out_size, 0, &tr);
    if (err != ESP_OK || tr == NULL) return err == ESP_OK ? ESP_ERR_NO_MEM : err;

    tr->device_handle    = ctx->dev_hdl;
    tr->bEndpointAddress = ep;
    tr->num_bytes        = (int)out_size;
    tr->actual_num_bytes = 0;
    tr->timeout_ms       = 0;

    err = th_submit_and_wait(tr, res);
    if (err != ESP_OK) {
        usb_host_transfer_free(tr);
        return err;
    }

    *actual = (size_t)res->actual_num_bytes;
    if (*actual > out_size) *actual = out_size;
    memcpy(out, tr->data_buffer, *actual);

    usb_host_transfer_free(tr);
    return ESP_OK;
}

static esp_err_t th_cmd(th_ctx_t *ctx, uint32_t cmd, uint32_t param, bool cmd_only,
                        uint8_t *resp, size_t resp_size, size_t *resp_len,
                        th_xfer_result_t *res)
{
    uint8_t tx[COMMAND_PACKET_SIZE];
    size_t tx_len = cmd_only ? 4 : COMMAND_PACKET_SIZE;

    memset(tx, 0, sizeof(tx));
    tx[0] = (uint8_t)(cmd & 0xFF);
    tx[1] = (uint8_t)((cmd >> 8) & 0xFF);
    tx[2] = (uint8_t)((cmd >> 16) & 0xFF);
    tx[3] = (uint8_t)((cmd >> 24) & 0xFF);
    if (!cmd_only) {
        tx[4] = (uint8_t)(param & 0xFF);
        tx[5] = (uint8_t)((param >> 8) & 0xFF);
        tx[6] = (uint8_t)((param >> 16) & 0xFF);
        tx[7] = (uint8_t)((param >> 24) & 0xFF);
    }

    esp_err_t err = th_bulk_out(ctx, EP_CMD_OUT, tx, tx_len, res);
    if (err != ESP_OK) return err;
    return th_bulk_in(ctx, EP_CMD_IN, resp, resp_size, resp_len, res);
}

/* ---------------- 帧拼装 ---------------- */

static void th_on_frame(th_ctx_t *ctx);

static void th_feed_stream(th_ctx_t *ctx, const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t b = data[i];

        if (!ctx->in_frame) {
            /* 滑动窗口找 1B B1 B1 1B */
            ctx->magic_shift = (ctx->magic_shift >> 8) | ((uint32_t)b << 24);
            if (ctx->magic_shift == 0x1BB1B11BU) {
                ctx->in_frame  = true;
                ctx->frame_len = 4;
                ctx->frame_buf[0] = FRAME_MAGIC_B0;
                ctx->frame_buf[1] = FRAME_MAGIC_B1;
                ctx->frame_buf[2] = FRAME_MAGIC_B2;
                ctx->frame_buf[3] = FRAME_MAGIC_B3;
            }
            continue;
        }

        if (ctx->frame_len < FRAME_PERIOD) {
            ctx->frame_buf[ctx->frame_len++] = b;
        }

        if (ctx->frame_len >= FRAME_PERIOD) {
            const uint8_t *tail = ctx->frame_buf + HDR_LEN + PAYLOAD_BYTES;
            if (tail[0] == TAIL_MAGIC_B0 && tail[1] == TAIL_MAGIC_B1 &&
                tail[2] == TAIL_MAGIC_B2 && tail[3] == TAIL_MAGIC_B3) {
                th_on_frame(ctx);
            } else {
                static uint32_t dropped;
                if ((dropped++ % 20u) == 0u) {
                    ESP_LOGW(TAG, "丢弃一帧：帧尾 magic 不匹配，累计 %" PRIu32, dropped);
                }
            }
            ctx->in_frame  = false;
            ctx->frame_len = 0;
            ctx->magic_shift = 0;
        }
    }
}

/* 取流任务：独占 EP 0x81，取到帧就更新 s_raw，并置 frame_ready */
static th_xfer_result_t s_stream_res;
static SemaphoreHandle_t s_stream_sem;

static void th_stream_task(void *arg)
{
    th_ctx_t *ctx = (th_ctx_t *)arg;
    usb_transfer_t *tr = NULL;
    esp_err_t err;

    err = usb_host_transfer_alloc(STREAM_CHUNK, 0, &tr);
    if (err != ESP_OK || tr == NULL) {
        ESP_LOGE(TAG, "分配 EP 0x81 transfer 失败（%s）：内部堆=%u 最大块=%u DMA=%u",
                 esp_err_to_name(err),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA));
        vTaskDelete(NULL);
        return;
    }

    tr->device_handle    = ctx->dev_hdl;
    tr->bEndpointAddress = EP_IMG_IN;
    tr->num_bytes        = STREAM_CHUNK;
    tr->timeout_ms       = 0;
    s_stream_res.sem     = s_stream_sem;

    ESP_LOGI(TAG, "EP 0x81 取流任务已启动");

    while (!ctx->stream_stop) {
        tr->num_bytes        = STREAM_CHUNK;
        tr->actual_num_bytes = 0;

        err = th_submit_and_wait(tr, &s_stream_res);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "EP 0x81 传输失败，停止取流");
            break;
        }
        if (s_stream_res.actual_num_bytes > 0) {
            static uint32_t chunks;
            if ((++chunks % 50u) == 1u) {
                ESP_LOGI(TAG, "取流分块 #%" PRIu32 ": %d 字节", chunks,
                         s_stream_res.actual_num_bytes);
            }
            th_feed_stream(ctx, tr->data_buffer, (size_t)s_stream_res.actual_num_bytes);
        }
    }

    usb_host_transfer_free(tr);
    ctx->stream_stop = true;
}

/* ---------------- 帧回调：FFC + 更新最新帧 ---------------- */

static void th_on_frame(th_ctx_t *ctx)
{
    ctx->frame_count++;

    for (int i = 0; i < IMG_PIXELS; i++) {
        s_raw[i] = (uint16_t)ctx->frame_buf[HDR_LEN + 2 * i]
                 | (uint16_t)(((uint16_t)ctx->frame_buf[HDR_LEN + 2 * i + 1]) << 8);
    }

    /* 帧尾 +8 是探测器温度，测温曲线依赖它，必须逐帧刷新 */
    {
        const uint8_t *tail = ctx->frame_buf + HDR_LEN + PAYLOAD_BYTES;
        uint32_t fpa = th_read_le32(tail + 8);
        if (fpa >= 5000u && fpa <= 60000u) s_fpa_raw = fpa;
    }

    /* FFC 采参考：累加 5 帧 */
    if (ctx->ffc_capturing) {
        for (int i = 0; i < IMG_PIXELS; i++) {
            s_ffc_sum[i] += s_raw[i];
        }
        ctx->ffc_captured++;
        if (ctx->ffc_captured >= FFC_CAPTURE_FRAMES) {
            xEventGroupSetBits(ctx->events, EV_FFC_OPEN);
        }
        return;                 /* 采参考期间不上屏 */
    }

    /* FFC 校正：corr = raw - ref + mean(ref) */
    if (ctx->ffc_done) {
        int32_t rm = (int32_t)s_ffc_ref_mean;
        for (int i = 0; i < IMG_PIXELS; i++) {
            int32_t v = (int32_t)s_raw[i] - (int32_t)s_ffc_ref[i] + rm;
            if (v < 0) v = 0;
            if (v > 65535) v = 65535;
            s_corr[i] = (uint16_t)v;
        }
    }

    ctx->frame_ready = true;
    ctx->frame_seq++;

    /* 开机 FFC：预热若干帧后触发一次 */
    if (!ctx->ffc_initial_done && ctx->frame_count >= FFC_WARMUP_FRAMES) {
        ctx->ffc_initial_done = true;
        ESP_LOGI(TAG, "开机 FFC：预热 %d 帧后触发", FFC_WARMUP_FRAMES);
        xEventGroupSetBits(ctx->events, EV_FFC_CLOSE);
    }

    if (ctx->ffc_done) {
        TickType_t now = xTaskGetTickCount();
        if ((now - ctx->last_ffc_tick) >= pdMS_TO_TICKS(FFC_INTERVAL_MS)) {
            ctx->last_ffc_tick = now;
            xEventGroupSetBits(ctx->events, EV_FFC_CLOSE);
        }
    }

    static uint32_t logged;
    if (logged < 3u || (ctx->frame_count % 30u) == 0u) {
        logged++;
        ESP_LOGI(TAG, "帧=%" PRIu32 " fpa=%" PRIu32 " ffc=%d",
                 ctx->frame_count, s_fpa_raw, ctx->ffc_done ? 1 : 0);
    }
}

/* ---------------- 设备探测 ---------------- */

static bool th_is_mag160(const usb_device_desc_t *desc)
{
    if (desc->idVendor != MAG160_VID) return false;
    return desc->idProduct == MAG160_PID_1 || desc->idProduct == MAG160_PID_2;
}

static bool th_endpoints_exist(const usb_config_desc_t *cfg)
{
    int off = 0;
    if (usb_parse_endpoint_descriptor_by_address(cfg, 0, 0, EP_CMD_OUT, &off) == NULL) {
        ESP_LOGE(TAG, "找不到 EP 0x%02X", EP_CMD_OUT);
        return false;
    }
    off = 0;
    if (usb_parse_endpoint_descriptor_by_address(cfg, 0, 0, EP_CMD_IN, &off) == NULL) {
        ESP_LOGE(TAG, "找不到 EP 0x%02X", EP_CMD_IN);
        return false;
    }
    off = 0;
    if (usb_parse_endpoint_descriptor_by_address(cfg, 0, 0, EP_IMG_IN, &off) == NULL) {
        ESP_LOGE(TAG, "找不到 EP 0x%02X", EP_IMG_IN);
        return false;
    }
    return true;
}

static void th_close_device(th_ctx_t *ctx, usb_device_handle_t *hdl, bool claimed,
                            th_xfer_result_t *res)
{
    ctx->stream_stop = true;
    vTaskDelay(pdMS_TO_TICKS(50));

    if (claimed && *hdl != NULL) {
        usb_host_interface_release(ctx->client_hdl, *hdl, 0);
    }
    if (*hdl != NULL) {
        usb_host_device_close(ctx->client_hdl, *hdl);
        *hdl = NULL;
    }
    ctx->dev_hdl = NULL;
    (void)res;
}

static esp_err_t th_probe_device(th_ctx_t *ctx, uint8_t dev_addr, th_xfer_result_t *res)
{
    usb_device_handle_t hdl = NULL;
    const usb_device_desc_t *dd = NULL;
    const usb_config_desc_t *cd = NULL;
    usb_device_info_t info;
    bool claimed = false;
    uint8_t resp[PARAM1_RESPONSE_BYTES];
    size_t resp_len = 0;
    esp_err_t err;

    err = usb_host_device_open(ctx->client_hdl, dev_addr, &hdl);
    if (err != ESP_OK || hdl == NULL) {
        ESP_LOGE(TAG, "打开设备失败: %s", esp_err_to_name(err));
        return err;
    }

    if (usb_host_get_device_descriptor(hdl, &dd) != ESP_OK || dd == NULL) {
        th_close_device(ctx, &hdl, false, res);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "USB 设备: VID=0x%04X PID=0x%04X", dd->idVendor, dd->idProduct);

    if (!th_is_mag160(dd)) {
        ESP_LOGW(TAG, "不是 MAG160Core，忽略");
        th_close_device(ctx, &hdl, false, res);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "MAG160Core 匹配成功");

    if (usb_host_device_info(hdl, &info) == ESP_OK) {
        ESP_LOGI(TAG, "USB speed=%s", th_speed_name(info.speed));
    }

    if (usb_host_get_active_config_descriptor(hdl, &cd) != ESP_OK || cd == NULL) {
        th_close_device(ctx, &hdl, false, res);
        return ESP_FAIL;
    }
    if (!th_endpoints_exist(cd)) {
        th_close_device(ctx, &hdl, false, res);
        return ESP_FAIL;
    }

    err = usb_host_interface_claim(ctx->client_hdl, hdl, 0, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "claim interface 0 失败: %s", esp_err_to_name(err));
        th_close_device(ctx, &hdl, false, res);
        return err;
    }
    claimed = true;
    ctx->dev_hdl = hdl;

    /* 先停旧流 */
    memset(resp, 0, sizeof(resp));
    resp_len = 0;
    err = th_cmd(ctx, CMD_STOP_XFER, 0, true, resp, sizeof(resp), &resp_len, res);
    if (err != ESP_OK) ESP_LOGW(TAG, "StopTransferImg 失败");

    /* 读参数，确认 160×120 */
    bool got = false;
    uint32_t w = 0, h = 0, fps = 0;
    for (int i = 1; i <= PARAM1_RETRY_TIMES; i++) {
        memset(resp, 0, sizeof(resp));
        resp_len = 0;
        err = th_cmd(ctx, CMD_GET_PARAM1, 0, false, resp, sizeof(resp), &resp_len, res);
        if (err == ESP_OK && resp_len >= 32 && th_read_le32(resp) == ACK_GET_PARAM1) {
            w   = th_read_le32(resp + 20);
            h   = th_read_le32(resp + 24);
            fps = th_read_le32(resp + 28);
            got = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(PARAM1_RETRY_DELAY_MS));
    }

    if (!got || w != IMG_W || h != IMG_H) {
        ESP_LOGE(TAG, "GetParameter1 失败或分辨率不是 160x120: W=%" PRIu32 " H=%" PRIu32,
                 w, h);
        th_close_device(ctx, &hdl, claimed, res);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "热成像参数: W=%" PRIu32 " H=%" PRIu32 " fps=%" PRIu32, w, h, fps);

    /* 复位 FFC 状态 */
    ctx->ffc_capturing = false;
    ctx->ffc_done    = false;
    ctx->ffc_initial_done = false;
    ctx->ffc_captured = 0;
    s_ffc_ref_mean = 0;
    ctx->frame_count = 0;
    ctx->last_ffc_tick = xTaskGetTickCount();
    ctx->in_frame = false;
    ctx->frame_len = 0;
    ctx->magic_shift = 0;
    s_temp_ready = false;

    /* 先启动 EP 0x81 排空任务，再发 StartTransferImg */
    ctx->stream_stop = false;
    BaseType_t ok = xTaskCreate(th_stream_task, "img_stream", 6144, ctx, 5, NULL);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "创建取流任务失败");
        th_close_device(ctx, &hdl, claimed, res);
        return ESP_ERR_NO_MEM;
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    memset(resp, 0, sizeof(resp));
    resp_len = 0;
    err = th_cmd(ctx, CMD_START_XFER, 0, true, resp, sizeof(resp), &resp_len, res);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "StartTransferImg 失败: %s", esp_err_to_name(err));
        th_close_device(ctx, &hdl, claimed, res);
        return err;
    }

    ESP_LOGI(TAG, "图像流已启动，等待第一帧...");
    return ESP_OK;
}

/* ---------------- FFC 命令处理 ---------------- */

static void th_handle_ffc(th_ctx_t *ctx, th_xfer_result_t *res)
{
    EventBits_t bits = xEventGroupGetBits(ctx->events);
    uint8_t resp[PARAM1_RESPONSE_BYTES];
    size_t resp_len;

    if (bits & EV_FFC_CLOSE) {
        xEventGroupClearBits(ctx->events, EV_FFC_CLOSE);
        ESP_LOGI(TAG, "FFC：关闭快门");
        memset(resp, 0, sizeof(resp));
        resp_len = 0;
        th_cmd(ctx, CMD_SET_SHUTTER, 0, false, resp, sizeof(resp), &resp_len, res);
        vTaskDelay(pdMS_TO_TICKS(400));         /* 等快门稳定 */

        for (int i = 0; i < IMG_PIXELS; i++) s_ffc_sum[i] = 0;
        ctx->ffc_captured = 0;
        ctx->ffc_capturing = true;
        ESP_LOGI(TAG, "FFC：快门已关，开始采 %d 帧参考", FFC_CAPTURE_FRAMES);
        return;                                 /* 打开快门由 EV_FFC_OPEN 触发 */
    }

    if (bits & EV_FFC_OPEN) {
        xEventGroupClearBits(ctx->events, EV_FFC_OPEN);

        uint32_t sum = 0;
        for (int i = 0; i < IMG_PIXELS; i++) {
            s_ffc_ref[i] = (uint16_t)(s_ffc_sum[i] / FFC_CAPTURE_FRAMES);
            sum += s_ffc_ref[i];
        }
        s_ffc_ref_mean = (uint16_t)(sum / IMG_PIXELS);
        ctx->ffc_capturing = false;
        ctx->ffc_done = true;
        s_temp_ready = true;

        memset(resp, 0, sizeof(resp));
        resp_len = 0;
        th_cmd(ctx, CMD_SET_SHUTTER, 1, false, resp, sizeof(resp), &resp_len, res);

        ESP_LOGI(TAG, "FFC 完成：参考帧均值=%u，打开快门", s_ffc_ref_mean);
    }
}

/* ---------------- USB Host 事件任务 ---------------- */

static void th_host_lib_task(void *arg)
{
    uint32_t flags = 0;
    (void)arg;
    while (1) {
        esp_err_t err = usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "usb_host_lib_handle_events: %s", esp_err_to_name(err));
        }
    }
}

/* ---------------- 主任务 ---------------- */

static void th_client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    th_ctx_t *ctx = (th_ctx_t *)arg;

    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        ctx->dev_addr = msg->new_dev.address;
        ESP_LOGI(TAG, "发现新 USB 设备，地址 = %d", ctx->dev_addr);
        xEventGroupSetBits(ctx->events, (1U << 2));
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        ESP_LOGW(TAG, "USB 设备已断开");
        ctx->stream_stop = true;
        ctx->frame_ready = false;
    }
}

/* client 事件任务：必须常驻。
 * USB Host Library 的 transfer 完成回调是由 usb_host_client_handle_events() 驱动的，
 * 没有这个循环，th_submit_and_wait() 会永久卡在信号量上——表现为
 * 认到设备之后再无任何日志。 */
static void th_client_events_task(void *arg)
{
    th_ctx_t *ctx = (th_ctx_t *)arg;

    while (1) {
        usb_host_client_handle_events(ctx->client_hdl, portMAX_DELAY);
    }
}

static void *th_alloc(size_t n)
{
    void *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p == NULL) p = heap_caps_malloc(n, MALLOC_CAP_8BIT);
    return p;
}

esp_err_t thermal_run(void)
{
    th_ctx_t *ctx;
    th_xfer_result_t *res;
    esp_err_t err;

    /* ---- 缓冲分配 ----
     *
     * s_tx_frame 是整帧连续发送缓冲（26.5KB，静态区，无需再分配）。
     * s_idx 是每包被逐字节读取的源，也放内部 RAM，避免 PSRAM 随机读的开销。
     * 其余大缓冲（raw/corr/ffc）只在 CPU 里整块处理，放 PSRAM 即可。 */
    s_raw     = th_alloc(sizeof(uint16_t) * IMG_PIXELS);
    s_corr    = th_alloc(sizeof(uint16_t) * IMG_PIXELS);
    s_ffc_ref = th_alloc(sizeof(uint16_t) * IMG_PIXELS);
    s_ffc_sum = th_alloc(sizeof(uint32_t) * IMG_PIXELS);
    s_hist    = th_alloc(sizeof(uint16_t) * HIST_BUCKETS);

    s_idx = heap_caps_malloc(IMG_PIXELS, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_rot = th_alloc(IMG_PIXELS);          /* 旋转结果，CPU 访问，放 PSRAM 即可 */

    if (!s_raw || !s_corr || !s_ffc_ref || !s_ffc_sum || !s_hist ||
        !s_idx || !s_rot) {
        ESP_LOGE(TAG, "内存分配失败");
        return ESP_ERR_NO_MEM;
    }

    ctx = calloc(1, sizeof(th_ctx_t));
    res = calloc(1, sizeof(th_xfer_result_t));
    if (!ctx || !res) return ESP_ERR_NO_MEM;

    res->sem = xSemaphoreCreateBinary();
    s_stream_sem = xSemaphoreCreateBinary();
    ctx->events = xEventGroupCreate();
    ctx->frame_buf = th_alloc(FRAME_PERIOD);
    if (!ctx->frame_buf) {
        ESP_LOGE(TAG, "帧缓冲分配失败");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "MAG160 热成像 -> STM32  BUILD: %s %s", __DATE__, __TIME__);
    ESP_LOGI(TAG, "输出: %ux%u 伪彩索引, %u 字节/包, %u 行/帧",
             LINK_PIX_W, LINK_PIX_H, LINK_PKT_BYTES, LINK_PIX_H);
    ESP_LOGI(TAG, "========================================");

    ESP_ERROR_CHECK(th_link_init());

    /* ---- USB Host 初始化 ---- */
    const usb_host_config_t host_cfg = {
        .skip_phy_setup = false,
        .intr_flags     = ESP_INTR_FLAG_LEVEL1,
    };
    err = usb_host_install(&host_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install: %s", esp_err_to_name(err));
        return err;
    }

    xTaskCreate(th_host_lib_task, "usb_lib", 4096, NULL, 2, NULL);

    const usb_host_client_config_t client_cfg = {
        .is_synchronous = false,
        .max_num_event_msg = 5,
        .async = {
            .client_event_callback = th_client_event_cb,
            .callback_arg          = ctx,
        },
    };
    err = usb_host_client_register(&client_cfg, &ctx->client_hdl);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_client_register: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "USB Host 已就绪，等待热成像接入 USB-A 口...");

    /* client 事件必须由独立任务持续驱动，否则 transfer 回调永远不触发 */
    xTaskCreate(th_client_events_task, "usb_client", 4096, ctx, 3, NULL);

    /* 发送循环必须高于取流任务（优先级 5），保证 UART 发包不被打断。 */
    vTaskPrioritySet(NULL, 6);

    /* ---- 主循环：探测设备 → 发帧 ---- */
    uint8_t frame_id = 0;
    uint8_t dir = LINK_DIR_0;
    uint32_t sent = 0;
    int64_t t0 = esp_timer_get_time();
    bool online = false;

    th_key_init();

    while (1) {
        /* 1. 有事件就处理（新设备） */
        EventBits_t bits = xEventGroupGetBits(ctx->events);
        if (bits & (1U << 2)) {
            xEventGroupClearBits(ctx->events, (1U << 2));
            if (ctx->dev_hdl == NULL) {
                if (th_probe_device(ctx, ctx->dev_addr, res) == ESP_OK) {
                    online = true;
                    t0 = esp_timer_get_time();
                    sent = 0;
                }
            }
        }

        if (ctx->dev_hdl == NULL) {
            /* 没设备：client 事件由 usb_client 任务处理，这里只睡等 */
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        /* 2. FFC 命令（在两次取流之间做，避免和 0x81 transfer 抢） */
        th_handle_ffc(ctx, res);

        /* 2.5 按键：切换显示方向 */
        if (th_key_scan()) {
            dir = (uint8_t)((dir + 1u) % LINK_DIR_COUNT);
            ESP_LOGI(TAG, "按键：显示方向 -> %d°", dir * 90);
        }

        /* 3. 有新帧就生成索引、旋转、推网页、发串口 */
        if (ctx->frame_ready) {
            ctx->frame_ready = false;

            const uint16_t *src = ctx->ffc_done ? s_corr : s_raw;
            th_build_indices(src);
            th_rotate(dir);

            frame_id++;

            /* 方案1：网页推送提到发串口之前。
             * 以前是发完 66ms 的串口再推网页，网页被链路拖着；
             * 现在每帧一生成就先交给网页（只是一次 19.2KB memcpy），
             * 串口发送在它后面，不影响网页刷新节奏。 */
            {
                int64_t ms = (esp_timer_get_time() - t0) / 1000;
                float fps = ms > 0 ? (float)sent * 1000.0f / (float)ms : 0.0f;
                bool rot90 = (dir == LINK_DIR_90 || dir == LINK_DIR_270);
                uint16_t fw = rot90 ? LINK_PIX_H : LINK_PIX_W;
                uint16_t fh = rot90 ? LINK_PIX_W : LINK_PIX_H;
                web_monitor_push_frame(s_rot, dir, fw, fh,
                                       s_pt_max.valid ? s_pt_max.mc : 0,
                                       s_pt_min.valid ? s_pt_min.mc : 0,
                                       s_fpa_raw, fps);
                /* 过热保护：喂 160×120 正视图（不随显示方向旋转）+ 最高/最低温度 */
                guard_on_frame(s_idx, LINK_PIX_W, LINK_PIX_H,
                               s_pt_max.valid ? s_pt_max.mc : 0,
                               s_pt_min.valid ? s_pt_min.mc : 0, fps);
            }

            int64_t ts = esp_timer_get_time();
            err = th_send_frame(frame_id, dir, s_rot);
            int64_t te = esp_timer_get_time();
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "发帧中断: %s（UART 链路异常）",
                         esp_err_to_name(err));
            } else {
                sent++;
                if (sent == 1) {
                    ESP_LOGI(TAG, "第一帧已送达 STM32（%u 行 × %u 字节，耗时 %lld ms）",
                             (unsigned)LINK_ROWS(dir), (unsigned)LINK_PKT_LEN(dir),
                             (long long)((te - ts) / 1000));
                }
                if ((sent % 30u) == 0u) {
                    int64_t ms = (esp_timer_get_time() - t0) / 1000;
                    ESP_LOGI(TAG, "已发 %" PRIu32 " 帧 / %lld ms  ≈ %.1f fps，单帧 %lld ms",
                             sent, (long long)ms,
                             ms > 0 ? (double)sent * 1000.0 / (double)ms : 0.0,
                             (long long)((te - ts) / 1000));
                }
            }
        } else {
            vTaskDelay(1);
        }

        /* 每 3 帧让出 1 个 tick（10ms）给 WiFi / httpd / 空闲任务。
         * 这个任务优先级 6，整帧 20KB 连续写 UART 时一直占着 CPU0，
         * httpd（优先级 5）和 IDLE0 抢不到时间：网页请求会转圈，
         * IDLE0 还会每 5s 被任务看门狗点名（task_wdt: CPU 0: thermal）。
         * 66ms 一帧 + 每 3 帧 10ms ≈ 69ms/帧，仍能保持 ~14fps，几乎无损。 */
        if ((sent % 3u) == 0u) vTaskDelay(1);

        /* 心跳：每 300 轮打一次，用来判断主循环是否还活着 */
        {
            static uint32_t loops;
            if ((++loops % 300u) == 0u) {
                ESP_LOGI(TAG, "loop alive: ready=%d dev=%p seq=%" PRIu32,
                         ctx->frame_ready ? 1 : 0, (void *)ctx->dev_hdl, ctx->frame_seq);
            }
        }

        (void)online;
    }

    return ESP_OK;
}
