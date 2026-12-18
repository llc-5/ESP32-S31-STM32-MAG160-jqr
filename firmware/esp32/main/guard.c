/* ============================================================================
 * guard.c —— 过热保护：阈值判定 + 断电锁定 + 热像快照 + 云端 AI 对比
 * ========================================================================== */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs.h"

#include "driver/spi_common.h"
#include "driver/sdspi_host.h"
#include "sdmmc_cmd.h"
#include "esp_vfs_fat.h"

#include "guard.h"
#include "cmd_link.h"
#include "link_cmd.h"
#include "palette_table.h"
#include "web_monitor.h"
#include "audio/voice_ai.h"
#include "audio/llm_client.h"

static const char *TAG = "GUARD";

#define NVS_NS          "magcfg"
#define KEY_THR_WARN    "thr_warn"      /* u16, 0.1℃ */
#define KEY_THR_CUT     "thr_cut"       /* u16, 0.1℃ */
#define KEY_WARN_MS     "warn_ms"       /* u16, ms  */
#define KEY_CUT_N       "cut_n"         /* u8, 连续帧数 */
#define KEY_LOCKED      "locked"        /* u8 */
#define KEY_EVSEQ       "evseq"         /* u32 */

/* 外接 SPI SD 卡槽引脚（J2-18~21） */
#define SD_PIN_CS       44
#define SD_PIN_SCK      40
#define SD_PIN_MOSI     42
#define SD_PIN_MISO     39

#define GW 160
#define GH 120
#define FRAME_N (GW * GH)

#define EV_LEVEL_WARN   1               /* 报警温度档 */
#define EV_LEVEL_CUT    2               /* 损坏温度档 */

#define AI_STATE_NONE   0
#define AI_STATE_RUN    1
#define AI_STATE_DONE   2
#define AI_STATE_FAIL   3

static bool     s_inited;
static bool     s_sd_ok;
static char     s_dir[32] = "/spiffs/guard";
static char     s_path_base[64] = "/spiffs/guard/base.png";
static char     s_path_now[64]  = "/spiffs/guard/now.png";

static volatile bool s_relay_on;
static volatile bool s_locked;

/* 阈值（0.1℃ 单位） */
static int s_thr_warn = 700;            /* 70.0℃ */
static int s_thr_cut  = 900;            /* 90.0℃ */
static int s_warn_ms  = 3000;
static int s_cut_n    = 2;

static SemaphoreHandle_t s_mtx;
static QueueHandle_t     s_q;
static TaskHandle_t      s_task;

/* 三块 PSRAM 帧缓冲 */
static uint8_t *s_latest;               /* 最近一帧（热像 160×120 索引） */
static uint8_t *s_base;                 /* 上电基准帧 */
static uint8_t *s_evt_now;              /* 触发瞬间的当前帧 */
static bool     s_have_frame;
static bool     s_have_base;
static int32_t  s_latest_tmax, s_latest_tmin;
static int32_t  s_base_tmax, s_base_tmin;

/* 判定计数 */
static int      s_cut_cnt;
static bool     s_warn_active;
static int64_t  s_warn_t0;

/* 最近事件 */
static int      s_ev_seq;
static int      s_ev_level;
static int32_t  s_ev_tmax, s_ev_tmin, s_ev_btmax;
static int64_t  s_ev_ts_ms;
static int64_t  s_ev_epoch;
static volatile int  s_ev_ai_state;
static volatile bool s_ev_pending_ai;
static char     s_ev_ai_text[400];
static int64_t  s_ev_last_try_ms;

/* 常驻 PSRAM 的 PNG 缓存（基准 / 当前），AI 对比重试时直接复用 */
static uint8_t *s_png_base;
static size_t   s_png_base_len;
static uint8_t *s_png_now;
static size_t   s_png_now_len;

/* ---------------------------------------------------------------------------
 * NVS
 * ------------------------------------------------------------------------- */
static void cfg_load(void)
{
    nvs_handle_t h;
    uint16_t u16;
    uint8_t  u8;
    uint32_t u32;

    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_u16(h, KEY_THR_WARN, &u16) == ESP_OK && u16 >= 100 && u16 <= 1500) s_thr_warn = u16;
    if (nvs_get_u16(h, KEY_THR_CUT,  &u16) == ESP_OK && u16 >= 100 && u16 <= 1500) s_thr_cut  = u16;
    if (nvs_get_u16(h, KEY_WARN_MS,  &u16) == ESP_OK && u16 >= 100) s_warn_ms = u16;
    if (nvs_get_u8(h,  KEY_CUT_N,    &u8)  == ESP_OK && u8 >= 1 && u8 <= 30) s_cut_n = u8;
    if (nvs_get_u8(h,  KEY_LOCKED,   &u8)  == ESP_OK) s_locked = (u8 != 0);
    if (nvs_get_u32(h, KEY_EVSEQ,    &u32) == ESP_OK) s_ev_seq = (u32 > 1000000 ? 0 : u32);
    nvs_close(h);
}

static void cfg_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u16(h, KEY_THR_WARN, (uint16_t)s_thr_warn);
    nvs_set_u16(h, KEY_THR_CUT,  (uint16_t)s_thr_cut);
    nvs_set_u16(h, KEY_WARN_MS,  (uint16_t)s_warn_ms);
    nvs_set_u8(h,  KEY_CUT_N,    (uint8_t)s_cut_n);
    nvs_commit(h);
    nvs_close(h);
}

static void save_locked_flag(bool v)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, KEY_LOCKED, v ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

static void save_evseq(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u32(h, KEY_EVSEQ, (uint32_t)s_ev_seq);
    nvs_commit(h);
    nvs_close(h);
}

/* ---------------------------------------------------------------------------
 * SPI SD 卡挂载（失败自动回退 SPIFFS）
 * ------------------------------------------------------------------------- */
static bool try_mount_sd(void)
{
    esp_vfs_fat_sdmmc_mount_config_t mcfg = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 16 * 1024,
    };
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.max_freq_khz = 10000;          /* 10MHz 稳定档 */

    spi_bus_config_t bus = {
        .mosi_io_num = SD_PIN_MOSI,
        .miso_io_num = SD_PIN_MISO,
        .sclk_io_num = SD_PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };
    esp_err_t e = spi_bus_initialize(host.slot, &bus, SDSPI_DEFAULT_DMA);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "SD SPI 总线初始化失败: %s", esp_err_to_name(e));
        return false;
    }

    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = SD_PIN_CS;
    slot.host_id = host.slot;

    sdmmc_card_t *card = NULL;
    e = esp_vfs_fat_sdspi_mount("/sd", &host, &slot, &mcfg, &card);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "SD 卡挂载失败（CS=IO%d SCK=IO%d MOSI=IO%d MISO=IO%d）：%s → 回退 SPIFFS",
                 SD_PIN_CS, SD_PIN_SCK, SD_PIN_MOSI, SD_PIN_MISO, esp_err_to_name(e));
        /* 关键：挂载失败必须释放 SPI 总线（含 DMA 描述符/内部 RAM 缓冲），
         * 否则 USB 热像取流 usb_host_transfer_alloc 会因为内部 RAM 不足而失败并重启 */
        spi_bus_free(host.slot);
        return false;
    }
    ESP_LOGI(TAG, "SPI SD 卡已挂载 /sd（CS=IO%d SCK=IO%d MOSI=IO%d MISO=IO%d）",
             SD_PIN_CS, SD_PIN_SCK, SD_PIN_MOSI, SD_PIN_MISO);
    return true;
}

static void setup_storage(void)
{
    s_sd_ok = try_mount_sd();
    if (s_sd_ok) {
        snprintf(s_dir, sizeof(s_dir), "/sd/guard");
        mkdir(s_dir, 0755);
    } else {
        snprintf(s_dir, sizeof(s_dir), "/spiffs/guard");
        mkdir(s_dir, 0755);
    }
    snprintf(s_path_base, sizeof(s_path_base), "%s/base.png", s_dir);
    snprintf(s_path_now,  sizeof(s_path_now),  "%s/now.png",  s_dir);
}

/* ---------------------------------------------------------------------------
 * PNG 编码：160×120 8bit 调色板索引 → PNG（zlib 存储块，无压缩，约 15.4KB）
 * ------------------------------------------------------------------------- */
static uint32_t crc_tab[256];
static bool s_crc_ready;

static void crc_init(void)
{
    if (s_crc_ready) return;
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        crc_tab[i] = c;
    }
    s_crc_ready = true;
}

static uint32_t crc32_buf(uint32_t crc, const uint8_t *d, size_t n)
{
    for (size_t i = 0; i < n; i++) crc = crc_tab[(crc ^ d[i]) & 0xFF] ^ (crc >> 8);
    return crc;
}

static uint32_t adler32_buf(uint32_t a, const uint8_t *d, size_t n)
{
    uint32_t s1 = a & 0xFFFF, s2 = (a >> 16) & 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        s1 = (s1 + d[i]) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    return (s2 << 16) | s1;
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

static uint8_t *png_put_chunk(uint8_t *p, const char *type, const uint8_t *data, size_t len)
{
    put_be32(p, (uint32_t)len); p += 4;
    memcpy(p, type, 4); p += 4;
    if (len && data) memcpy(p, data, len);
    p += len;
    uint32_t c = crc32_buf(0xFFFFFFFFu, p - 4 - len, 4 + len) ^ 0xFFFFFFFFu;
    put_be32(p, c); p += 4;
    return p;
}

/* 生成 PNG 到 PSRAM（*out 需调用者 heap_caps_free）。返回长度，0=失败 */
static size_t png_encode(const uint8_t *idx, uint8_t **out)
{
    crc_init();
    const size_t raw_len = (size_t)GH * (GW + 1);        /* 每行 1 过滤字节 + 120 像素 */
    const size_t idat_len = 2 + 5 + raw_len + 4;         /* zlib 头 + 存储块头 + 原始数据 + adler */
    const size_t total = 8 + 25 + (12 + 768) + (12 + idat_len) + 12;

    uint8_t *buf = heap_caps_malloc(total, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) buf = malloc(total);
    if (!buf) return 0;

    uint8_t *p = buf;
    static const uint8_t sig[8] = { 0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A };
    memcpy(p, sig, 8); p += 8;

    uint8_t ihdr[13];
    put_be32(ihdr + 0, GW);
    put_be32(ihdr + 4, GH);
    ihdr[8] = 8;      /* bit depth */
    ihdr[9] = 3;      /* color type: indexed */
    ihdr[10] = 0; ihdr[11] = 0; ihdr[12] = 0;
    p = png_put_chunk(p, "IHDR", ihdr, sizeof(ihdr));

    uint8_t plte[768];
    for (int i = 0; i < 256; i++) {
        uint16_t v = s_palette[i];
        uint8_t r = (uint8_t)(((v >> 11) & 0x1F) * 255 / 31);
        uint8_t g = (uint8_t)(((v >> 5) & 0x3F) * 255 / 63);
        uint8_t b = (uint8_t)((v & 0x1F) * 255 / 31);
        plte[i * 3] = r; plte[i * 3 + 1] = g; plte[i * 3 + 2] = b;
    }
    p = png_put_chunk(p, "PLTE", plte, sizeof(plte));

    /* IDAT */
    uint8_t *idat_hdr = p;                 /* 用于后面算 CRC */
    put_be32(p, (uint32_t)idat_len); p += 4;
    memcpy(p, "IDAT", 4); p += 4;
    uint8_t *z = p;
    z[0] = 0x78; z[1] = 0x01; p += 2;      /* zlib header */
    p[0] = 0x01;                           /* BFINAL=1, BTYPE=00 (stored) */
    p[1] = (uint8_t)(raw_len & 0xFF);
    p[2] = (uint8_t)((raw_len >> 8) & 0xFF);
    p[3] = (uint8_t)(~raw_len & 0xFF);
    p[4] = (uint8_t)((~raw_len >> 8) & 0xFF);
    p += 5;

    uint8_t *raw_start = p;
    for (int y = 0; y < GH; y++) {
        *p++ = 0x00;                       /* filter: None */
        memcpy(p, idx + (size_t)y * GW, GW);
        p += GW;
    }
    uint32_t ad = adler32_buf(1, raw_start, raw_len);
    put_be32(p, ad); p += 4;

    uint32_t crc = crc32_buf(0xFFFFFFFFu, idat_hdr + 4, 4 + idat_len) ^ 0xFFFFFFFFu;
    put_be32(p, crc); p += 4;

    p = png_put_chunk(p, "IEND", NULL, 0);
    (void)z;

    *out = buf;
    return (size_t)(p - buf);
}

static bool save_file_atomic(const char *path, const uint8_t *data, size_t len)
{
    char tmp[80];
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    FILE *f = fopen(tmp, "wb");
    if (!f) return false;
    size_t w = fwrite(data, 1, len, f);
    fclose(f);
    if (w != len) { remove(tmp); return false; }
    remove(path);
    return rename(tmp, path) == 0;
}

static bool save_png(const char *path, const uint8_t *idx, uint8_t **cache, size_t *cache_len)
{
    uint8_t *png = NULL;
    size_t n = png_encode(idx, &png);
    if (!n) {
        ESP_LOGE(TAG, "PNG 编码失败");
        return false;
    }
    bool ok = save_file_atomic(path, png, n);
    if (!ok) ESP_LOGE(TAG, "写文件失败: %s", path);
    else     ESP_LOGI(TAG, "热像快照已保存: %s（%u 字节）", path, (unsigned)n);
    if (cache) {
        if (*cache) heap_caps_free(*cache);
        *cache = png;
        *cache_len = n;
    } else {
        heap_caps_free(png);
    }
    return ok;
}

/* ---------------------------------------------------------------------------
 * 触发：先断继电器 → 锁定 → 后台保存/播报/AI
 * 调用时 s_mtx 已持有
 * ------------------------------------------------------------------------- */
static void trigger_locked(int level)
{
    int64_t now_ms = esp_timer_get_time() / 1000;

    /* 1) 立即断继电器（本地优先，不等云端/播报） */
    uint8_t res = 0xFF;
    esp_err_t e = cmd_link_send_arg(CMD_RELAY_OFF, 0, &res);
    if (e != ESP_OK || res != CMD_RESULT_OK) {
        ESP_LOGE(TAG, "触发断电：第一次断继电器失败(%s res=%u)，重试一次",
                 esp_err_to_name(e), res);
        e = cmd_link_send_arg(CMD_RELAY_OFF, 0, &res);
    }
    if (e != ESP_OK || res != CMD_RESULT_OK) {
        ESP_LOGE(TAG, "⚠ 触发断电：断继电器命令失败(%s res=%u)！", esp_err_to_name(e), res);
        /* 再试一次兜底：如果还失败也继续进入锁定+播报 */
    } else {
        ESP_LOGI(TAG, "⚠ 触发断电：继电器已断开（level=%d）", level);
    }
    s_relay_on = false;

    /* 2) 锁定 + 写 NVS */
    s_locked = true;
    save_locked_flag(true);

    /* 3) 记录事件（当前帧拷贝到 s_evt_now） */
    s_ev_seq++;
    save_evseq();
    s_ev_level = level;
    s_ev_tmax = s_latest_tmax;
    s_ev_tmin = s_latest_tmin;
    s_ev_btmax = s_have_base ? s_base_tmax : 0;
    s_ev_ts_ms = now_ms;
    s_ev_epoch = (int64_t)time(NULL);
    s_ev_ai_state = AI_STATE_RUN;
    s_ev_ai_text[0] = 0;
    s_ev_pending_ai = true;
    s_ev_last_try_ms = 0;
    memcpy(s_evt_now, s_latest, FRAME_N);

    ESP_LOGW(TAG, "========== 过热保护触发：level=%d（%s） tmax=%.2f℃ tmin=%.2f℃ 基准=%.2f℃ seq=%d ==========",
             level, level == EV_LEVEL_CUT ? "损坏温度档" : "报警温度档",
             s_latest_tmax / 100.0, s_latest_tmin / 100.0,
             s_have_base ? s_base_tmax / 100.0 : 0.0, s_ev_seq);

    if (s_q) {
        int v = level;
        xQueueSend(s_q, &v, 0);
    }
}

/* ---------------------------------------------------------------------------
 * 云端 AI 对比（worker 任务里跑）
 * ------------------------------------------------------------------------- */
static void sanitize_reply(char *s)
{
    /* 去掉首尾空白/引号/换行，压掉换行 */
    char *p = s;
    while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t' || *p == '"') p++;
    size_t n = strlen(p);
    while (n > 0 && (p[n-1] == ' ' || p[n-1] == '\n' || p[n-1] == '\r' || p[n-1] == '\t' ||
                     p[n-1] == '"')) p[--n] = 0;
    for (size_t i = 0; p[i]; i++) {
        if (p[i] == '\n' || p[i] == '\r') p[i] = ' ';
    }
    if (p != s) memmove(s, p, n + 1);
}

static void try_ai_compare(bool allow_speak)
{
    int seq = s_ev_seq;
    int level = s_ev_level;
    int32_t tmax = s_ev_tmax, tmin = s_ev_tmin, btmax = s_ev_btmax;

    s_ev_last_try_ms = esp_timer_get_time() / 1000;

    bool online = web_monitor_wifi_connected() && web_monitor_ai_configured();
    if (!online || !s_png_base || !s_png_now || !s_png_base_len || !s_png_now_len) {
        ESP_LOGW(TAG, "AI 对比暂不可用：%s%s", online ? "" : "未联网/无 Key ",
                 (s_png_base && s_png_now) ? "" : "缺少快照");
        s_ev_ai_state = AI_STATE_FAIL;
        s_ev_pending_ai = true;
        if (allow_speak) voice_ai_play_local_alert();
        return;
    }

    char prompt[600];
    snprintf(prompt, sizeof(prompt),
             "这是电路板过热保护器的热像对比任务。第一张图是被测板上电瞬间的基准热成像图（最高温 %.1f 摄氏度）；"
             "第二张图是触发%s时的当前热成像图（最高温 %.1f 摄氏度，最低温 %.1f 摄氏度，报警阈值 %.1f 摄氏度，损坏阈值 %.1f 摄氏度）。"
             "请对比两张热成像图，用一句话简短中文（35字以内，口语化、适合直接朗读）说明画面哪个方位温度明显升高、是否存在异常发热，并提示已断电。"
             "不要使用Markdown、列表或括号注释。",
             btmax / 100.0,
             level == EV_LEVEL_CUT ? "损坏温度" : "报警温度",
             tmax / 100.0, tmin / 100.0,
             s_thr_warn / 10.0, s_thr_cut / 10.0);

    ESP_LOGI(TAG, "开始云端 AI 热像对比（%s 字节 + %s 字节 PNG）…",
             "", "");
    ESP_LOGI(TAG, "基准图 %u 字节，当前图 %u 字节", (unsigned)s_png_base_len, (unsigned)s_png_now_len);

    char *reply = heap_caps_malloc(LLM_REPLY_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!reply) reply = malloc(LLM_REPLY_MAX);
    if (!reply) {
        s_ev_ai_state = AI_STATE_FAIL;
        if (allow_speak) voice_ai_play_local_alert();
        return;
    }
    reply[0] = 0;

    int64_t t0 = esp_timer_get_time();
    esp_err_t err = llm_vision_compare(web_monitor_api_key(), web_monitor_ai_host(),
                                       prompt,
                                       s_png_base, s_png_base_len,
                                       s_png_now, s_png_now_len,
                                       reply, LLM_REPLY_MAX);
    int64_t dt = (esp_timer_get_time() - t0) / 1000;
    ESP_LOGI(TAG, "AI 对比返回 %s（%lld ms）：%s", esp_err_to_name(err),
             (long long)dt, err == ESP_OK ? reply : "（失败）");

    if (err == ESP_OK && reply[0]) {
        sanitize_reply(reply);
        if (s_ev_seq == seq) {
            strncpy(s_ev_ai_text, reply, sizeof(s_ev_ai_text) - 1);
            s_ev_ai_text[sizeof(s_ev_ai_text) - 1] = 0;
            s_ev_ai_state = AI_STATE_DONE;
            s_ev_pending_ai = false;
        }
        if (allow_speak) {
            if (!voice_ai_speak(reply)) {
                /* 语音任务不可用（比如 AI 开关关了）→ 本地兜底 */
                voice_ai_play_local_alert();
            }
        }
    } else {
        if (s_ev_seq == seq) {
            s_ev_ai_state = AI_STATE_FAIL;
            s_ev_pending_ai = true;
        }
        if (allow_speak) voice_ai_play_local_alert();
    }
    heap_caps_free(reply);
}

/* ---------------------------------------------------------------------------
 * 后台任务：处理触发（存图 + AI + 播报）与失败补发
 * ------------------------------------------------------------------------- */
static volatile bool s_worker_running;

/* 重型任务（只在触发后临时创建，12KB 内部栈）：
 * 保存事件图 PNG → 云端 AI 对比/播报 → 失败每 15s 补发 */
static void guard_worker_task(void *arg)
{
    (void)arg;
    const int my_seq = s_ev_seq;

    /* 1) 保存当前图 PNG（基准图在继电器闭合时已保存） */
    uint8_t *snap = heap_caps_malloc(FRAME_N, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (snap) {
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        memcpy(snap, s_evt_now, FRAME_N);
        xSemaphoreGive(s_mtx);
        save_png(s_path_now, snap, &s_png_now, &s_png_now_len);
        heap_caps_free(snap);
    }

    /* 2) AI 对比 + 播报（先断继电器已经在 thermal 任务里做完了） */
    try_ai_compare(true);

    /* 3) 失败补发：每 15s 重试一次 AI 对比（不重复播报）；有新事件则退出让位 */
    while (s_ev_pending_ai && s_ev_ai_state == AI_STATE_FAIL && s_ev_seq == my_seq) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (s_ev_seq != my_seq) break;
        int64_t now = esp_timer_get_time() / 1000;
        if (s_ev_pending_ai && s_ev_ai_state == AI_STATE_FAIL &&
            now - s_ev_last_try_ms > 15000 &&
            web_monitor_wifi_connected() && web_monitor_ai_configured()) {
            ESP_LOGI(TAG, "补发 AI 对比（seq=%d）…", s_ev_seq);
            try_ai_compare(false);
        }
    }
    s_worker_running = false;
    vTaskDelete(NULL);
}

/* 轻量监听任务（开机常驻，4KB 栈）：只等触发队列，收到后再临时创建 12KB 对比任务。
 * 这样开机不会因为多占 12KB 内部 RAM 而让 USB 热像取流的 DMA 传输分配失败。 */
static void guard_task(void *arg)
{
    (void)arg;
    for (;;) {
        int lvl = 0;
        if (xQueueReceive(s_q, &lvl, portMAX_DELAY) == pdTRUE) {
            /* 等上一次对比任务退出（有新事件时它会自己让位） */
            int wait = 0;
            while (s_worker_running && wait++ < 100) {
                vTaskDelay(pdMS_TO_TICKS(200));
            }
            s_worker_running = true;
            if (xTaskCreate(guard_worker_task, "guard_work", 12288, NULL, 5, NULL) != pdPASS) {
                ESP_LOGE(TAG, "创建 AI 对比任务失败（内存不足）→ 仅本地兜底播报");
                s_ev_ai_state = AI_STATE_FAIL;
                voice_ai_play_local_alert();
                s_worker_running = false;
            }
        }
    }
}

/* ---------------------------------------------------------------------------
 * 帧回调：保留最近一帧 + 阈值判定
 * ------------------------------------------------------------------------- */
void guard_on_frame(const uint8_t *idx, uint16_t w, uint16_t h,
                    int32_t tmax_mc, int32_t tmin_mc, float fps)
{
    (void)fps;
    if (!s_inited || !s_mtx) return;
    if (!idx || w != GW || h != GH) return;

    xSemaphoreTake(s_mtx, portMAX_DELAY);

    memcpy(s_latest, idx, FRAME_N);
    s_latest_tmax = tmax_mc;
    s_latest_tmin = tmin_mc;
    s_have_frame = true;

    int64_t now = esp_timer_get_time();

    if (s_relay_on && !s_locked) {
        int32_t cut_mc  = s_thr_cut  * 100;      /* 0.1℃ → 0.01℃ */
        int32_t warn_mc = s_thr_warn * 100;

        /* 损坏档：连续 N 帧 >= 阈值 */
        if (tmax_mc >= cut_mc) {
            s_cut_cnt++;
            if (s_cut_cnt >= s_cut_n) {
                trigger_locked(EV_LEVEL_CUT);
                xSemaphoreGive(s_mtx);
                return;
            }
        } else {
            s_cut_cnt = 0;
        }

        /* 报警档：>= 阈值 持续 warn_ms */
        if (tmax_mc >= warn_mc) {
            if (!s_warn_active) {
                s_warn_active = true;
                s_warn_t0 = now;
            } else if ((now - s_warn_t0) >= (int64_t)s_warn_ms * 1000) {
                trigger_locked(EV_LEVEL_WARN);
                xSemaphoreGive(s_mtx);
                return;
            }
        } else if (tmax_mc < warn_mc - 500) {
            /* 回落 5℃ 以上才清零计时（滞回，防阈值抖动反复计时） */
            s_warn_active = false;
        }
    } else {
        s_cut_cnt = 0;
        s_warn_active = false;
    }

    xSemaphoreGive(s_mtx);
}

/* ---------------------------------------------------------------------------
 * 继电器控制
 * ------------------------------------------------------------------------- */
bool guard_set_relay(bool on)
{
    if (!s_inited) return false;
    if (on && s_locked) {
        ESP_LOGW(TAG, "锁定状态：拒绝闭合继电器（请先人工解除锁定）");
        return false;
    }

    uint8_t res = 0xFF;
    esp_err_t e = cmd_link_send_arg(on ? CMD_RELAY_ON : CMD_RELAY_OFF, 0, &res);
    bool ok = (e == ESP_OK && res == CMD_RESULT_OK);
    if (!ok) {
        ESP_LOGE(TAG, "继电器%s失败：%s res=%u", on ? "闭合" : "断开", esp_err_to_name(e), res);
        return false;
    }

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_relay_on = on;
    s_cut_cnt = 0;
    s_warn_active = false;
    if (on) {
        voice_ai_clear_await_power();
        /* 被测板上电瞬间：保存热像基准图 */
        if (s_have_frame) {
            memcpy(s_base, s_latest, FRAME_N);
            s_base_tmax = s_latest_tmax;
            s_base_tmin = s_latest_tmin;
            s_have_base = true;
            save_png(s_path_base, s_base, &s_png_base, &s_png_base_len);
            ESP_LOGI(TAG, "已进入监测（继电器闭合），基准图已抓取：最高 %.2f℃",
                     s_base_tmax / 100.0);
        } else {
            s_have_base = false;
            ESP_LOGW(TAG, "已闭合继电器，但当前还没有热像帧，基准图未抓取");
        }
    } else {
        ESP_LOGI(TAG, "继电器已断开，停止监测");
    }
    xSemaphoreGive(s_mtx);
    return true;
}

int guard_power_on(void)
{
    if (s_locked) return 1;
    return guard_set_relay(true) ? 0 : 2;
}

bool guard_relay_on(void) { return s_relay_on; }
bool guard_locked(void)   { return s_locked; }

void guard_reset(void)
{
    if (!s_inited) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    bool was = s_locked;
    s_locked = false;
    s_cut_cnt = 0;
    s_warn_active = false;
    save_locked_flag(false);
    xSemaphoreGive(s_mtx);

    ESP_LOGW(TAG, "人工解除锁定（原状态: %s）→ 播报「是否上电」", was ? "锁定" : "未锁定");
    voice_ai_ask_power();       /* 播本地提示音「已解除锁定，是否上电？请说上电」并开启“上电”监听 */
}

/* ---------------------------------------------------------------------------
 * 配置读写 / 状态查询（网页用）
 * ------------------------------------------------------------------------- */
void guard_get_cfg(int *thr_warn, int *thr_cut, int *warn_ms, int *cut_n)
{
    if (thr_warn) *thr_warn = s_thr_warn;
    if (thr_cut)  *thr_cut  = s_thr_cut;
    if (warn_ms)  *warn_ms  = s_warn_ms;
    if (cut_n)    *cut_n    = s_cut_n;
}

bool guard_set_cfg(int thr_warn, int thr_cut, int warn_ms, int cut_n)
{
    if (thr_warn >= 100 && thr_warn <= 1500) s_thr_warn = thr_warn;
    if (thr_cut  >= 100 && thr_cut  <= 1500) s_thr_cut  = thr_cut;
    if (warn_ms  >= 100 && warn_ms  <= 60000) s_warn_ms = warn_ms;
    if (cut_n    >= 1   && cut_n    <= 30)   s_cut_n   = cut_n;
    if (s_thr_cut <= s_thr_warn) s_thr_cut = s_thr_warn + 50;
    cfg_save();
    ESP_LOGI(TAG, "阈值已更新：报警 %.1f℃/%dms，损坏 %.1f℃/%d帧（已存 NVS）",
             s_thr_warn / 10.0, s_warn_ms, s_thr_cut / 10.0, s_cut_n);
    return true;
}

static void json_escape(const char *in, char *out, size_t cap)
{
    size_t j = 0;
    for (size_t i = 0; in && in[i] && j + 2 < cap; i++) {
        char c = in[i];
        if (c == '"' || c == '\\') { out[j++] = '\\'; out[j++] = c; }
        else if (c == '\n') out[j++] = ' ';
        else if (c == '\r') continue;
        else out[j++] = c;
    }
    out[j] = 0;
}

size_t guard_event_json(char *out, size_t cap)
{
    char esc[400];
    json_escape(s_ev_ai_text, esc, sizeof(esc));
    int n = snprintf(out, cap,
        "{\"locked\":%d,\"relay\":%d,\"seq\":%d,\"level\":%d,"
        "\"tmax\":%ld,\"tmin\":%ld,\"btmax\":%ld,"
        "\"ts\":%lld,\"epoch\":%lld,\"ai\":%d,\"aitext\":\"%s\","
        "\"tw\":%d,\"tc\":%d,\"wms\":%d,\"cn\":%d,\"sd\":%d}",
        s_locked ? 1 : 0, s_relay_on ? 1 : 0, s_ev_seq, s_ev_level,
        (long)s_ev_tmax, (long)s_ev_tmin, (long)s_ev_btmax,
        (long long)s_ev_ts_ms, (long long)s_ev_epoch,
        s_ev_ai_state, esc,
        s_thr_warn, s_thr_cut, s_warn_ms, s_cut_n, s_sd_ok ? 1 : 0);
    return (n > 0) ? (size_t)n : 0;
}

const char *guard_img_path(bool base_img)
{
    return base_img ? s_path_base : s_path_now;
}

/* ---------------------------------------------------------------------------
 * 初始化 / 启动
 * ------------------------------------------------------------------------- */
esp_err_t guard_init(void)
{
    cfg_load();
    s_mtx = xSemaphoreCreateMutex();
    s_q = xQueueCreate(4, sizeof(int));
    if (!s_mtx || !s_q) return ESP_ERR_NO_MEM;

    s_latest  = heap_caps_malloc(FRAME_N, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_base    = heap_caps_malloc(FRAME_N, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_evt_now = heap_caps_malloc(FRAME_N, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_latest || !s_base || !s_evt_now) {
        ESP_LOGE(TAG, "热像快照缓冲分配失败");
        return ESP_ERR_NO_MEM;
    }
    memset(s_latest, 0, FRAME_N);
    memset(s_base, 0, FRAME_N);
    memset(s_evt_now, 0, FRAME_N);

    setup_storage();

    s_inited = true;
    ESP_LOGI(TAG, "过热保护初始化：报警 %.1f℃/%dms，损坏 %.1f℃/%d帧，锁定=%d，存储=%s",
             s_thr_warn / 10.0, s_warn_ms, s_thr_cut / 10.0, s_cut_n,
             s_locked ? 1 : 0, s_dir);
    return ESP_OK;
}

esp_err_t guard_start(void)
{
    if (!s_inited) return ESP_ERR_INVALID_STATE;
    /* 4KB 轻量监听任务（重型 AI 对比任务在触发后临时创建，见 guard_task 注释） */
    BaseType_t r = xTaskCreatePinnedToCore(guard_task, "guard", 4096, NULL, 4, &s_task, 0);
    if (r != pdPASS) return ESP_ERR_NO_MEM;
    ESP_LOGI(TAG, "过热保护任务已启动");
    return ESP_OK;
}