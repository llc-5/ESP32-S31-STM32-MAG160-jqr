#include "board_audio.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define BA_I2C_SCL   50
#define BA_I2C_SDA   51
#define BA_I2S_MCLK  52
#define BA_I2S_BCLK  53
#define BA_I2S_WS    55
#define BA_I2S_DIN   54   /* codec -> ESP ：板载麦录音 */
#define BA_I2S_DOUT  56   /* ESP -> codec ：喇叭放音 */
#define BA_PA_GPIO   57   /* NS4150B 使能，高有效（由 ES8311 驱动托管） */

#define BA_SR        16000
#define BA_CH        2

/* 是否给 codec 送 MCLK。
 * 参考工程（ESP32-S31-Modules）实测：板载 codec 不接 MCLK、由 BCLK 派生最稳；
 * 一旦 use_mclk=true 而 MCLK 引脚没真正到位，表现就是「能开 codec、放音正常、录音全零」。
 * GPIO52 这个 MCLK 来自第三方资料、从未用示波器验证，所以默认先走 BCLK 派生。 */
#define BA_USE_MCLK 0
/* 麦克风 PGA 增益(dB)。30dB 实测峰值只有 800 多，唤醒词容易漏；
 * 但 33.5dB 在近讲时峰值直接顶到 32768 满量程（波形削平），模型同样不认。
 * 折中到 27dB，配合前端线性增益 1.2 留足余量。 */
#define BA_MIC_GAIN_DB 24.0f

/* 关键：所有读写都必须带超时。上一版读没超时，RX 一没数据就整任务僵死。 */
#define BA_WRITE_TIMEOUT_MS 500
#define BA_READ_TIMEOUT_MS  200

static const char *TAG = "AUDIO";

/* ---------- 常驻送静音：I2S 全双工时 TX 才是时钟源 ----------
 * 以前是「录音前顺手写一帧静音」，写完就空着，FIFO 一空 BCLK/WS 就抽一下，
 * codec 随之丢一帧，表现就是录音里随机冒出全零帧（实测 6~13%）。
 * 现在改成一个独立任务持续写 10ms 静音，时钟不断，录音才连续。 */
static SemaphoreHandle_t s_tx_mtx;
static volatile bool s_keep_run;
static volatile bool s_keep_pause;

/* 播报源：只由送静音任务读、按 10ms 一块顺序写进 I2S。
 * 单写者 + 连续供数 = 时钟不断、零块不插进人声，播放时长等于音频本身。 */
static const int16_t *s_pb_src;
static volatile int   s_pb_total;   /* 总帧数，0 表示没有播报 */
static volatile int   s_pb_pos;

/* 直通试听期间要让出 TX，否则送静音的零块会夹进人声里 */
void ba_keepalive_pause(bool pause)
{
    s_keep_pause = pause;
}

/* ---------- 环形缓冲 + 专用接收任务 ----------
 * 原来「录音读一帧、跑一遍前端」串在同一个任务里，读的节奏被算力拖着走，
 * RX 的 DMA 一旦溢出就返回整块全零，录音里因此随机出现 32ms 空洞。
 * 现在拆成：接收任务只负责不停读、塞进 3 秒环形缓冲；识别任务只管取。
 * 两边解耦，前端算多久都不会把录音挖洞。 */
#define BA_RING_FRAMES (BA_SR * 3)
static int16_t s_ring[BA_RING_FRAMES];
static volatile int s_ring_w;
static volatile int s_ring_r;
static volatile bool s_cap_run;

static int ring_avail(void)
{
    int n = s_ring_w - s_ring_r;
    if (n < 0) {
        n += BA_RING_FRAMES;
    }
    return n;
}

static volatile int cap_reads;
static volatile int cap_frames;

static i2c_master_bus_handle_t s_bus;
static i2s_chan_handle_t s_tx;
static i2s_chan_handle_t s_rx;
static esp_codec_dev_handle_t s_dev;
static int s_user_vol = 100;        /* 用户设定音量（0~100），ba_set_volume 更新 */
static bool s_ready;
static ba_selftest_t s_st;

bool ba_ready(void)
{
    return s_ready;
}

/* 积压帧数：联网上传期间没人取数据，回来后要先把旧的丢掉再听 */
int ba_rx_backlog(void)
{
    return s_cap_run ? ring_avail() : 0;
}

/* 写满一整块。带 200ms 等待：正常时按实时速率节流（10ms 一块），
 * 万一 DMA 出问题也只是 200ms 后返回错误，绝不会把任务永久挂住。 */
static esp_err_t tx_write_all(const int16_t *buf, int frames)
{
    size_t want = (size_t)frames * BA_CH * sizeof(int16_t);
    size_t done = 0;
    int tries = 0;
    while (done < want) {
        size_t w = 0;
        esp_err_t err = i2s_channel_write(s_tx, (const char *)buf + done, want - done, &w,
                                          pdMS_TO_TICKS(200));
        if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
            return err;
        }
        if (w > 0) {
            done += w;
            tries = 0;
            continue;
        }
        if (++tries > 3) {          /* 600ms 还写不进：放弃这一块 */
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return ESP_OK;
}

/* ---- 播报：直写 I2S TX ----
 * 之前直写会卡死，根因是 GPIO56(DOUT) 被 thermal_preview 里的按键占用，DMA 出不去。
 * 该冲突已解除，现在回到直写路径（非阻塞 + 重试，绝不挂住任务）。 */
esp_err_t ba_play_push(const int16_t *stereo, int frames)
{
    if (!s_ready || s_tx == NULL || stereo == NULL || frames <= 0) {
        return ESP_ERR_INVALID_STATE;
    }
    return ba_play_pcm(stereo, frames);
}

/* 播报交给送静音任务顺序喂：调用方只需保证 stereo 在播完前有效 */
esp_err_t ba_play_start(const int16_t *stereo, int frames)
{
    if (!s_ready || !s_keep_run || stereo == NULL || frames <= 0) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 播报前把通路拉到最大：DAC 音量 100 + 功放使能脚显式拉高。
     * 之前只靠 esp_codec_dev 打开时的默认值，音量偏小，听感上像"没出声"。 */
    if (s_dev) {
        esp_codec_dev_set_out_vol(s_dev, s_user_vol);
    }
    gpio_set_direction((gpio_num_t)BA_PA_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)BA_PA_GPIO, 1);

    int guard = 0;
    while (s_pb_total > 0 && guard++ < 300) {   /* 上一段还没放完，最多等 3 秒 */
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    s_pb_src = stereo;
    s_pb_pos = 0;
    s_pb_total = frames;
    return ESP_OK;
}

bool ba_play_busy(void)
{
    return s_pb_total > 0;
}

int ba_pa_level(void)
{
    return gpio_get_level((gpio_num_t)BA_PA_GPIO);
}

/* 走 codec 设备路径放音：由 esp_codec_dev 负责 enable / 解除静音 / 拉高功放脚。
 * GPIO56 冲突解除后这条路才第一次真正可用，是 ES8311 的标准用法。 */
esp_err_t ba_play_codec(const int16_t *stereo, int frames)
{
    if (s_dev == NULL || stereo == NULL || frames <= 0) {
        return ESP_ERR_INVALID_STATE;
    }
    s_keep_pause = true;                 /* 暂停送静音，避免零块夹进人声 */
    vTaskDelay(pdMS_TO_TICKS(30));
    int ret = esp_codec_dev_write(s_dev, (void *)stereo, frames * BA_CH * (int)sizeof(int16_t));
    s_keep_pause = false;
    ESP_LOGI(TAG, "codec 放音: %d 帧 -> ret=%d, 功放脚=%d", frames, ret, ba_pa_level());
    return (ret == ESP_CODEC_DEV_OK) ? ESP_OK : ESP_FAIL;
}

/* 手动设置功放使能脚，用来判断到底能不能拉高、高有效还是低有效 */
esp_err_t ba_pa_set(int level)
{
    esp_err_t e1 = gpio_set_direction((gpio_num_t)BA_PA_GPIO, GPIO_MODE_OUTPUT);
    esp_err_t e2 = gpio_set_level((gpio_num_t)BA_PA_GPIO, level ? 1 : 0);
    int rd = gpio_get_level((gpio_num_t)BA_PA_GPIO);
    ESP_LOGI(TAG, "PA 设置: 目标=%d dir=%s set=%s 读回=%d", level,
             esp_err_to_name(e1), esp_err_to_name(e2), rd);
    return (rd == (level ? 1 : 0)) ? ESP_OK : ESP_FAIL;
}

/* 直接读 ES8311 寄存器：用来确认 DAC 有没有被静音、数字音量是不是 0 */
esp_err_t ba_set_volume(int vol)
{
    if (vol < 0) vol = 0;
    if (vol > 100) vol = 100;
    s_user_vol = vol;
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_codec_dev_set_out_vol(s_dev, vol);
}

esp_err_t ba_codec_reg(uint8_t reg, uint8_t *val)
{
    if (s_bus == NULL || val == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ES8311_CODEC_DEFAULT_ADDR,
        .scl_speed_hz = 100000,
    };
    i2c_master_dev_handle_t d = NULL;
    esp_err_t e = i2c_master_bus_add_device(s_bus, &dc, &d);
    if (e != ESP_OK) {
        return e;
    }
    e = i2c_master_transmit_receive(d, &reg, 1, val, 1, 100);
    i2c_master_bus_rm_device(d);
    return e;
}

static void tx_keepalive_task(void *arg)
{
    const int fr = BA_SR / 100; /* 10ms 一块：实测 160/240/320 帧里最快（240、320 会跨描述符多等一次） */
    int16_t *z = calloc((size_t)fr * BA_CH, sizeof(int16_t));
    if (z == NULL) {
        ESP_LOGE(TAG, "送静音任务内存不足");
        vTaskDelete(NULL);
        return;
    }
    /* 关掉 auto_clear 后，i2s_channel_write 在 DMA 还有空位时会「立刻返回」而不阻塞，
     * 不加节拍就是 100% 忙等，把同核的 HTTP 任务饿死（网页 15 秒超时就是这么来的）。
     * 用 vTaskDelayUntil 钉住 10ms 节拍：写入本身阻塞超过 10ms 就立即返回，不会叠加延迟。 */
    TickType_t next = xTaskGetTickCount();
    while (s_keep_run) {
        /* 播报期间不送静音，把这一块让给人声（不暂停任务，否则 TX 断数、时钟停） */
        int total = s_pb_total;
        int pos = s_pb_pos;
        if (total > 0 && pos < total) {
            int n = total - pos;
            if (n > fr) {
                n = fr;
            }
            tx_write_all(s_pb_src + (size_t)pos * BA_CH, n);
            s_pb_pos = pos + n;
            if (pos + n >= total) {
                s_pb_total = 0;
                s_pb_pos = 0;
            }
            vTaskDelayUntil(&next, pdMS_TO_TICKS(10));
            continue;
        }
        if (s_keep_pause) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        if (s_tx_mtx == NULL || xSemaphoreTake(s_tx_mtx, pdMS_TO_TICKS(100)) == pdTRUE) {
            tx_write_all(z, fr); /* 写满才返回，天然按 10ms 节流 */
            if (s_tx_mtx) {
                xSemaphoreGive(s_tx_mtx);
            }
        }
        vTaskDelayUntil(&next, pdMS_TO_TICKS(10));
    }
    free(z);
    vTaskDelete(NULL);
}

/* 接收任务：只读不处理，20ms 一块塞进环形缓冲。读得越勤，DMA 越不会溢出 */
static void rx_capture_task(void *arg)
{
    const int fr = BA_SR / 50; /* 20ms = 320 帧 */
    int16_t *st = malloc((size_t)fr * BA_CH * sizeof(int16_t));
    if (st == NULL) {
        ESP_LOGE(TAG, "接收任务内存不足");
        s_cap_run = false;
        vTaskDelete(NULL);
        return;
    }
    while (s_cap_run) {
        const size_t want = (size_t)fr * BA_CH * sizeof(int16_t);
        size_t filled = 0;
        /* 关键：i2s_channel_read 一次只吐一个 DMA 块（这里 240 帧 ×2ch = 960 字节），
         * 要 320 帧时会先给 960 字节再超时。以前把这种“部分读到”当失败整块丢成静音，
         * 录音里那些 32ms 空洞就是这么来的。现在累加补齐，一个字节都不丢。 */
        while (s_cap_run && filled < want) {
            size_t got = 0;
            esp_err_t err = i2s_channel_read(s_rx, (char *)st + filled, want - filled, &got,
                                             pdMS_TO_TICKS(100));
            filled += got;
            if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
                break;
            }
        }
        cap_reads++;
        if (filled < want) {
            if (cap_reads % 50 == 1) {
                ESP_LOGW(TAG, "接收任务：补块失败 %u/%u，累计入环 %d 帧", (unsigned)filled,
                         (unsigned)want, cap_frames);
            }
            continue;
        }
        for (int i = 0; i < fr; i++) {
            int nw = (s_ring_w + 1) % BA_RING_FRAMES;
            if (nw == s_ring_r) { /* 满了就丢最旧的一帧，绝不阻塞 */
                s_ring_r = (s_ring_r + 1) % BA_RING_FRAMES;
            }
            s_ring[s_ring_w] = st[i * BA_CH];
            s_ring_w = nw;
        }
        cap_frames += fr;
    }
    free(st);
    vTaskDelete(NULL);
}

esp_err_t ba_start_keepalive(void)
{
    if (!s_ready || s_tx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_keep_run) {
        return ESP_OK;
    }
    if (s_tx_mtx == NULL) {
        s_tx_mtx = xSemaphoreCreateMutex();
    }
    s_keep_run = true;
    /* 送静音任务必须常驻：它是 TX 的唯一写者，空闲喂零、播报喂人声，
     * 这样 BCLK/WS 一直连续，录音不会有空帧，播报也不会被补零挤慢。 */
    /* 绑到 core 1：core 0 上已经有 thermal(6)、rx_capture(7)、httpd，
     * 这个任务每 10ms 都要写一次 I2S，留在 core 0 会把网页和取流一起拖慢。 */
    BaseType_t ok = xTaskCreatePinnedToCore(tx_keepalive_task, "ba_txka", 3072, NULL, 4, NULL, 1);
    if (ok != pdPASS) {
        s_keep_run = false;
        ESP_LOGE(TAG, "送静音任务创建失败");
        return ESP_ERR_NO_MEM;
    }
    /* 同步启动接收任务：只干“不停读进环形缓冲”这一件事 */
    s_cap_run = true;
    ok = xTaskCreatePinnedToCore(rx_capture_task, "ba_rxcap", 3072, NULL, 7, NULL, 0);
    if (ok != pdPASS) {
        s_cap_run = false;
        ESP_LOGW(TAG, "接收任务创建失败，退回同步读");
    }
    ESP_LOGI(TAG, "送静音 + 录音接收任务已启动（环形缓冲 %d 帧 / %.1f 秒）",
             BA_RING_FRAMES, (float)BA_RING_FRAMES / BA_SR);
    return ESP_OK;
}

/* 放音/录音走 i2s 通道直连：可控超时，出问题能立刻看出来，不会死等 */
esp_err_t ba_play_pcm(const int16_t *stereo, int frames)
{
    if (!s_ready || s_tx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 必须拿到锁才能写：I2S 的 write 不是可重入的，
     * 两个任务同时写会让驱动内部互锁，表现就是放音永久卡死（块 1 就再也不返回）。
     * 所以拿不到锁宁可放弃本次，绝不放行无锁写。 */
    if (s_tx_mtx) {
        if (xSemaphoreTake(s_tx_mtx, pdMS_TO_TICKS(2000)) != pdTRUE) {
            ESP_LOGW(TAG, "放音拿不到 TX 锁（送静音任务占着），放弃本次");
            return ESP_ERR_TIMEOUT;
        }
    }
    esp_err_t r = tx_write_all(stereo, frames);
    if (s_tx_mtx) {
        xSemaphoreGive(s_tx_mtx);
    }
    return r;
}

esp_err_t ba_record(int16_t *stereo, int frames)
{
    if (!s_ready || s_rx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    size_t want = (size_t)frames * BA_CH * sizeof(int16_t);
    size_t got = 0;
    esp_err_t err = i2s_channel_read(s_rx, (char *)stereo, want, &got, pdMS_TO_TICKS(BA_READ_TIMEOUT_MS));
    if (err == ESP_ERR_TIMEOUT) {
        return ESP_ERR_TIMEOUT;
    }
    if (err != ESP_OK) {
        return err;
    }
    return (got == want) ? ESP_OK : ESP_ERR_INVALID_SIZE;
}

/* 取单声道（板载麦在左右声道都有，取左）
 * 若接收任务已启动，就从环形缓冲取；没启动（自检阶段）就直读。 */
esp_err_t ba_record_mono(int16_t *mono, int frames)
{
    if (!s_ready || s_rx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_cap_run) {
        int waited = 0;
        while (ring_avail() < frames) {
            if (++waited > 100) { /* 约 1 秒还没有数据 */
                return ESP_ERR_TIMEOUT;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        for (int i = 0; i < frames; i++) {
            mono[i] = s_ring[s_ring_r];
            s_ring_r = (s_ring_r + 1) % BA_RING_FRAMES;
        }
        return ESP_OK;
    }
    static int16_t *st = NULL;
    static int cap = 0;
    if (cap < frames) {
        int16_t *p = realloc(st, (size_t)frames * BA_CH * sizeof(int16_t));
        if (p == NULL) {
            return ESP_ERR_NO_MEM;
        }
        st = p;
        cap = frames;
    }
    size_t want = (size_t)frames * BA_CH * sizeof(int16_t);
    size_t got = 0;
    esp_err_t err = i2s_channel_read(s_rx, (char *)st, want, &got, pdMS_TO_TICKS(BA_READ_TIMEOUT_MS));
    if (err != ESP_OK) {
        return err;
    }
    if (got < want) {
        return ESP_ERR_INVALID_SIZE;
    }
    for (int i = 0; i < frames; i++) {
        mono[i] = st[i * 2];
    }
    return ESP_OK;
}

/* 往 TX 喂静音：全双工下 TX 才是时钟源，不喂的话 RX 会断流（实测丢块 25%）
 * 常驻送静音任务启动后这里直接返回，避免两处重复写。 */
esp_err_t ba_tx_silence(int frames)
{
    if (!s_ready || s_tx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_keep_run) {
        return ESP_OK;
    }
    static int16_t *buf = NULL;
    static int cap = 0;
    if (cap < frames) {
        int16_t *p = realloc(buf, (size_t)frames * BA_CH * sizeof(int16_t));
        if (p == NULL) {
            return ESP_ERR_NO_MEM;
        }
        memset(p, 0, (size_t)frames * BA_CH * sizeof(int16_t));
        buf = p;
        cap = frames;
    }
    size_t w = 0;
    i2s_channel_write(s_tx, buf, (size_t)frames * BA_CH * sizeof(int16_t), &w, pdMS_TO_TICKS(50));
    return ESP_OK;   /* 失败也不管，下一轮继续 */
}

esp_err_t ba_play_tone(int freq_hz, int ms, int amp)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    const int chunk_frames = BA_SR / 20; /* 50ms 一块 */
    int16_t *buf = malloc(chunk_frames * BA_CH * sizeof(int16_t));
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }
    int total = BA_SR * ms / 1000;
    int done = 0;
    double phase = 0.0;
    const double step = 2.0 * M_PI * freq_hz / BA_SR;
    esp_err_t err = ESP_OK;
    while (done < total) {
        int n = (total - done > chunk_frames) ? chunk_frames : (total - done);
        for (int i = 0; i < n; i++) {
            int16_t v = (int16_t)(amp * sin(phase));
            buf[i * 2] = v;
            buf[i * 2 + 1] = v;
            phase += step;
            if (phase > 2.0 * M_PI) {
                phase -= 2.0 * M_PI;
            }
        }
        err = ba_play_pcm(buf, n);
        if (err != ESP_OK) {
            break;
        }
        done += n;
    }
    free(buf);
    return err;
}

esp_err_t ba_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }
    memset(&s_st, 0, sizeof(s_st));
    s_st.rec_rms_l = -1;
    s_st.rec_rms_r = -1;

    /* ---------- 1. I2C 总线（控制 ES8311 寄存器）---------- */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BA_I2C_SDA,
        .scl_io_num = BA_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C 总线创建失败: %s", esp_err_to_name(err));
        return err;
    }
    s_st.i2c_bus_ok = true;

    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(s_bus, a, 30) == ESP_OK) {
            if (s_st.i2c_devices < (int)sizeof(s_st.i2c_addr)) {
                s_st.i2c_addr[s_st.i2c_devices] = a;
            }
            s_st.i2c_devices++;
            ESP_LOGI(TAG, "I2C 器件应答: 0x%02X", a);
        }
    }
    s_st.codec_found = (i2c_master_probe(s_bus, ES8311_CODEC_DEFAULT_ADDR >> 1, 50) == ESP_OK);
    if (!s_st.codec_found) {
        ESP_LOGE(TAG, "没找到 ES8311，I2C 上只有 %d 个器件", s_st.i2c_devices);
        return ESP_ERR_NOT_FOUND;
    }

    /* ---------- 2. I2S 全双工（ESP 主，codec 从，MCLK=256*fs）---------- */
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = false;  /* 不让驱动自己补零：它会占掉约 2/3 的 DMA 输出，
                                 2.17 秒的语音被拉长到 6.5 秒。补零交给送静音任务做。 */
    err = i2s_new_channel(&chan_cfg, &s_tx, &s_rx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2S 通道创建失败: %s", esp_err_to_name(err));
        return err;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(BA_SR),
        .slot_cfg = I2S_STD_PHILIP_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = BA_USE_MCLK ? BA_I2S_MCLK : I2S_GPIO_UNUSED,
            .bclk = BA_I2S_BCLK,
            .ws = BA_I2S_WS,
            .dout = BA_I2S_DOUT,
            .din = BA_I2S_DIN,
            .invert_flags = { 0 },
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_tx, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx, &std_cfg));

    /* ---------- 3. codec 控制/数据接口 ---------- */
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = I2C_NUM_0,
        .addr = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = s_bus,
        .clock_speed_hz = 100000,
    };
    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);
    const audio_codec_gpio_if_t *gpio_if = audio_codec_new_gpio();
    if (ctrl_if == NULL || gpio_if == NULL) {
        ESP_LOGE(TAG, "codec 控制接口创建失败");
        return ESP_FAIL;
    }

    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = I2S_NUM_0,
        .rx_handle = s_rx,
        .tx_handle = s_tx,
        .clk_src = I2S_CLK_SRC_DEFAULT,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&i2s_cfg);
    if (data_if == NULL) {
        ESP_LOGE(TAG, "codec 数据接口创建失败");
        return ESP_FAIL;
    }

    es8311_codec_cfg_t es_cfg = { 0 };
    es_cfg.ctrl_if = ctrl_if;
    es_cfg.gpio_if = gpio_if;
    es_cfg.codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH;
    es_cfg.pa_pin = BA_PA_GPIO;
    es_cfg.pa_reverted = false;
    es_cfg.master_mode = false;
    es_cfg.use_mclk = BA_USE_MCLK;
    es_cfg.mclk_div = 256;
    es_cfg.digital_mic = false;
    es_cfg.no_dac_ref = false;  /* 放音要 DAC 正常参考：之前为录音关掉 DAC 参考，导致放音写不进去（codec 写返回 0） */
    es_cfg.hw_gain.pa_voltage = 5.0f;
    es_cfg.hw_gain.codec_dac_voltage = 3.3f;

    const audio_codec_if_t *codec_if = es8311_codec_new(&es_cfg);
    if (codec_if == NULL) {
        ESP_LOGE(TAG, "ES8311 初始化失败（多半是引脚映射不对）");
        return ESP_FAIL;
    }

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if = codec_if,
        .data_if = data_if,
    };
    s_dev = esp_codec_dev_new(&dev_cfg);
    if (s_dev == NULL) {
        ESP_LOGE(TAG, "codec 设备句柄创建失败");
        return ESP_FAIL;
    }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel = BA_CH,
        .channel_mask = 0,
        .sample_rate = BA_SR,
        .mclk_multiple = 256,
    };
    err = esp_codec_dev_open(s_dev, &fs);
    if (err != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "codec 打开失败: %d", err);
        return ESP_FAIL;
    }
    s_st.open_ok = true;
    esp_codec_dev_set_out_vol(s_dev, 70);

    /* 麦克风 PGA：之前完全没设，等于用最小增益，这是录音只有 23 峰值的主因之一 */
    esp_err_t gain_err = esp_codec_dev_set_in_gain(s_dev, BA_MIC_GAIN_DB);
    if (gain_err != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "设置麦克风增益失败: %d（继续，但录音可能很小声）", gain_err);
    } else {
        ESP_LOGI(TAG, "麦克风 PGA 已设为 %.1f dB", BA_MIC_GAIN_DB);
    }

    /* ---------- 4. 显式使能两个通道（上一版漏了，TX/RX 可能根本没跑）---------- */
    err = i2s_channel_enable(s_tx);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "I2S TX 使能失败: %s", esp_err_to_name(err));
        return err;
    }
    err = i2s_channel_enable(s_rx);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "I2S RX 使能失败: %s", esp_err_to_name(err));
        return err;
    }

    s_ready = true;
    ESP_LOGI(TAG, "音频链路初始化完成（I2C %d/%d, I2S %d/%d/%d DIN=%d DOUT=%d, PA %d, MCLK=%s）",
             BA_I2C_SCL, BA_I2C_SDA, BA_I2S_MCLK, BA_I2S_BCLK, BA_I2S_WS,
             BA_I2S_DIN, BA_I2S_DOUT, BA_PA_GPIO, BA_USE_MCLK ? "GPIO52 送" : "不送，BCLK 派生");
    return ESP_OK;
}

const ba_selftest_t *ba_run_selftest(void)
{
    esp_err_t err = ba_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "自检中断：初始化失败 %s", esp_err_to_name(err));
        return &s_st;
    }

    /* ---- 放音 1kHz 1.2s ---- */
    ESP_LOGI(TAG, "自检-放音：1kHz 1.2s（应听到“嘟”一声）");
    TickType_t t0 = xTaskGetTickCount();
    s_st.play_ok = (ba_play_tone(1000, 1200, 9000) == ESP_OK);
    ESP_LOGI(TAG, "自检-放音结束: %s，耗时 %lu ms", s_st.play_ok ? "OK" : "FAIL",
             (unsigned long)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS));

    vTaskDelay(pdMS_TO_TICKS(300));

    /* ---- 录音 2s，每块都汇报，绝不干等 ---- */
    const int chunk = BA_SR / 10; /* 100ms = 1600 帧 */
    int16_t *buf = malloc(chunk * BA_CH * sizeof(int16_t));
    if (buf == NULL) {
        ESP_LOGE(TAG, "内存不足");
        return &s_st;
    }

    ESP_LOGI(TAG, "自检-录音：2s，请对着板载麦说话");
    double acc_l = 0, acc_r = 0;
    long n_l = 0;
    int peak = 0;
    int ok_chunks = 0, to_chunks = 0;

    for (int k = 0; k < 20; k++) {
        memset(buf, 0, chunk * BA_CH * sizeof(int16_t));
        err = ba_record(buf, chunk);
        if (err == ESP_ERR_TIMEOUT) {
            to_chunks++;
            ESP_LOGW(TAG, "录音块 #%d 超时（%d ms 内没有数据）", k + 1, BA_READ_TIMEOUT_MS);
            continue;
        }
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "录音块 #%d 失败: %s", k + 1, esp_err_to_name(err));
            continue;
        }
        ok_chunks++;
        double cl = 0, cr = 0;
        for (int i = 0; i < chunk; i++) {
            int l = buf[i * 2];
            int r = buf[i * 2 + 1];
            cl += (double)l * l;
            cr += (double)r * r;
            acc_l += (double)l * l;
            acc_r += (double)r * r;
            n_l++;
            int a = abs(l) > abs(r) ? abs(l) : abs(r);
            if (a > peak) {
                peak = a;
            }
        }
        ESP_LOGI(TAG, "录音块 #%d  RMS L=%d R=%d", k + 1,
                 (int)sqrt(cl / chunk), (int)sqrt(cr / chunk));
    }
    free(buf);

    s_st.rec_ok = (ok_chunks > 0);
    if (n_l > 0) {
        s_st.rec_rms_l = (int)sqrt(acc_l / n_l);
        s_st.rec_rms_r = (int)sqrt(acc_r / n_l);
    }
    s_st.rec_peak = peak;

    ESP_LOGI(TAG, "=== 音频自检结果 ===");
    ESP_LOGI(TAG, "I2C 总线:%s 器件数:%d", s_st.i2c_bus_ok ? "OK" : "FAIL", s_st.i2c_devices);
    ESP_LOGI(TAG, "ES8311@0x18:%s", s_st.codec_found ? "OK" : "FAIL");
    ESP_LOGI(TAG, "codec 打开:%s", s_st.open_ok ? "OK" : "FAIL");
    ESP_LOGI(TAG, "放音:%s", s_st.play_ok ? "OK" : "FAIL");
    ESP_LOGI(TAG, "录音:成功 %d 块 / 超时 %d 块，RMS L=%d R=%d 峰值=%d",
             ok_chunks, to_chunks, s_st.rec_rms_l, s_st.rec_rms_r, s_st.rec_peak);

    if (to_chunks >= 20) {
        ESP_LOGE(TAG, "录音完全没数据：RX 没跑起来或麦没偏置，下一步查 ES8311 ADC 配置");
    } else if (s_st.rec_peak < 200) {
        ESP_LOGW(TAG, "录音有数据但电平极低（峰值 %d），查麦克风偏置/差分输入", s_st.rec_peak);
    } else {
        ESP_LOGI(TAG, "麦克风有信号（峰值 %d），可以进入唤醒词阶段", s_st.rec_peak);
    }
    return &s_st;
}


