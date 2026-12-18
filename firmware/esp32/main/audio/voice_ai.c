/* ============================================================================
 * voice_ai.c —— 在线语音识别（DeepSeek /v1/tools/asr）
 *
 * 流程：录音 20ms/块 → 能量 VAD → 一句话 → WAV → HTTPS multipart
 *       → 返回 text → 关键词匹配 → cmd_link_send_arg() → 喇叭提示音
 *
 * 内存：录音缓冲放 PSRAM（8 秒 = 256KB），内部 RAM 只占 HTTP/TLS 的几 KB。
 * ========================================================================== */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "nvs.h"

#include "board_audio.h"
#include "voice_ai.h"
#include "voice_prompt.h"
#include "llm_client.h"
#include "ds_tts.h"
#include "../web_monitor.h"
#include "../cmd_link.h"
#include "../link_cmd.h"
#include "../guard.h"

static const char *TAG = "VAI";

/* ---- 音频参数 ---- */
#define VA_SR            16000
#define VA_CHUNK         320                       /* 20ms */
#define VA_MAX_SEC       8
#define VA_MAX_SAMPLES   (VA_SR * VA_MAX_SEC)
#define PRE_CHUNKS       25                        /* 预录 500ms（原来 300ms，避免句首第一个字被切掉） */
#define VA_BOUNDARY      "----MAG160BOUNDARY"

/* ---- VAD 门限（实测安静 RMS 20~50，说话 300~2500） ----
 * 门限调低 + 预录加长：离得远/声音小的时候也能触发，不再漏句。 */
#define VAD_START_RMS    260
#define VAD_END_RMS      120
#define VAD_START_CHUNKS 2                         /* 40ms 才算开口，滤掉咔哒声/电流声 */
#define VAD_END_CHUNKS   10                        /* 200ms 静音算说完 */
#define VAD_MIN_MS       200                       /* 短命令（如「停」）也能过 */

/* ---- 唤醒词 ----
 * 支持多个：原本叫「小热」，用户后来把助手名字改成「老傻子」，两个都认；
 * 再带上 ASR 常见的同音误听写法（老沙子 / 老傻）。 */
static const char *const WAKE_WORDS[] = { "老傻子", "老沙子", "老傻", "小热", NULL };
#define SESSION_IDLE_US  (30LL * 1000 * 1000)      /* 连续对话：每轮交互结束后 30 秒内可直接接着说，静默超时才退出会话 */
#define NVS_NS_LOCAL     "magcfg"
#define KEY_ANNOUNCED    "anncd"

static volatile bool s_ready;
static volatile bool s_playing;                    /* 播报中：暂停采集，防自己的声音触发自己 */
static volatile int64_t s_mute_until;              /* 回声冷却截止时间（us） */
static void voice_mute_after_play(void);
static volatile int  s_say_kind;                   /* 0=无 1=配置完成 2=早上好；由提示音任务消费 */
static volatile bool s_ask_pending;                /* 网页手动发起的一轮 AI 对话在排队 */
static char          s_ask_text[160];
static volatile bool s_speak_pending;              /* 报警/提示文案 TTS 播报在排队 */
static char          s_speak_text[400];
static volatile bool s_await_power;                /* 已播「是否上电」：等用户说「上电」 */
static volatile bool s_asr_test_pending;           /* /api/asrtest 自测请求 */
static volatile int  s_asr_test_rc = -2;           /* 上次自测结果：-2=没跑过 */
static char          s_asr_test_text[160];
static int64_t s_awake_until;                      /* 命令窗口截止时刻，单位 us */
/* 播报统计：给网页 /api/say 回显，用来确认提示音真的放完了 */
static volatile int s_play_done;                   /* 成功完成次数 */
static volatile int s_play_blocks;                 /* 上次播放块数 */
static volatile int s_play_fail;                   /* 上次是否失败 */
static volatile int s_play_ms;                     /* 上次播放耗时（毫秒） */
static int64_t s_play_t0;                          /* 播报开始的时刻，用来做超时保护 */
/* 播放互斥：提示音任务（开机问候/配置完成）和 AI 对话播报可能同时要出声，
 * 两个任务一起写 I2S 会把数据打乱、表现为"播报中途断掉"。用一把锁串行化。 */
static SemaphoreHandle_t s_play_lock;
static char s_last_text[160];

/* ---- 音量（0~100，网页滑块 / 语音指令都能改，存 NVS 重启保持） ---- */
#define KEY_VOLUME "vol"
static int s_vol = 100;

static void volume_load(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(NVS_NS_LOCAL, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, KEY_VOLUME, &v) == ESP_OK && v <= 100) s_vol = v;
        nvs_close(h);
    }
}
int voice_ai_volume_get(void) { return s_vol; }
int voice_ai_volume_set(int vol)
{
    if (vol < 0) vol = 0;
    if (vol > 100) vol = 100;
    s_vol = vol;
    ba_set_volume(s_vol);
    nvs_handle_t h;
    if (nvs_open(NVS_NS_LOCAL, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, KEY_VOLUME, (uint8_t)vol);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "音量设为 %d%%（已存 NVS）", s_vol);
    return s_vol;
}

static uint8_t *s_wav;          /* 44 字节头 + PCM */
static int16_t *s_pcm;          /* = s_wav + 44 */
static int16_t *s_pre;          /* 预录环形（PRE_CHUNKS × VA_CHUNK） */
static int16_t *s_chunk;

static bool buf_alloc(void)
{
    size_t need = 44 + (size_t)VA_MAX_SAMPLES * sizeof(int16_t);
    s_wav = heap_caps_malloc(need, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_wav) {
        ESP_LOGW(TAG, "PSRAM 分配失败，退回内部 RAM");
        s_wav = malloc(need);
    }
    if (!s_wav) return false;
    s_pcm = (int16_t *)(s_wav + 44);

    s_pre = heap_caps_malloc((size_t)PRE_CHUNKS * VA_CHUNK * sizeof(int16_t),
                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_chunk = heap_caps_malloc((size_t)VA_CHUNK * sizeof(int16_t),
                               MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_pre || !s_chunk) {
        ESP_LOGE(TAG, "预录/读块缓冲分配失败");
        return false;
    }
    return true;
}

/* 44 字节标准 WAV 头（16bit / 单声道 / 16000Hz） */
static int wav_header(uint8_t *h, int samples)
{
    uint32_t data = (uint32_t)samples * 2;
    uint32_t rate = VA_SR;

    h[0]='R'; h[1]='I'; h[2]='F'; h[3]='F';
    *(uint32_t *)(h + 4)  = 36 + data;
    h[8]='W'; h[9]='A'; h[10]='V'; h[11]='E';
    h[12]='f'; h[13]='m'; h[14]='t'; h[15]=' ';
    *(uint32_t *)(h + 16) = 16;
    *(uint16_t *)(h + 20) = 1;
    *(uint16_t *)(h + 22) = 1;
    *(uint32_t *)(h + 24) = rate;
    *(uint32_t *)(h + 28) = rate * 2;
    *(uint16_t *)(h + 32) = 2;
    *(uint16_t *)(h + 34) = 16;
    h[36]='d'; h[37]='a'; h[38]='t'; h[39]='a';
    *(uint32_t *)(h + 40) = data;
    return 44;
}

/* 从 JSON 里取 "text" 字段（只处理 \" \\ \n \t，中文 UTF-8 原样） */
static bool json_text(const char *js, char *out, size_t cap)
{
    const char *p = strstr(js, "\"text\"");
    if (!p) return false;
    p = strchr(p, ':');
    if (!p) return false;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    if (*p != '"') return false;
    p++;

    size_t i = 0;
    while (*p && *p != '"' && i + 1 < cap) {
        if (*p == '\\' && p[1]) {
            p++;
            if (*p == 'n') { out[i++] = '\n'; p++; continue; }
            if (*p == 't') { out[i++] = '\t'; p++; continue; }
            if (*p == 'u') { p--; }        /* \uXXXX 保持原样，交给关键词匹配处理 */
        }
        out[i++] = *p++;
    }
    out[i] = 0;
    return true;
}

/* 去掉标点/空格，只留中文与字母数字 */
static void normalize(const char *in, char *out, size_t cap)
{
    size_t j = 0;
    for (size_t i = 0; in[i] && j + 1 < cap; i++) {
        unsigned char c = (unsigned char)in[i];
        if (c >= 0x80) {
            out[j++] = in[i];
        } else if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                   (c >= '0' && c <= '9')) {
            out[j++] = in[i];
        }
    }
    out[j] = 0;
}

typedef struct { const char *name; const char *kw[8]; uint8_t cmd; } rule_t;

static const rule_t RULES[] = {
    { "relay_on",   { "打开继电器","开启继电器","闭合继电器","接通继电器",
                      "开继电器","打开开关", NULL }, CMD_RELAY_ON },
    { "relay_off",  { "关闭继电器","断开继电器","关掉继电器","断开开关",
                      "关继电器","关闭开关", NULL }, CMD_RELAY_OFF },
    { "motor_fwd",  { "前进","向前","往前走","往前开","向前进", NULL }, CMD_MOTOR_FWD },
    { "motor_back", { "后退","向后","往后走","倒车","向后退", NULL }, CMD_MOTOR_BACK },
    { "motor_left", { "左转","向左","往左转","左拐", NULL }, CMD_MOTOR_LEFT },
    { "motor_right",{ "右转","向右","往右转","右拐", NULL }, CMD_MOTOR_RIGHT },
    { "motor_stop", { "停止","停下","停车","停下来","停转", NULL }, CMD_MOTOR_STOP },
    /* 解锁后「是否上电」的人工确认口令：只有听到「上电」才闭合继电器 */
    { "power_on",   { "上电","恢复供电","通电", NULL }, 0xFE },
};

static int match_rule(const char *text)
{
    char norm[200];
    normalize(text, norm, sizeof(norm));
    if (!norm[0]) return -1;
    for (int r = 0; r < (int)(sizeof(RULES) / sizeof(RULES[0])); r++) {
        for (int k = 0; RULES[r].kw[k]; k++) {
            if (strstr(norm, RULES[r].kw[k])) return r;
        }
    }
    return -1;
}

/* ---- 本地音量语音指令（在 ESP32 上直接执行，不经过 STM32） ----
 * 支持：「音量调到 50 / 音量 50 / 音量调到五十」、中文数字（五十、八十、一百、三十五）、
 * 「大声点 / 大点声 / 小点声 / 小声点 / 调大音量 / 调小音量」（每次 ±20）、
 * 「音量最大 / 最大声」（100）、「音量最小」（0）。 */
static int cn_num_val(unsigned cp)
{
    switch (cp) {
    case 0x96F6: return 0;  /* 零 */
    case 0x4E00: return 1;  /* 一 */
    case 0x4E8C: case 0x4E24: return 2;  /* 二 两 */
    case 0x4E09: return 3;  /* 三 */
    case 0x56DB: return 4;  /* 四 */
    case 0x4E94: return 5;  /* 五 */
    case 0x516D: return 6;  /* 六 */
    case 0x4E03: return 7;  /* 七 */
    case 0x516B: return 8;  /* 八 */
    case 0x4E5D: return 9;  /* 九 */
    default: return -1;
    }
}

/* 从去标点文本里找音量数值（阿拉伯数字或中文数字，返回 -1 = 没找到） */
static int find_volume_number(const char *norm)
{
    for (size_t i = 0; norm[i]; ) {
        unsigned char c = (unsigned char)norm[i];
        if (c >= '0' && c <= '9') {
            char *end = NULL;
            long v = strtol(norm + i, &end, 10);
            if (v >= 0 && v <= 100) return (int)v;
            i = (size_t)(end - norm);
            continue;
        }
        if (c >= 0xE0) {
            unsigned cp = 0;
            if (((c & 0xF0) == 0xE0) && norm[i + 1] && norm[i + 2]) {
                cp = ((unsigned)(c & 0x0F) << 12) |
                     (((unsigned char)norm[i + 1] & 0x3F) << 6) |
                     ((unsigned char)norm[i + 2] & 0x3F);
            }
            int d = cn_num_val(cp);
            if (d >= 0 || cp == 0x5341 /* 十 */ || cp == 0x767E /* 百 */) {
                int val = 0, cur = 0;
                while (norm[i]) {
                    unsigned char c2 = (unsigned char)norm[i];
                    if (c2 < 0xE0) break;
                    unsigned cp2 = ((unsigned)(c2 & 0x0F) << 12) |
                                   (((unsigned char)norm[i + 1] & 0x3F) << 6) |
                                   ((unsigned char)norm[i + 2] & 0x3F);
                    int d2 = cn_num_val(cp2);
                    if (d2 >= 0) { cur = d2; i += 3; }
                    else if (cp2 == 0x5341) { if (cur == 0) cur = 1; val += cur * 10; cur = 0; i += 3; }
                    else if (cp2 == 0x767E) { if (cur == 0) cur = 1; val += cur * 100; cur = 0; i += 3; }
                    else break;
                }
                val += cur;
                if (val >= 0 && val <= 100) return val;
            } else {
                i += (norm[i + 1] && norm[i + 2]) ? 3 : 1;
            }
        } else {
            i++;
        }
    }
    return -1;
}

static bool local_volume_cmd(const char *text, char *desc, size_t dcap)
{
    char norm[200];
    normalize(text, norm, sizeof(norm));
    if (!strstr(norm, "音量") && !strstr(norm, "声音") && !strstr(norm, "大声") &&
        !strstr(norm, "小声") && !strstr(norm, "大点声") && !strstr(norm, "小点声")) {
        return false;
    }
    int v = -1;
    if (strstr(norm, "最大")) v = 100;
    else if (strstr(norm, "最小")) v = 0;
    else if (strstr(norm, "大声") || strstr(norm, "大点声") || strstr(norm, "调大") ||
             strstr(norm, "加大") || strstr(norm, "大一点") || strstr(norm, "大点")) v = s_vol + 20;
    else if (strstr(norm, "小声") || strstr(norm, "小点声") || strstr(norm, "调小") ||
             strstr(norm, "减小") || strstr(norm, "小一点") || strstr(norm, "小点")) v = s_vol - 20;
    else v = find_volume_number(norm);
    if (v < 0) return false;
    v = voice_ai_volume_set(v);
    if (desc && dcap) snprintf(desc, dcap, "音量 %d%%", v);
    return true;
}

/* 播一段单声道 PCM（16kHz int16）。
 * 写法：只把双声道数据推给 board_audio 的播报队列，真正写 I2S 由送静音任务顺序完成。
 * 这样彻底避开"两个任务同时写 I2S 导致 i2s_channel_write 永久卡住"的问题。
 * 播放期间置 s_playing，播完丢弃积压，否则喇叭声会被麦克风收回去再触发一轮识别（自激）。 */
static void play_prompt(const int16_t *mono, unsigned n)
{
    enum { BLK = 160 };
    static int16_t junk[VA_CHUNK];

    if (!mono || n == 0 || !ba_ready()) {
        ESP_LOGW(TAG, "播报跳过：mono=%p n=%u ready=%d", (const void *)mono, n, (int)ba_ready());
        return;
    }

    ESP_LOGI(TAG, "播报开始：%u 样本，约 %.2f 秒", n, (float)n / VA_SR);
    int64_t t0 = esp_timer_get_time();

    /* 同一时刻只允许一个播报者在写 I2S */
    if (s_play_lock) {
        xSemaphoreTake(s_play_lock, portMAX_DELAY);
    }
    int blocks = 0, fail = 0;

    s_playing = true;
    s_play_t0 = esp_timer_get_time();

    /* 整段先交给 codec 设备路径（esp_codec_dev_write：自动 enable / 解静音 / 拉功放脚），
     * 这条是 ES8311 的标准用法；失败再退回「送静音任务顺序喂」的直写路径。 */
    int16_t *st = (int16_t *)heap_caps_malloc((size_t)n * 2 * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (st == NULL) {
        st = (int16_t *)heap_caps_malloc((size_t)n * 2 * sizeof(int16_t), MALLOC_CAP_8BIT);
    }
    if (st == NULL) {
        ESP_LOGW(TAG, "播报缓冲分配失败：需 %u 字节", (unsigned)(n * 4u));
        fail = 1;
    } else {
        for (unsigned k = 0; k < n; k++) {
            st[k * 2]     = mono[k];
            st[k * 2 + 1] = mono[k];
        }
        if (ba_play_codec(st, (int)n) == ESP_OK) {
            blocks = (int)((n + BLK - 1) / BLK);
        } else if (ba_play_start(st, (int)n) == ESP_OK) {
            int w = 0;
            while (ba_play_busy() && w++ < 500) {   /* 上限 10 秒兜底 */
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            if (ba_play_busy()) {
                ESP_LOGW(TAG, "播报超时：任务未在 10 秒内放完");
                fail = 1;
            } else {
                blocks = (int)((n + BLK - 1) / BLK);
            }
        } else {
            ESP_LOGW(TAG, "播报启动失败：两条放音路径都不可用");
            fail = 1;
        }
        heap_caps_free(st);
    }
    ESP_LOGI(TAG, "播报结束：%d 块，失败=%d，总耗时 %.2f 秒",
             blocks, fail, (double)(esp_timer_get_time() - t0) / 1e6);

    /* 丢掉播报期间积下来的麦克风数据；读不到就停，不要空等 */
    int guard = 0;
    int dropped = 0;
    while (ba_rx_backlog() > VA_CHUNK * 3 && guard++ < 200) {
        if (ba_record_mono(junk, VA_CHUNK) != ESP_OK) break;
        dropped++;
    }
    ESP_LOGI(TAG, "播报后清积压：丢弃 %d 块，剩余 %d 帧", dropped, (int)ba_rx_backlog());
    voice_mute_after_play();
    s_playing = false;
    if (s_play_lock) {
        xSemaphoreGive(s_play_lock);
    }

    s_play_blocks = blocks;
    s_play_fail   = fail;
    s_play_ms     = (int)((esp_timer_get_time() - t0) / 1000);
    if (!fail) s_play_done++;
}

static bool play_prompt_file(const char *path);

/* 播放结束后的「回声冷却」：喇叭声会绕回麦克风，且 I2S RX 队列里还压着几十毫秒的数据。
 * 这里不做识别，直接把这批数据读掉扔掉，等冷却时间过去再恢复 VAD，
 * 否则每次播完都会立刻「检测到说话」→ 上送一段自己的回声 → 白占 20 多秒把链路堵死。 */
#define VA_ECHO_MUTE_MS 500

static void voice_mute_after_play(void)
{
    static int16_t junk[VA_CHUNK];
    int guard = 0;
    while (ba_rx_backlog() > VA_CHUNK * 2 && guard++ < 300) {
        if (ba_record_mono(junk, VA_CHUNK) != ESP_OK) {
            break;
        }
    }
    s_mute_until = esp_timer_get_time() + (int64_t)VA_ECHO_MUTE_MS * 1000;
}

void voice_ai_play_stat(voice_play_stat_t *st)
{
    if (!st) return;
    st->done   = s_play_done;
    st->blocks = s_play_blocks;
    st->fail   = s_play_fail;
    st->ms     = s_play_ms;
    st->busy   = s_playing ? 1 : 0;
}

/* 配置完整播报：只在第一次「已联网 + 已配 Key」时播一遍「配置完成咯」。
 * 标记先写再播——万一播报出问题，也不会每次开机都重播。 */
static void announce_once(void)
{
    nvs_handle_t h;
    uint8_t done = 0;

    if (nvs_open(NVS_NS_LOCAL, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, KEY_ANNOUNCED, &done);
        nvs_close(h);
    }
    if (done) return;

    if (nvs_open(NVS_NS_LOCAL, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, KEY_ANNOUNCED, 1);
        nvs_commit(h);
        nvs_close(h);
    }

    ESP_LOGI(TAG, "配置完整，准备播放「配置完成咯」（%.2f 秒）",
             (float)VOICE_CFG_DONE_SAMPLES / VA_SR);
    s_say_kind = 1;
}

/* 提示音任务：只负责放音，和识别任务完全隔离，避免放音把识别卡住。
 * 开机先延迟 1.5s 等 codec/功放稳定，自动播一遍「早上好」；之后按 kind 播报。 */
static void prompt_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    ba_set_volume(s_vol);
    if (s_say_kind == 0) {
        ESP_LOGI(TAG, "开机问候：准备播放「早上好」（%.2f 秒）",
                 (float)VOICE_GOOD_MORNING_SAMPLES / VA_SR);
        s_say_kind = 2;
    }

    for (;;) {
        int kind = s_say_kind;
        if (kind == 0) {
            vTaskDelay(pdMS_TO_TICKS(80));
            continue;
        }
        s_say_kind = 0;
        if (kind == 1) {
            ESP_LOGI(TAG, "播放提示音「配置完成咯」");
            play_prompt(VOICE_CFG_DONE, VOICE_CFG_DONE_SAMPLES);
        } else if (kind == 3) {
            ESP_LOGI(TAG, "播放本地兜底报警语音「温度异常，已断电」");
            ba_set_volume(s_vol);
            play_prompt(VOICE_OVERHEAT_CUT, VOICE_OVERHEAT_CUT_SAMPLES);
        } else if (kind == 4) {
            ESP_LOGI(TAG, "播放本地提示音「已解除锁定，是否上电？请说上电」");
            ba_set_volume(s_vol);
            play_prompt(VOICE_ASK_POWER, VOICE_ASK_POWER_SAMPLES);
        } else if (play_prompt_file("/spiffs/boot.wav")) {
            ESP_LOGI(TAG, "播放开机提示音（自定义录音 /spiffs/boot.wav）");
        } else {
            ESP_LOGW(TAG, "自定义开机提示音不可用，回退内置「早上好」");
            play_prompt(VOICE_GOOD_MORNING, VOICE_GOOD_MORNING_SAMPLES);
        }
        ESP_LOGI(TAG, "提示音播放结束");
    }
}

/* 发一次识别请求；返回 0 成功 */
static int cloud_asr(const uint8_t *wav, int bytes, const char *key, const char *host,
                     char *text, size_t tcap)
{
    char url[160];
    snprintf(url, sizeof(url), "https://%s/v1/tools/asr",
             (host && host[0]) ? host : "api.deepseek.com");

    char head[240], tail[80];
    snprintf(head, sizeof(head),
             "--" VA_BOUNDARY "\r\n"
             "Content-Disposition: form-data; name=\"file\"; filename=\"mag.wav\"\r\n"
             "Content-Type: audio/wav\r\n\r\n");
    snprintf(tail, sizeof(tail), "\r\n--" VA_BOUNDARY "--\r\n");

    int content_len = (int)strlen(head) + bytes + (int)strlen(tail);

    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 30000,     /* 参考工程 asr_client.c 用 40000：上传卡住时手别太快放弃 */
        .buffer_size = 4096,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .keep_alive_enable = false,
    };
    esp_http_client_handle_t cli = esp_http_client_init(&cfg);
    if (!cli) { ESP_LOGE(TAG, "http client 创建失败"); return -1; }

    char auth[180];
    snprintf(auth, sizeof(auth), "Bearer %s", key);
    esp_http_client_set_header(cli, "Authorization", auth);
    esp_http_client_set_header(cli, "Content-Type",
                               "multipart/form-data; boundary=" VA_BOUNDARY);

    int rc = -1;
    char *resp = NULL;
    do {
        esp_err_t oe = esp_http_client_open(cli, content_len);
        if (oe != ESP_OK) {
            ESP_LOGE(TAG, "TLS/连接建立失败: %s（url=%s 内存=%u PSRAM=%u）",
                     esp_err_to_name(oe), url,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            break;
        }
        if (esp_http_client_write(cli, head, strlen(head)) <= 0) break;
        /* 分块送音频：4KB 一块，不再限速。
         * 之前 WiFi TX 被网页热像帧（~250KB/s）占满，连发几 KB 就卡死，只能按
         * 1KB/100ms 磨；去掉网页热像传输后实测裸 TCP 58KB 不限速也能稳定发完，
         * 这里恢复 4KB 分块直发（一次全塞会被 TLS 层判错 -132，必须分块）。 */
        {
            int sent = 0;
            while (sent < bytes) {
                int step = (bytes - sent > 4096) ? 4096 : (bytes - sent);
                int w = esp_http_client_write(cli, (const char *)wav + sent, step);
                if (w <= 0) {
                    ESP_LOGW(TAG, "音频写失败：已送 %d/%d 字节（ret=%d）", sent, bytes, w);
                    break;
                }
                sent += w;
            }
            if (sent != bytes) { break; }
            ESP_LOGI(TAG, "音频已送完 %d 字节", sent);
        }
        if (esp_http_client_write(cli, tail, strlen(tail)) <= 0) break;

        if (esp_http_client_fetch_headers(cli) < 0) {
            ESP_LOGE(TAG, "读响应头失败");
            break;
        }
        int status = esp_http_client_get_status_code(cli);

        resp = malloc(2048);
        if (!resp) break;
        int n = 0;
        while (n < 2040) {
            int r = esp_http_client_read(cli, resp + n, 2040 - n);
            if (r <= 0) break;
            n += r;
        }
        resp[n] = 0;
        esp_http_client_close(cli);

        ESP_LOGI(TAG, "HTTP %d，响应 %d 字节", status, n);
        if (status != 200) {
            ESP_LOGE(TAG, "识别失败，服务端返回：%.*s", n > 300 ? 300 : n, resp);
            break;
        }
        if (!json_text(resp, text, tcap)) {
            ESP_LOGE(TAG, "响应里没有 text 字段：%.*s", n > 200 ? 200 : n, resp);
            break;
        }
        rc = 0;
    } while (0);

    if (resp) free(resp);
    esp_http_client_cleanup(cli);
    return rc;
}

static int rms_of(const int16_t *p, int n);

/* 内存打点：定位「每请求一次就少十几 KB」的泄漏点 */
static void heap_dbg(const char *where)
{
    ESP_LOGI(TAG, "[heap] %s = %u（PSRAM %u）", where,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

/* AI 对话（定义在 handle_utterance 之后，这里先声明） */
static void ai_talk(const char *key, const char *host, const char *text);
static void wake_reply_tts(const char *key, const char *host);

/* 上传前把音量偏小的录音拉大（数字增益 1~4 倍，防削顶）：
 * 离麦远 / 说话轻时原始 RMS 只有 300~800，云端 ASR 容易听错或听漏，
 * 拉到 RMS 约 2200 再送，识别率明显更稳。 */
static float boost_pcm(int16_t *p, int n)
{
    if (n <= 0) return 1.0f;
    int64_t acc = 0;
    int peak = 0;
    for (int i = 0; i < n; i++) {
        int v = p[i];
        acc += (int64_t)v * v;
        int a = v < 0 ? -v : v;
        if (a > peak) peak = a;
    }
    if (peak == 0) return 1.0f;
    float rms = (float)sqrt((double)(acc / n));
    float gain = 2200.0f / (rms > 1.0f ? rms : 1.0f);
    if (gain > 4.0f) gain = 4.0f;
    float maxg = 30000.0f / (float)peak;
    if (gain > maxg) gain = maxg;
    if (gain < 1.15f) return 1.0f;      /* 本来够响就不动 */
    for (int i = 0; i < n; i++) {
        int v = (int)(p[i] * gain);
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        p[i] = (int16_t)v;
    }
    return gain;
}

static void handle_utterance(int samples, int64_t t_end)
{
    const char *key  = web_monitor_api_key();
    const char *host = web_monitor_ai_host();
    if (!key || !key[0]) return;

    float g = boost_pcm(s_pcm, samples);
    if (g > 1.0f) ESP_LOGI(TAG, "录音增益 x%.2f 后上送", g);

    int hdr = wav_header(s_wav, samples);
    int bytes = hdr + samples * 2;

    ESP_LOGI(TAG, "上送 %.1f 秒音频（%d 字节）→ %s",
             (float)samples / VA_SR, bytes, host);

    char text[160] = {0};
    heap_dbg("ASR 前");
    if (cloud_asr(s_wav, bytes, key, host, text, sizeof(text)) != 0 || text[0] == '\0') {
        /* 偶发的网络抖动 / 空结果：重试一次再判失败 */
        ESP_LOGW(TAG, "ASR 第一次没成功（或结果为空），重试一次");
        heap_dbg("ASR 第一次失败后");
        text[0] = '\0';
        if (cloud_asr(s_wav, bytes, key, host, text, sizeof(text)) != 0 || text[0] == '\0') {
            heap_dbg("ASR 失败后");
            ba_play_tone(400, 160, 6000);
            voice_mute_after_play();
            return;
        }
    }

    strncpy(s_last_text, text, sizeof(s_last_text) - 1);
    heap_dbg("ASR 成功后");
    ESP_LOGI(TAG, "识别结果：「%s」", text);

    /* ---- 唤醒词门控：命中才打开 12 秒命令窗口，窗口外一律不执行 ---- */
    char norm[200];
    normalize(text, norm, sizeof(norm));
    const char *wk = NULL;
    if (norm[0] != 0) {
        /* 网页里设定的称呼也算唤醒词（默认「老傻子」，跟内置别名一起认） */
        const char *aname = web_monitor_assistant_name();
        if (aname && aname[0]) {
            char an[64];
            normalize(aname, an, sizeof(an));
            if (an[0] && strstr(norm, an) != NULL) wk = aname;
        }
        for (int i = 0; !wk && WAKE_WORDS[i]; i++) {
            if (strstr(norm, WAKE_WORDS[i]) != NULL) { wk = WAKE_WORDS[i]; break; }
        }
    }
    bool woke = (wk != NULL);
    if (woke) {
        /* 窗口从「ASR 回来、提示音响起」这一刻开始算 15 秒：
         * 上传加了限速后一次 ASR 往返要 6~8 秒，以前按「说完的时刻 + 12 秒」算，
         * 用户听到提示音时窗口只剩 4 秒左右，第二句还没说完就过期了。 */
        s_awake_until = esp_timer_get_time() + SESSION_IDLE_US;
        ESP_LOGI(TAG, "唤醒词「%s」命中，开启连续对话会话", wk);
    }
    /* 用「说完那句话的时刻」和窗口比，而不是 ASR 返回后的现在：
     * ASR 一次往返要 1~4 秒，按现在算，用户刚说完问题窗口就可能已经过期。 */
    bool awake = (t_end < s_awake_until);

    int r = match_rule(text);
    bool is_power_cmd = (r >= 0 && RULES[r].cmd == 0xFE);
    if (!awake && is_power_cmd && s_await_power) {
        /* 解锁后喇叭问「是否上电」，此时用户直接说「上电」即可，不用先叫唤醒词 */
        awake = true;
        ESP_LOGI(TAG, "等待上电确认中：直接接受「%s」", text);
    }

    if (r < 0) {
        /* 只说了唤醒词（"小热"/"老傻子"）：开门，不浪费一次对话 */
        bool pure_wake = woke && strlen(norm) <= strlen(wk) + 3;
        if (pure_wake) {
            ESP_LOGI(TAG, "已唤醒，语音回应「报告老大，要做什么」并等命令");
            web_monitor_push_voice(text, "wake", 1);
            /* 用 TTS 念一句回应（播完内部已做 500ms 静默 + 丢回声） */
            wake_reply_tts(key, host);
            /* 会话从回应播完这一刻开始计时，连续对话期间每轮交互后都会续期 */
            s_awake_until = esp_timer_get_time() + SESSION_IDLE_US;
            ESP_LOGI(TAG, "开始连续对话会话（静默 %d 秒后退出）", (int)(SESSION_IDLE_US / 1000000));
        } else if (awake) {
            /* 本地音量指令（不联网、不动 STM32），优先于 AI 对话 */
            char vdesc[24] = {0};
            if (local_volume_cmd(text, vdesc, sizeof(vdesc))) {
                ESP_LOGI(TAG, "语音调音量「%s」→ %s", text, vdesc);
                ba_play_tone(1500, 90, 6000);
                voice_mute_after_play();
                web_monitor_push_voice(text, vdesc, 1);
                s_awake_until = esp_timer_get_time() + SESSION_IDLE_US;
                return;
            }
            /* 会话内、又不是固定命令 → 交给大模型自由对话 + 动作规划；
             * 回答播完后会话继续有效（续期），下一句不用再叫唤醒词 */
            ESP_LOGI(TAG, "交给 AI：「%s」", text);
            ai_talk(key, host, text);
            s_awake_until = esp_timer_get_time() + SESSION_IDLE_US;
            ESP_LOGI(TAG, "本轮结束，继续聆听（%d 秒内可直接说话）", (int)(SESSION_IDLE_US / 1000000));
        } else {
            ESP_LOGW(TAG, "没匹配到命令，且未唤醒 → 忽略（先说「小热」或「老傻子」）");
            web_monitor_push_voice(text, "未唤醒", 0);
        }
        return;
    }

    if (!awake) {
        ESP_LOGW(TAG, "未唤醒，忽略命令「%s」（先说「小热」或「老傻子」）", text);
        web_monitor_push_voice(text, "未唤醒", 0);
        ba_play_tone(500, 120, 5000);
        voice_mute_after_play();
        return;
    }
    if (is_power_cmd) {
        int pr = guard_power_on();
        if (pr == 0) {
            s_await_power = false;
            ESP_LOGI(TAG, "语音「%s」→ 人工确认上电，继电器已闭合", text);
            ba_play_tone(1500, 90, 7000);
            web_monitor_push_voice(text, "power_on", 1);
        } else if (pr == 1) {
            s_await_power = false;
            ESP_LOGW(TAG, "语音「%s」→ 拒绝：处于过热锁定状态，请先解除锁定", text);
            ba_play_tone(400, 180, 6000);
            web_monitor_push_voice(text, "已锁定，请先解除锁定", 0);
        } else {
            ESP_LOGE(TAG, "语音「%s」→ 上电失败（继电器链路异常）", text);
            ba_play_tone(400, 180, 6000);
            web_monitor_push_voice(text, "上电失败", 0);
            s_await_power = true;       /* 留在等待确认状态，可再说一次「上电」 */
        }
        voice_mute_after_play();
        s_awake_until = esp_timer_get_time() + SESSION_IDLE_US;
        return;
    }

    if (RULES[r].cmd == CMD_RELAY_ON && guard_locked()) {
        ESP_LOGW(TAG, "语音「%s」→ 拒绝：过热保护已锁定，请先解除锁定", text);
        ba_play_tone(400, 180, 6000);
        voice_mute_after_play();
        web_monitor_push_voice(text, "已锁定，请先解除锁定", 0);
        s_awake_until = esp_timer_get_time() + SESSION_IDLE_US;
        return;
    }

    bool ok = false;
    if (RULES[r].cmd == CMD_RELAY_ON || RULES[r].cmd == CMD_RELAY_OFF) {
        /* 继电器统一走 guard：上电瞬间抓基准图 + 开启阈值监测，断电时停止监测 */
        ok = guard_set_relay(RULES[r].cmd == CMD_RELAY_ON);
        if (ok) {
            ESP_LOGI(TAG, "语音「%s」→ 已下发 %s（经 guard 执行成功）", text, RULES[r].name);
        } else {
            ESP_LOGE(TAG, "语音「%s」→ %s 执行失败（guard/STM32 链路）", text, RULES[r].name);
        }
    } else {
        uint8_t res = 0xff;
        esp_err_t e = cmd_link_send_arg(RULES[r].cmd, 0, &res);
        ok = (e == ESP_OK && res == CMD_RESULT_OK);
        if (ok) {
            ESP_LOGI(TAG, "语音「%s」→ 已下发 %s（STM32 执行成功）", text, RULES[r].name);
        } else {
            ESP_LOGE(TAG, "语音「%s」→ 命令链路失败：%s（STM32 回 0x%02X）",
                     text, esp_err_to_name(e), res);
        }
    }
    if (ok) {
        ba_play_tone(1500, 90, 7000);
    } else {
        ba_play_tone(400, 180, 6000);
    }
    voice_mute_after_play();
    web_monitor_push_voice(text, RULES[r].name, ok ? 1 : 0);
    /* 连续对话：执行完这条命令后会话续期，下一句可直接说 */
    s_awake_until = esp_timer_get_time() + SESSION_IDLE_US;
    ESP_LOGI(TAG, "命令完成，继续聆听（%d 秒内可直接说话）", (int)(SESSION_IDLE_US / 1000000));
}

/* ============================================================================
 * AI 对话：识别文本 → DeepSeek 对话 → 解析动作标记 → 执行 → TTS 播报
 *
 * 「规划」是这样落地的：系统提示词里把可执行动作（继电器/电机）列清楚，
 * 模型想动硬件就在回答末尾追加 <cmd>relay_on</cmd> 这类标记。
 * 固件先摘标记、逐个下发命令，再把去掉标记的干净正文送去 TTS 念出来，
 * 这样喇叭里不会念出「尖括号 cmd」这种噪音。
 * ========================================================================== */
#define CMD_TAG_OPEN   "<cmd>"
#define CMD_TAG_CLOSE  "</cmd>"
#define CMD_TAG_OPEN_L 5
#define CMD_TAG_CLOSE_L 6

static int cmd_by_name(const char *name, int len)
{
    for (int r = 0; r < (int)(sizeof(RULES) / sizeof(RULES[0])); r++) {
        int n = (int)strlen(RULES[r].name);
        if (n == len && strncmp(RULES[r].name, name, (size_t)len) == 0) {
            return r;
        }
    }
    return -1;
}

/* 摘掉回答里的 <cmd>动作</cmd>：正文写进 out，单个动作立即下发。
 * ok_cnt / fail_cnt 回来告诉调用方动作执行成败。返回识别到的动作个数。 */
static int strip_cmds(const char *reply, char *out, size_t cap,
                      char *cmds, size_t cmds_cap, int *ok_cnt, int *fail_cnt)
{
    size_t o = 0;
    size_t cn = 0;
    int found = 0;

    *ok_cnt = 0;
    *fail_cnt = 0;
    cmds[0] = 0;

    const char *p = reply;
    while (*p != '\0' && o + 1 < cap) {
        const char *s = strstr(p, CMD_TAG_OPEN);
        if (s == NULL) {
            while (*p != '\0' && o + 1 < cap) {
                out[o++] = *p++;
            }
            break;
        }
        while (p < s && o + 1 < cap) {
            out[o++] = *p++;
        }

        const char *nm = s + CMD_TAG_OPEN_L;
        const char *e = strstr(nm, CMD_TAG_CLOSE);
        if (e == NULL) {                    /* 标记没闭合：当普通文字跳过 */
            p = nm;
            continue;
        }
        int nlen = (int)(e - nm);
        while (nlen > 0 && (*nm == ' ' || *nm == '\t' || *nm == '\r' || *nm == '\n')) {
            nm++;
            nlen--;
        }
        while (nlen > 0 && (nm[nlen - 1] == ' ' || nm[nlen - 1] == '\t' ||
                            nm[nlen - 1] == '\r' || nm[nlen - 1] == '\n')) {
            nlen--;
        }

        found++;
        int r = cmd_by_name(nm, nlen);
        if (r < 0) {
            ESP_LOGW(TAG, "AI 给了不认识的命令：%.*s", nlen, nm);
            (*fail_cnt)++;
        } else if (RULES[r].cmd == 0xFE) {
            /* 「上电」只允许由用户语音/网页触发，不允许 AI 自行决定上电 */
            ESP_LOGW(TAG, "AI 试图执行「%s」→ 拒绝（需人工确认）", RULES[r].name);
            (*fail_cnt)++;
        } else if (RULES[r].cmd == CMD_RELAY_ON || RULES[r].cmd == CMD_RELAY_OFF) {
            if (guard_set_relay(RULES[r].cmd == CMD_RELAY_ON)) {
                ESP_LOGI(TAG, "AI 规划动作「%s」→ 成功（经 guard）", RULES[r].name);
                (*ok_cnt)++;
            } else {
                ESP_LOGE(TAG, "AI 规划动作「%s」→ 失败/被锁定拒绝", RULES[r].name);
                (*fail_cnt)++;
            }
            size_t nl = strlen(RULES[r].name);
            if (cn + nl + 2 < cmds_cap) {
                if (cn > 0) cmds[cn++] = ',';
                memcpy(cmds + cn, RULES[r].name, nl);
                cn += nl;
                cmds[cn] = 0;
            }
        } else {
            uint8_t res = 0xff;
            esp_err_t e2 = cmd_link_send_arg(RULES[r].cmd, 0, &res);
            if (e2 == ESP_OK && res == CMD_RESULT_OK) {
                ESP_LOGI(TAG, "AI 规划动作「%s」→ 下发成功", RULES[r].name);
                (*ok_cnt)++;
            } else {
                ESP_LOGE(TAG, "AI 规划动作「%s」→ 下发失败：%s（STM32 回 0x%02X）",
                         RULES[r].name, esp_err_to_name(e2), res);
                (*fail_cnt)++;
            }
            size_t nl = strlen(RULES[r].name);
            if (cn + nl + 2 < cmds_cap) {
                if (cn > 0) {
                    cmds[cn++] = ',';
                }
                memcpy(cmds + cn, RULES[r].name, nl);
                cn += nl;
                cmds[cn] = 0;
            }
        }
        p = e + CMD_TAG_CLOSE_L;
    }
    out[o] = 0;

    /* 去掉首尾空白（模型常带换行） */
    int b = 0;
    while (out[b] == ' ' || out[b] == '\t' || out[b] == '\r' || out[b] == '\n') {
        b++;
    }
    if (b > 0) {
        memmove(out, out + b, strlen(out + b) + 1);
    }
    size_t l = strlen(out);
    while (l > 0 && (out[l - 1] == ' ' || out[l - 1] == '\t' ||
                     out[l - 1] == '\r' || out[l - 1] == '\n')) {
        out[--l] = 0;
    }
    return found;
}

/* TTS 边收边播的回调：把一块 16k 单声道转成立体声，直接写 I2S。
 * 播报期间送静音任务必须暂停（单写者），否则两个任务抢同一路 I2S 会卡死。 */
static int16_t s_tts_st[1600 * 2];      /* 6.4KB 内部 RAM，只放一块 */

static esp_err_t tts_play_cb(const int16_t *pcm, int samples)
{
    if (samples <= 0 || samples > 1600) {
        return ESP_ERR_INVALID_ARG;
    }
    for (int i = 0; i < samples; i++) {
        s_tts_st[i * 2]     = pcm[i];
        s_tts_st[i * 2 + 1] = pcm[i];
    }
    esp_err_t err = ba_play_push(s_tts_st, samples);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "写 I2S 失败: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

/* 从 SPIFFS 流式播一段 WAV（16kHz 单声道 16bit PCM）作为开机提示音：
 * 文件里可以放任意长度的自定义录音（不必再转成 C 数组塞进固件）。

 * 返回 true=确实播放过；false=文件缺失/格式不对（调用方回退内置提示音）。 */
static bool play_prompt_file(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        ESP_LOGW(TAG, "打开 %s 失败", path);
        return false;
    }

    /* 解析 RIFF 头，定位 data 块 */
    uint8_t hdr[12];
    if (fread(hdr, 1, 12, f) != 12 || memcmp(hdr, "RIFF", 4) != 0 ||
        memcmp(hdr + 8, "WAVE", 4) != 0 || fseek(f, 12, SEEK_SET) != 0) {
        ESP_LOGW(TAG, "%s 不是合法 WAV", path);
        fclose(f);
        return false;
    }
    bool got_data = false;
    for (int g = 0; g < 8; g++) {
        uint8_t ch[8];
        if (fread(ch, 1, 8, f) != 8) break;
        uint32_t sz = (uint32_t)ch[4] | ((uint32_t)ch[5] << 8) |
                      ((uint32_t)ch[6] << 16) | ((uint32_t)ch[7] << 24);
        if (memcmp(ch, "data", 4) == 0) { got_data = true; break; }
        if (fseek(f, (long)sz + (long)(sz & 1), SEEK_CUR) != 0) break;
    }
    if (!got_data) {
        ESP_LOGW(TAG, "%s 找不到 data 块", path);
        fclose(f);
        return false;
    }

    static int16_t s_fp_mono[1600];
    ESP_LOGI(TAG, "播报开始（自定义录音）：%s", path);
    int64_t t0 = esp_timer_get_time();

    if (s_play_lock) {
        xSemaphoreTake(s_play_lock, portMAX_DELAY);
    }
    s_playing = true;
    s_play_t0 = esp_timer_get_time();
    ba_set_volume(s_vol);
    ba_keepalive_pause(true);

    int total = 0, fail = 0;
    for (;;) {
        size_t got = fread(s_fp_mono, 1, sizeof(s_fp_mono), f) / sizeof(int16_t);
        if (got == 0) break;
        for (size_t i = 0; i < got; i++) {
            s_tts_st[i * 2]     = s_fp_mono[i];
            s_tts_st[i * 2 + 1] = s_fp_mono[i];
        }
        if (ba_play_push(s_tts_st, (int)got) != ESP_OK) {
            ESP_LOGW(TAG, "自定义提示音写 I2S 失败，已播 %d 样本", total);
            fail = 1;
            break;
        }
        total += (int)got;
    }
    fclose(f);

    vTaskDelay(pdMS_TO_TICKS(120));
    ba_keepalive_pause(false);
    voice_mute_after_play();
    s_playing = false;
    if (s_play_lock) {
        xSemaphoreGive(s_play_lock);
    }

    s_play_blocks = total / 1600 + 1;
    s_play_ms = (int)((esp_timer_get_time() - t0) / 1000);
    s_play_fail = fail;
    if (!fail) s_play_done++;
    ESP_LOGI(TAG, "自定义提示音播完：%d 样本 / %.2f 秒，耗时 %.2f 秒",
             total, (float)total / VA_SR, (double)(esp_timer_get_time() - t0) / 1e6);
    return true;
}

/* 唤醒后的语音回应：不走大模型，直接用 TTS 念一句固定话术 */
static void wake_reply_tts(const char *key, const char *host)
{
    tts_stat_t ts;
    memset(&ts, 0, sizeof(ts));

    s_playing = true;
    s_play_t0 = esp_timer_get_time();
    ba_set_volume(s_vol);
    if (s_play_lock) {
        xSemaphoreTake(s_play_lock, portMAX_DELAY);
    }
    ba_keepalive_pause(true);
    esp_err_t terr = tts_stream(key, host, NULL, "报告老大，要做什么？", tts_play_cb, &ts);
    vTaskDelay(pdMS_TO_TICKS(120));
    ba_keepalive_pause(false);
    voice_mute_after_play();
    s_playing = false;
    if (s_play_lock) {
        xSemaphoreGive(s_play_lock);
    }
    s_play_blocks = ts.samples / 1600 + 1;
    s_play_ms = ts.elapsed_ms;
    s_play_fail = (terr == ESP_OK) ? 0 : 1;
    if (terr == ESP_OK) {
        s_play_done++;
        ESP_LOGI(TAG, "唤醒回应播完：%.2f 秒", (float)ts.samples / 16000.0f);
    } else {
        ESP_LOGW(TAG, "唤醒回应 TTS 失败（HTTP %d），退化为提示音", ts.http);
        ba_play_tone(1200, 70, 6000);
        voice_mute_after_play();
    }
}

static void ai_talk(const char *key, const char *host, const char *text)
{
    static char reply[LLM_REPLY_MAX];
    static char speak[LLM_REPLY_MAX];
    char cmds[96];
    int ok_cnt = 0, fail_cnt = 0;

    reply[0] = '\0';
    heap_dbg("LLM 前");
    if (llm_chat(key, host, text, reply, sizeof(reply)) != ESP_OK) {
        ESP_LOGE(TAG, "AI 对话失败（查 Key 余额/网络），本轮只播提示音");
        web_monitor_push_ai(text, "（AI 无响应）", "", 0);
        ba_play_tone(400, 160, 6000);
        heap_dbg("LLM 失败后");
        return;
    }
    ESP_LOGI(TAG, "【AI】%s", reply);
    heap_dbg("LLM 成功后");

    int ncmd = strip_cmds(reply, speak, sizeof(speak), cmds, sizeof(cmds), &ok_cnt, &fail_cnt);
    ESP_LOGI(TAG, "播报正文：「%s」 动作 %d 个（成功 %d 失败 %d）：%s",
             speak, ncmd, ok_cnt, fail_cnt, cmds);

    if (speak[0] == '\0') {
        /* 只给了命令没说话：给一句固定的确认语，别让喇叭静默 */
        snprintf(speak, sizeof(speak), "好的，已经照做。");
    }

    /* 边合成边播：先暂停送静音任务（保证只有这里在写 I2S），播完再恢复。
     * 网络断流时已经播出的部分保留，不会像"整段攒完再播"那样全丢。 */
    tts_stat_t ts;
    memset(&ts, 0, sizeof(ts));

    s_playing = true;
    s_play_t0 = esp_timer_get_time();
    ba_set_volume(s_vol);               /* 用当前设定音量（NVS 里存的值） */
    if (s_play_lock) {
        xSemaphoreTake(s_play_lock, portMAX_DELAY);
    }
    ba_keepalive_pause(true);
    heap_dbg("TTS 前");

    esp_err_t terr = tts_stream(key, host, NULL, speak, tts_play_cb, &ts);
    heap_dbg("TTS 后");

    /* 播完把 DMA 里的尾巴送出去，再交给送静音任务 */
    vTaskDelay(pdMS_TO_TICKS(120));
    ba_keepalive_pause(false);
    voice_mute_after_play();
    s_playing = false;
    if (s_play_lock) {
        xSemaphoreGive(s_play_lock);
    }

    s_play_blocks = ts.samples / 1600 + 1;
    s_play_ms = ts.elapsed_ms;
    s_play_fail = (terr == ESP_OK) ? 0 : 1;
    if (terr == ESP_OK) {
        s_play_done++;
    } else {
        ESP_LOGW(TAG, "TTS 播放未完成（HTTP %d，已播 %.2f 秒），只播了已收到的部分",
                 ts.http, (float)ts.samples / 16000.0f);
        ba_play_tone(900, 100, 5000);
    }

    web_monitor_push_ai(text, speak, cmds, (ncmd > 0 && fail_cnt == 0) ? 1 : 0);

    ESP_LOGI(TAG, "本轮对话结束，栈剩余 %u 字节",
             (unsigned)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));
}

/* 在线 TTS 播一段文本（报警 AI 结论 / 解锁提示等）：和 ai_talk 相同的独占 I2S 流程 */
static bool speak_text(const char *key, const char *host, const char *text)
{
    if (!key || !key[0] || !text || !text[0]) return false;

    tts_stat_t ts;
    memset(&ts, 0, sizeof(ts));

    s_playing = true;
    s_play_t0 = esp_timer_get_time();
    ba_set_volume(s_vol);
    if (s_play_lock) {
        xSemaphoreTake(s_play_lock, portMAX_DELAY);
    }
    ba_keepalive_pause(true);
    esp_err_t terr = tts_stream(key, host, NULL, text, tts_play_cb, &ts);
    vTaskDelay(pdMS_TO_TICKS(120));
    ba_keepalive_pause(false);
    voice_mute_after_play();
    s_playing = false;
    if (s_play_lock) {
        xSemaphoreGive(s_play_lock);
    }
    s_play_blocks = ts.samples / 1600 + 1;
    s_play_ms = ts.elapsed_ms;
    s_play_fail = (terr == ESP_OK) ? 0 : 1;
    if (terr == ESP_OK) {
        s_play_done++;
        ESP_LOGI(TAG, "TTS 播报完成：「%s」（%.2f 秒）", text, (float)ts.samples / 16000.0f);
    } else {
        ESP_LOGW(TAG, "TTS 播报失败（HTTP %d）：「%s」→ 回退本地兜底语音", ts.http, text);
        s_say_kind = 3;         /* 播放本地预置「温度异常，已断电」 */
    }
    return terr == ESP_OK;
}

static int rms_of(const int16_t *p, int n)
{
    int64_t acc = 0;
    for (int i = 0; i < n; i++) acc += (int32_t)p[i] * p[i];
    return (int)sqrt((double)(acc / n));
}

static void voice_task(void *arg)
{
    if (!buf_alloc()) {
        ESP_LOGE(TAG, "缓冲分配失败，语音功能不可用");
        vTaskDelete(NULL);
        return;
    }

    int pre_w = 0;          /* 预录环写指针（块号） */
    bool rec = false;
    int n = 0;              /* 已写入正式缓冲的样本数 */
    int silence = 0;        /* 连续静音块数 */
    int speech_ms = 0;
    int loud = 0;
    int64_t last_warn = 0;
    bool s_announced = false;

    ESP_LOGI(TAG, "在线识别任务启动（需联网 + API Key 才工作）");

    for (;;) {
        if (!ba_ready()) { vTaskDelay(pdMS_TO_TICKS(500)); continue; }

        bool net = web_monitor_wifi_connected();
        bool key = web_monitor_ai_configured();
        bool use_ai = web_monitor_use_ai();
        bool ok_now = (net && key && use_ai);
        if (ok_now != s_ready) {
            s_ready = ok_now;
            if (ok_now) ESP_LOGI(TAG, "语音已就绪：可以说「打开继电器」");
            else        ESP_LOGW(TAG, "语音暂停：%s%s%s", net ? "" : "未联网 ",
                                 key ? "" : "未配置 API Key",
                                 use_ai ? "" : "AI 已被网页手动关闭");
        }
        /* 过热报警 / 解锁确认的在线播报请求：即使 AI 对话开关关闭，只要联网+有 Key 也应能播（报警不依赖 AI 开关） */
        if (s_speak_pending) {
            s_speak_pending = false;
            if (net && key) {
                ESP_LOGI(TAG, "播报队列：在线 TTS「%s」", s_speak_text);
                speak_text(web_monitor_api_key(), web_monitor_ai_host(), s_speak_text);
            } else {
                ESP_LOGW(TAG, "播报队列：未联网/无 Key，改用本地兜底语音");
                s_say_kind = 3;
            }
            continue;
        }

        if (!s_ready) {
            if (esp_timer_get_time() - last_warn > 5000000) {
                last_warn = esp_timer_get_time();
                ESP_LOGW(TAG, "语音不可用：%s%s%s", net ? "已联网 " : "未联网 ",
                         key ? "Key 已配" : "未配置 API Key",
                         use_ai ? "" : "，AI 开关已关闭");
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        /* 第一次可用了：播「配置完成咯」（NVS 有标记就跳过） */
        if (!s_announced) {
            s_announced = true;
            announce_once();
        }

        /* 提示音正在播：不采集，免得把喇叭声当成用户说话。
         * 20 秒兜底：自定义开机提示音最长约十几秒，别播到一半被强行切开；
         * 万一播报链路出问题没回来，识别也必须恢复，绝不能跟着一起停摆。 */
        if (s_playing) {
            if (esp_timer_get_time() - s_play_t0 > 20LL * 1000 * 1000) {
                ESP_LOGW(TAG, "播报超时 20 秒，强制恢复识别");
                s_playing = false;
                s_play_fail = 1;
            } else {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
        }

        /* 网页手动发起的一轮 AI 对话：优先处理，不用对着麦克风说话 */
        if (s_ask_pending) {
            s_ask_pending = false;
            ESP_LOGI(TAG, "网页请求 AI：「%s」", s_ask_text);
            ai_talk(web_monitor_api_key(), web_monitor_ai_host(), s_ask_text);
            continue;
        }

        /* /api/asrtest：用内置「早上好」PCM 走一遍真实的 cloud_asr 上传，
         * 不开麦也能反复验证「上传→识别」这段网络通路（在语音任务里跑，
         * 不占 httpd 的小栈）。 */
        if (s_asr_test_pending) {
            s_asr_test_pending = false;
            const char *tkey = web_monitor_api_key();
            const char *thost = web_monitor_ai_host();
            int rc = -1;
            s_asr_test_text[0] = 0;
            if (tkey && tkey[0] && thost && thost[0]) {
                unsigned ns = VOICE_GOOD_MORNING_SAMPLES;
                int bytes = 44 + (int)ns * 2;
                uint8_t *w = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (w) {
                    wav_header(w, (int)ns);
                    memcpy(w + 44, VOICE_GOOD_MORNING, ns * 2);
                    rc = cloud_asr(w, bytes, tkey, thost, s_asr_test_text,
                                   sizeof(s_asr_test_text));
                    free(w);
                } else {
                    ESP_LOGW(TAG, "ASR 自测：分配 %d 字节失败", bytes);
                }
            }
            s_asr_test_rc = rc;
            ESP_LOGW(TAG, "ASR 自测 rc=%d text=「%s」", rc, s_asr_test_text);
            continue;
        }

        if (ba_record_mono(s_chunk, VA_CHUNK) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        int rms = rms_of(s_chunk, VA_CHUNK);

        /* 刚播完的冷却期：读到的都是自己的回声，直接丢 */
        if (esp_timer_get_time() < s_mute_until) {
            rec = false;
            loud = 0;
            silence = 0;
            n = 0;
            speech_ms = 0;
            continue;
        }

        if (!rec) {
            /* 等开口：一直往预录环塞，开口时能补回前 500ms */
            memcpy(s_pre + (size_t)pre_w * VA_CHUNK, s_chunk,
                   VA_CHUNK * sizeof(int16_t));
            pre_w = (pre_w + 1) % PRE_CHUNKS;

            loud = (rms >= VAD_START_RMS) ? loud + 1 : 0;
            if (loud >= VAD_START_CHUNKS) {
                int m = 0;
                for (int k = 0; k < PRE_CHUNKS; k++) {
                    int idx = (pre_w + k) % PRE_CHUNKS;
                    memcpy(s_pcm + m, s_pre + (size_t)idx * VA_CHUNK,
                           VA_CHUNK * sizeof(int16_t));
                    m += VA_CHUNK;
                }
                n = m;
                speech_ms = PRE_CHUNKS * (VA_CHUNK * 1000 / VA_SR);
                silence = 0;
                loud = 0;
                rec = true;
                ESP_LOGI(TAG, "检测到说话，开始录音（电平 %d，预录 %dms）",
                         rms, PRE_CHUNKS * (VA_CHUNK * 1000 / VA_SR));
            }
            continue;
        }

        if (n + VA_CHUNK <= VA_MAX_SAMPLES) {
            memcpy(s_pcm + n, s_chunk, VA_CHUNK * sizeof(int16_t));
            n += VA_CHUNK;
            speech_ms += VA_CHUNK * 1000 / VA_SR;
        }

        silence = (rms < VAD_END_RMS) ? silence + 1 : 0;

        bool done = (silence >= VAD_END_CHUNKS) || (n + VA_CHUNK > VA_MAX_SAMPLES);
        if (!done) continue;

        /* 收尾：掐掉尾部静音 */
        int tail = silence * VA_CHUNK;
        if (tail > 0 && tail < n) n -= tail;

        rec = false;
        silence = 0;
        loud = 0;

        if (speech_ms < VAD_MIN_MS) {
            ESP_LOGW(TAG, "说话太短（%dms），忽略", speech_ms);
            n = 0;
            speech_ms = 0;
            continue;
        }

        ESP_LOGI(TAG, "一句话结束：%.1f 秒", (float)n / VA_SR);
        handle_utterance(n, esp_timer_get_time());

        n = 0;
        speech_ms = 0;

        /* 上传期间接收任务还在攒数据，回来先把积压丢掉，否则下一句开头是上一句的尾巴 */
        int guard = 0;
        while (ba_rx_backlog() > VA_CHUNK * 3 && guard++ < 200) {
            ba_record_mono(s_chunk, VA_CHUNK);
        }
    }
}

esp_err_t voice_ai_start(void)
{
    volume_load();
    if (s_play_lock == NULL) {
        s_play_lock = xSemaphoreCreateMutex();
    }
    /* 栈给到 16KB：这个任务里要跑 TLS 握手（mbedtls 递归较深）+ 网页推送的 JSON 拼装，
 * 10KB 时实测会在 AI 播报结束后偶发栈溢出重启。 */
    BaseType_t a = xTaskCreatePinnedToCore(voice_task, "voice_ai", 16384, NULL, 5, NULL, 1);
    BaseType_t b = xTaskCreatePinnedToCore(prompt_task, "voice_prompt", 4096, NULL, 4, NULL, 0);
    ESP_LOGI(TAG, "语音任务创建: voice_ai=%d voice_prompt=%d（0=失败）", (int)a, (int)b);
    if (a != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool voice_ai_ready(void)
{
    return s_ready;
}

const char *voice_ai_last_text(void)
{
    return s_last_text;
}

void voice_ai_say_cfg_done(void)
{
    s_say_kind = 1;
}

/* 立刻播一遍开机提示音（自定义 /spiffs/boot.wav，没有就播内置「早上好」） */
bool voice_ai_play_boot(void)
{
    s_say_kind = 2;
    return true;
}

bool voice_ai_ask(const char *text)
{
    if (text == NULL || text[0] == '\0') {
        return false;
    }
    if (s_ask_pending) {
        return false;               /* 上一轮还在排队，别叠加 */
    }
    strncpy(s_ask_text, text, sizeof(s_ask_text) - 1);
    s_ask_text[sizeof(s_ask_text) - 1] = '\0';
    s_ask_pending = true;
    return true;
}

bool voice_ai_asr_test_ask(void)
{
    if (s_asr_test_pending) {
        return false;
    }
    s_asr_test_rc = -2;
    s_asr_test_pending = true;
    return true;
}

int voice_ai_asr_test_result(char *out, size_t cap)
{
    if (out && cap) {
        strncpy(out, s_asr_test_text, cap - 1);
        out[cap - 1] = '\0';
    }
    return s_asr_test_rc;
}

/* ---------------- 过热保护相关语音接口 ---------------- */

/* 排队让语音任务用在线 TTS 播一段文本（过热 AI 对比结论）。返回 true=已排队 */
bool voice_ai_speak(const char *text)
{
    if (text == NULL || text[0] == '\0') return false;
    if (!(web_monitor_wifi_connected() && web_monitor_ai_configured())) {
        return false;
    }
    strncpy(s_speak_text, text, sizeof(s_speak_text) - 1);
    s_speak_text[sizeof(s_speak_text) - 1] = '\0';
    s_speak_pending = true;
    return true;
}

/* 本地预置兜底报警播报：「温度异常，已断电」 */
void voice_ai_play_local_alert(void)
{
    s_say_kind = 3;
}

/* 解锁后提示：「已解除锁定，是否上电？请说上电」，并开启“上电”口令监听 */
void voice_ai_ask_power(void)
{
    s_await_power = true;
    s_say_kind = 4;
}

void voice_ai_clear_await_power(void)
{
    s_await_power = false;
}

/* 网页/语音解除锁定接口（网页按钮调用） */
void voice_ai_reset_guard(void)
{
    guard_reset();
}

bool voice_ai_guard_locked(void)
{
    return guard_locked();
}
