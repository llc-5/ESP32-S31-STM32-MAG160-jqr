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

#include "board_audio.h"
#include "voice_ai.h"
#include "../web_monitor.h"
#include "../cmd_link.h"
#include "../link_cmd.h"

static const char *TAG = "VAI";

/* ---- 音频参数 ---- */
#define VA_SR            16000
#define VA_CHUNK         320                       /* 20ms */
#define VA_MAX_SEC       8
#define VA_MAX_SAMPLES   (VA_SR * VA_MAX_SEC)
#define PRE_CHUNKS       15                        /* 预录 300ms */
#define VA_BOUNDARY      "----MAG160BOUNDARY"

/* ---- VAD 门限（实测安静 RMS 20~50，说话 300~2500） ---- */
#define VAD_START_RMS    250
#define VAD_END_RMS      120
#define VAD_START_CHUNKS 2                         /* 40ms 才算开口 */
#define VAD_END_CHUNKS   12                        /* 240ms 静音算说完 */
#define VAD_MIN_MS       400

static volatile bool s_ready;
static char s_last_text[160];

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
        .timeout_ms = 20000,
        .buffer_size = 4096,
        .buffer_size_tx = 4096,
        .crt_bundle_attach = esp_crt_bundle_attach,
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
        if (esp_http_client_open(cli, content_len) != ESP_OK) {
            ESP_LOGE(TAG, "TLS/连接建立失败（查联网、Key、域名）");
            break;
        }
        if (esp_http_client_write(cli, head, strlen(head)) <= 0) break;
        int w = esp_http_client_write(cli, (const char *)wav, bytes);
        if (w != bytes) { ESP_LOGW(TAG, "音频只写了 %d/%d 字节", w, bytes); break; }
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

static void handle_utterance(int samples)
{
    const char *key  = web_monitor_api_key();
    const char *host = web_monitor_ai_host();
    if (!key || !key[0]) return;

    int hdr = wav_header(s_wav, samples);
    int bytes = hdr + samples * 2;

    ESP_LOGI(TAG, "上送 %.1f 秒音频（%d 字节）→ %s",
             (float)samples / VA_SR, bytes, host);

    char text[160] = {0};
    if (cloud_asr(s_wav, bytes, key, host, text, sizeof(text)) != 0) {
        ba_play_tone(400, 160, 6000);
        return;
    }

    strncpy(s_last_text, text, sizeof(s_last_text) - 1);
    ESP_LOGI(TAG, "识别结果：「%s」", text);

    int r = match_rule(text);
    if (r < 0) {
        ESP_LOGW(TAG, "没匹配到命令（语句见上，可在此处扩充关键词）");
        web_monitor_push_voice(text, NULL, 0);
        ba_play_tone(500, 120, 5000);
        return;
    }

    uint8_t res = 0xff;
    esp_err_t e = cmd_link_send_arg(RULES[r].cmd, 0, &res);
    bool ok = (e == ESP_OK && res == CMD_RESULT_OK);

    if (ok) {
        ESP_LOGI(TAG, "语音「%s」→ 已下发 %s（STM32 执行成功）", text, RULES[r].name);
        ba_play_tone(1500, 90, 7000);
    } else {
        ESP_LOGE(TAG, "语音「%s」→ 命令链路失败：%s（STM32 回 0x%02X）",
                 text, esp_err_to_name(e), res);
        ba_play_tone(400, 180, 6000);
    }
    web_monitor_push_voice(text, RULES[r].name, ok ? 1 : 0);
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

    ESP_LOGI(TAG, "在线识别任务启动（需联网 + API Key 才工作）");

    for (;;) {
        if (!ba_ready()) { vTaskDelay(pdMS_TO_TICKS(500)); continue; }

        bool net = web_monitor_wifi_connected();
        bool key = web_monitor_ai_configured();
        bool ok_now = (net && key);
        if (ok_now != s_ready) {
            s_ready = ok_now;
            if (ok_now) ESP_LOGI(TAG, "语音已就绪：可以说「打开继电器」");
            else        ESP_LOGW(TAG, "语音暂停：%s%s", net ? "" : "未联网 ",
                                 key ? "" : "未配置 API Key");
        }
        if (!s_ready) {
            if (esp_timer_get_time() - last_warn > 5000000) {
                last_warn = esp_timer_get_time();
                ESP_LOGW(TAG, "语音不可用：%s%s", net ? "已联网 " : "未联网 ",
                         key ? "Key 已配" : "未配置 API Key");
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (ba_record_mono(s_chunk, VA_CHUNK) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        int rms = rms_of(s_chunk, VA_CHUNK);

        if (!rec) {
            /* 等开口：一直往预录环塞，开口时能补回前 300ms */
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
                ESP_LOGI(TAG, "检测到说话，开始录音（电平 %d，预录 300ms）", rms);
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
        handle_utterance(n);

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
    xTaskCreatePinnedToCore(voice_task, "voice_ai", 12288, NULL, 5, NULL, 0);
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
