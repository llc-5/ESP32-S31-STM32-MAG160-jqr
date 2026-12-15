/* DeepSeek 语音合成客户端（/v1/tools/tts）
 *
 * 协议依据（https://api-docs.deepseek.com/zh-cn/guides/tts/）：
 *   POST https://<host>/v1/tools/tts
 *   {"text":"...","voice_id":"stella|tide","format":"pcm"}
 *   返回 24kHz / 16bit / 单声道 裸 PCM（无 WAV 头），边合成边吐数据
 *
 * 实现要点：
 *   - 读缓冲 1KB，凑够 CHUNK_SAMPLES（约 100ms）就回调一次，延迟低、内存小；
 *   - 24k→16k 的抽取状态（3 样本尾巴）跨块保留，块边界不会出杂音；
 *   - timeout 给到 60 秒：实测服务器合成 1.4 秒音频要吐十几秒，
 *     超时设小了会被当成失败，前面收到的音频全白费。
 */
#include "ds_tts.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "tts";

#define READ_BUF          1024
#define TEXT_MAX          600
#define BODY_BUF          (TEXT_MAX * 2 + 256)
#define DEFAULT_VOICE     "stella"
#define HTTP_TIMEOUT_MS   60000
#define CHUNK_SAMPLES     1600      /* 100ms @16kHz，攒够就播 */

typedef struct {
    int16_t  tail[3];
    int      tail_n;
    int16_t *out;          /* CHUNK_SAMPLES 的暂存 */
    int      out_n;
    int      samples;      /* 累计已输出 */
    int      bytes;        /* 服务端原始字节 */
    tts_pcm_cb_t cb;
    bool     cb_failed;
} rs_t;

static esp_err_t flush_chunk(rs_t *r)
{
    if (r->out_n == 0 || r->cb == NULL) {
        return ESP_OK;
    }
    esp_err_t err = r->cb(r->out, r->out_n);
    if (err != ESP_OK) {
        r->cb_failed = true;
        return err;
    }
    r->samples += r->out_n;
    r->out_n = 0;
    return ESP_OK;
}

static esp_err_t put_sample(rs_t *r, int16_t x)
{
    r->tail[r->tail_n++] = x;
    if (r->tail_n < 3) {
        return ESP_OK;
    }
    /* (a+b)/2, (b+c)/2 → 2 个 16k 样本 */
    int16_t o0 = (int16_t)(((int32_t)r->tail[0] + r->tail[1]) / 2);
    int16_t o1 = (int16_t)(((int32_t)r->tail[1] + r->tail[2]) / 2);
    r->tail_n = 0;

    r->out[r->out_n++] = o0;
    r->out[r->out_n++] = o1;
    if (r->out_n >= CHUNK_SAMPLES) {
        return flush_chunk(r);
    }
    return ESP_OK;
}

/* 只为合法 JSON 服务：转义引号/反斜杠/控制字符，中文原样保留 */
static size_t json_escape(const char *src, char *dst, size_t cap)
{
    size_t o = 0;
    for (const unsigned char *p = (const unsigned char *)src; *p != '\0'; p++) {
        char tmp[8];
        size_t tl;
        switch (*p) {
        case '"':  tmp[0] = '\\'; tmp[1] = '"';  tl = 2; break;
        case '\\': tmp[0] = '\\'; tmp[1] = '\\'; tl = 2; break;
        case '\n': tmp[0] = '\\'; tmp[1] = 'n';  tl = 2; break;
        case '\r': tmp[0] = '\\'; tmp[1] = 'r';  tl = 2; break;
        case '\t': tmp[0] = '\\'; tmp[1] = 't';  tl = 2; break;
        default:
            if (*p < 0x20) {
                tl = (size_t)snprintf(tmp, sizeof(tmp), "\\u%04x", *p);
            } else {
                tmp[0] = (char)*p;
                tl = 1;
            }
            break;
        }
        if (o + tl >= cap) {
            break;
        }
        memcpy(dst + o, tmp, tl);
        o += tl;
    }
    if (cap > 0) {
        dst[o < cap ? o : cap - 1] = '\0';
    }
    return o;
}

esp_err_t tts_stream(const char *key, const char *host, const char *voice,
                     const char *text, tts_pcm_cb_t cb, tts_stat_t *st)
{
    if (st != NULL) {
        memset(st, 0, sizeof(*st));
    }
    if (key == NULL || key[0] == '\0') {
        return ESP_ERR_INVALID_STATE;
    }
    if (text == NULL || text[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }

    size_t tlen = strlen(text);
    if (tlen > TEXT_MAX) {
        ESP_LOGW(TAG, "文本 %u 字节超上限，截到 %d", (unsigned)tlen, TEXT_MAX);
        tlen = TEXT_MAX;
    }

    rs_t *r = calloc(1, sizeof(rs_t));
    char *rbuf = malloc(READ_BUF);
    char *esc = malloc(TEXT_MAX * 2);
    char *body = malloc(BODY_BUF);
    int16_t *out = malloc(CHUNK_SAMPLES * sizeof(int16_t));
    char *clip = malloc(tlen + 1);

    if (r == NULL || rbuf == NULL || esc == NULL || body == NULL ||
        out == NULL || clip == NULL) {
        ESP_LOGE(TAG, "内存不足（读缓冲/暂存）");
        free(r); free(rbuf); free(esc); free(body); free(out); free(clip);
        return ESP_ERR_NO_MEM;
    }
    r->out = out;
    r->cb = cb;

    memcpy(clip, text, tlen);
    clip[tlen] = '\0';
    json_escape(clip, esc, TEXT_MAX * 2);
    free(clip);

    const char *v = (voice && voice[0]) ? voice : DEFAULT_VOICE;
    int blen = snprintf(body, BODY_BUF,
                        "{\"text\":\"%s\",\"voice_id\":\"%s\",\"format\":\"pcm\","
                        "\"filter_markdown\":true}",
                        esc, v);
    if (blen <= 0 || blen >= BODY_BUF) {
        ESP_LOGE(TAG, "请求体溢出（%d 字节）", blen);
        free(r); free(rbuf); free(esc); free(body); free(out);
        return ESP_ERR_INVALID_SIZE;
    }

    char url[192];
    snprintf(url, sizeof(url), "https://%s/v1/tools/tts",
             (host && host[0]) ? host : "api.deepseek.com");

    char auth[192];
    snprintf(auth, sizeof(auth), "Bearer %s", key);

    esp_http_client_config_t hc = {
        .url               = url,
        .method            = HTTP_METHOD_POST,
        .timeout_ms        = HTTP_TIMEOUT_MS,
        .buffer_size       = READ_BUF,
        .buffer_size_tx    = BODY_BUF,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_err_t ret = ESP_FAIL;
    esp_http_client_handle_t cli = esp_http_client_init(&hc);
    if (cli == NULL) {
        free(r); free(rbuf); free(esc); free(body); free(out);
        return ESP_FAIL;
    }
    esp_http_client_set_header(cli, "Authorization", auth);
    esp_http_client_set_header(cli, "Content-Type", "application/json");

    int64_t t0 = esp_timer_get_time();

    if (esp_http_client_open(cli, blen) != ESP_OK) {
        ESP_LOGE(TAG, "连接 %s 失败", url);
        goto done;
    }
    if (esp_http_client_write(cli, body, blen) != blen) {
        ESP_LOGE(TAG, "请求体写入不完整");
        goto done;
    }

    (void)esp_http_client_fetch_headers(cli);
    {
        int status = esp_http_client_get_status_code(cli);
        if (st != NULL) {
            st->http = status;
        }
        int64_t clen = esp_http_client_get_content_length(cli);
        ESP_LOGI(TAG, "TTS 响应：HTTP %d，Content-Length=%lld，chunked=%d", status,
                 (long long)clen, (int)esp_http_client_is_chunked_response(cli));
        if (status != 200) {
            int n = esp_http_client_read(cli, rbuf, READ_BUF - 1);
            if (n > 0) {
                rbuf[n] = '\0';
                ESP_LOGE(TAG, "TTS HTTP %d：%.200s", status, rbuf);
            } else {
                ESP_LOGE(TAG, "TTS HTTP %d，无响应体", status);
            }
            goto done;
        }
    }

    /* ---- 边收边转边播 ----
     * 结束条件必须用 is_complete_data_received：chunked 传输下 read 偶尔返回 0
     * 但流还没结束，只按 0 判断会把长句子里剩下的音频全丢掉（实测缺到只剩 0.2 秒）。 */
    char dbg[256];
    int dbg_n = 0;
    dbg[0] = '\0';
    {
        uint8_t half = 0;
        bool have_half = false;
        int empty = 0;

        for (;;) {
            if (esp_http_client_is_complete_data_received(cli)) {
                break;
            }
            int n = esp_http_client_read(cli, rbuf, READ_BUF);
            if (n < 0) {
                ESP_LOGW(TAG, "读取响应中断（已收 %d 字节，errno=%d）", r->bytes,
                         esp_http_client_get_errno(cli));
                break;
            }
            if (n == 0) {
                if (++empty > 150) {        /* 3 秒还没新数据，按结束处理 */
                    ESP_LOGW(TAG, "连续无数据，按结束处理（已收 %d 字节）", r->bytes);
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            empty = 0;
            if (dbg_n < (int)sizeof(dbg) - 1) {
                int c = n < (int)sizeof(dbg) - 1 - dbg_n ? n : (int)sizeof(dbg) - 1 - dbg_n;
                memcpy(dbg + dbg_n, rbuf, c);
                dbg_n += c;
                dbg[dbg_n] = '\0';
            }
            for (int i = 0; i < n; i++) {
                uint8_t b = (uint8_t)rbuf[i];
                if (!have_half) {
                    half = b;
                    have_half = true;
                    continue;
                }
                int16_t s = (int16_t)((uint16_t)half | ((uint16_t)b << 8));
                half = 0;
                have_half = false;
                r->bytes += 2;
                if (put_sample(r, s) != ESP_OK) {
                    break;
                }
            }
            if (r->cb_failed) {
                ESP_LOGW(TAG, "播放回调中止，停止接收");
                break;
            }
        }
    }

    (void)flush_chunk(r);       /* 把不满一块的尾巴播完 */

    if (r->samples == 0) {
        ESP_LOGE(TAG, "HTTP 200 但没收到可用 PCM");
        goto done;
    }
    if (r->bytes < 6000) {
        ESP_LOGW(TAG, "PCM 偏短（%d 字节），原始响应开头：%.200s", r->bytes, dbg);
    }
    ret = ESP_OK;

    ESP_LOGI(TAG, "合成完成：%d 字节(24k) → %d 样本(16k, %.2f 秒)，耗时 %u ms",
             r->bytes, r->samples, (float)r->samples / 16000.0f,
             (unsigned)((esp_timer_get_time() - t0) / 1000));

done:
    if (st != NULL) {
        st->bytes = r->bytes;
        st->samples = r->samples;
        st->elapsed_ms = (int)((esp_timer_get_time() - t0) / 1000);
    }
    esp_http_client_close(cli);
    esp_http_client_cleanup(cli);
    free(r);
    free(rbuf);
    free(esc);
    free(body);
    free(out);
    return ret;
}