/* DeepSeek 语音合成（/v1/tools/tts，format=pcm）
 *
 * 返回的是 24kHz / 16bit / 单声道裸流，本板 codec 固定 16kHz，
 * 所以边收边做 24k→16k 的「3 进 2 出」抽取：每 3 个输入样本出 2 个
 * 输出样本（每个输出取相邻两点均值，顺带压掉一点高频混叠）。
 * 只用 3 个样本的尾巴做跨块衔接，不吃内存，块边界也不会断音。
 *
 * 设计成「回调式」而不是「整段返回」，原因有两个：
 *   1. 服务器是边合成边吐数据，整段攒完再播会让用户干等十几秒；
 *   2. 流中断时已经播出去的部分不会白费，也不会占一大块 PSRAM。
 */

#ifndef DS_TTS_H
#define DS_TTS_H

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 回调：给一段 16kHz 单声道 PCM，返回非 ESP_OK 可中止后续接收 */
typedef esp_err_t (*tts_pcm_cb_t)(const int16_t *pcm, int samples);

typedef struct {
    int http;        /* HTTP 状态码，0=没连上 */
    int bytes;       /* 服务端原始 PCM 字节数（24kHz） */
    int samples;     /* 已交给回调的 16k 样本数 */
    int elapsed_ms;  /* 总耗时 */
} tts_stat_t;

/* 合成一句话并把 PCM 一路推给 cb。voice 传 NULL 用默认女声 stella。 */
esp_err_t tts_stream(const char *key, const char *host, const char *voice,
                     const char *text, tts_pcm_cb_t cb, tts_stat_t *st);

#ifdef __cplusplus
}
#endif

#endif /* DS_TTS_H */