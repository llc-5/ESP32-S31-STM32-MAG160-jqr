/* ============================================================================
 * 在线语音识别（DeepSeek 语音识别接口）
 *
 * 设计：
 *   麦克风录音（板载 ES8311 + 数字麦，16kHz/16bit/单声道）
 *     → 能量 VAD 切句 → 包 44 字节 WAV 头
 *     → HTTPS multipart POST 到 https://<host>/v1/tools/asr
 *     → 拿回 JSON 里的 text → 关键词匹配 → 命令链路驱动继电器/电机
 *
 * 只用一把 API Key（Bearer），没有 AppID，也不需要签名/对时。
 * 端点：POST /v1/tools/asr，multipart 字段名 file，WAV/Ogg，≤120 秒、≤8MB。
 * ========================================================================== */

#ifndef VOICE_AI_H
#define VOICE_AI_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 启动在线识别任务；未配 Key 或没联网时任务自己空转等待，不占用资源 */
esp_err_t voice_ai_start(void);

/* 是否处于可用状态（有 Key + 已联网 + 音频就绪） */
bool voice_ai_ready(void);

/* 最近一次识别文本与命中的命令（供调试/网页读取） */
const char *voice_ai_last_text(void);

/* 手动播放一次「配置完成咯」（配置页的试听按钮、或想确认喇叭是否正常时用）。
 * 只是置个请求标志，真正的播放在语音任务里做，不会阻塞 HTTP 任务。 */
void voice_ai_say_cfg_done(void);

/* 立刻在喇叭里播一遍开机提示音（网页试听用）：有自定义 /spiffs/boot.wav 就播它 */
bool voice_ai_play_boot(void);

/* 手动发起一轮 AI 对话（网页 /api/ai?q=... 用，不用对着麦克风说话也能测
 * ASR 之后的 LLM+TTS 链路）。同样是置标志，真正的网络请求在语音任务里做。 */
bool voice_ai_ask(const char *text);

/* ASR 上传自测（网页 /api/asrtest 用）：用内置的「早上好」PCM 走一遍真实的
 * cloud_asr 上传，验证「听到→识别」这段网络通路。异步执行，结果用
 * voice_ai_asr_test_result 取。 */
bool voice_ai_asr_test_ask(void);
int  voice_ai_asr_test_result(char *out, size_t cap);   /* 返回 rc：0 成功 / -2 未跑过 */

/* 播报统计（供网页确认提示音是否真的播完） */
typedef struct {
    int done;    /* 成功播完的次数 */
    int blocks;  /* 上次播放块数 */
    int fail;    /* 上次是否失败（1=失败） */
    int ms;      /* 上次播放耗时（毫秒） */
    int busy;    /* 1=正在播 */
} voice_play_stat_t;

void voice_ai_play_stat(voice_play_stat_t *st);

/* 音量（0~100）：存 NVS 重启保持；网页 /api/volume 和语音指令都走这里 */
int voice_ai_volume_get(void);
int voice_ai_volume_set(int vol);   /* 返回实际生效值（已限幅 0~100） */

/* ---- 过热保护语音接口（guard.c 调用） ---- */
bool voice_ai_speak(const char *text);   /* 排队在线 TTS 播报（报警 AI 结论）；不可用返回 false */
void voice_ai_play_local_alert(void);    /* 本地预置兜底「温度异常，已断电」 */
void voice_ai_ask_power(void);           /* 播「已解除锁定，是否上电？请说上电」并等待「上电」口令 */
void voice_ai_clear_await_power(void);   /* 清除等待上电确认状态 */
void voice_ai_reset_guard(void);         /* 解除过热锁定（网页按钮用） */
bool voice_ai_guard_locked(void);        /* 当前是否锁定 */

#ifdef __cplusplus
}
#endif

#endif /* VOICE_AI_H */
