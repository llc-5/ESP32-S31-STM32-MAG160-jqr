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

#ifdef __cplusplus
}
#endif

#endif /* VOICE_AI_H */
