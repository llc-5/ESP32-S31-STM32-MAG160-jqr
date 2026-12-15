/* 语音提示音（预生成 PCM，存 flash 常量区，不占 RAM）
 *
 * VOICE_CFG_DONE：Windows TTS「配置完成咯」，16kHz / 16bit / 单声道，
 *                 含前后各 50ms 静音，增益 0.75。由 voice_prompt.c 自动生成。
 */

#ifndef VOICE_PROMPT_H
#define VOICE_PROMPT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern const int16_t VOICE_CFG_DONE[];
extern const unsigned VOICE_CFG_DONE_SAMPLES;   /* 单声道样本数 */

#ifdef __cplusplus
}
#endif

#endif /* VOICE_PROMPT_H */