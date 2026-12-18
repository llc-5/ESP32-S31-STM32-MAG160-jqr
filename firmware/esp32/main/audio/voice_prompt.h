/* 语音提示音（预生成 PCM，存 flash 常量区，不占 RAM）
 *
 *  # VOICE_CFG_DONE（配置完成咯，34800 样本 / 2.17 秒）
 *  # VOICE_GOOD_MORNING（早上好，29346 样本 / 1.83 秒）
 */

#ifndef VOICE_PROMPT_H
#define VOICE_PROMPT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

extern const int16_t VOICE_CFG_DONE[];
extern const unsigned VOICE_CFG_DONE_SAMPLES;   /* 单声道样本数 */
extern const int16_t VOICE_GOOD_MORNING[];
extern const unsigned VOICE_GOOD_MORNING_SAMPLES;   /* 单声道样本数 */
extern const int16_t VOICE_OVERHEAT_CUT[];
extern const unsigned VOICE_OVERHEAT_CUT_SAMPLES;
extern const int16_t VOICE_ASK_POWER[];
extern const unsigned VOICE_ASK_POWER_SAMPLES;

#ifdef __cplusplus
}
#endif

#endif /* VOICE_PROMPT_H */
