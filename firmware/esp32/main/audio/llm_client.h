/* DeepSeek 对话（chat/completions，OpenAI 兼容格式）
 *
 * 为什么单独一个文件：语音识别（asr_client 逻辑）只负责「听成字」，
 * 「懂意思 + 给指令」交给大模型，两者故障互不影响。
 *
 * 请求：POST https://<host>/chat/completions
 *   {"model":"deepseek-flash","messages":[...],"stream":false,"max_tokens":320}
 * 响应：choices[0].message.content
 *
 * 只在内存里保留最近 3 轮，避免长会话把 token 和 RAM 都烧掉。
 */

#ifndef LLM_CLIENT_H
#define LLM_CLIENT_H

#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 一条回答的最大长度（含结束符）。TTS 与网页显示都用这个上限 */
#define LLM_REPLY_MAX 512

/* 发一轮对话。key/host 传空则用默认 api.deepseek.com。
 * 成功时 out_reply 里是模型回答原文（可能带 <cmd> 标记，交给上层解析）。 */
esp_err_t llm_chat(const char *key, const char *host,
                   const char *user_text, char *out_reply, size_t cap);

/* 视觉对比：把两张 PNG 图（基准/当前热像）和文字 prompt 一起发给 deepseek-flash，
 * 返回模型的中文回答（用于报警播报/网页显示）。 */
esp_err_t llm_vision_compare(const char *key, const char *host,
                             const char *prompt,
                             const uint8_t *png_a, size_t len_a,
                             const uint8_t *png_b, size_t len_b,
                             char *out_reply, size_t cap);

/* 清空对话历史（换 Key、重启对话、网页点「清空」时用） */
void llm_reset_history(void);

/* 已缓存的对话轮数（网页调试显示） */
int llm_history_turns(void);

#ifdef __cplusplus
}
#endif

#endif /* LLM_CLIENT_H */