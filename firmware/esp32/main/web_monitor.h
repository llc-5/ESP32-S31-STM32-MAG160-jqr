#ifndef __WEB_MONITOR_H
#define __WEB_MONITOR_H

#include <stdint.h>
#include <stdarg.h>
#include "esp_err.h"

/* ============================================================================
 * 监控网站：WiFi(STA) + 热点配网，一套 JSON 协议同时服务三个页面
 *
 * 页面（都在 SPIFFS 里，改网页不需要改 C 代码）：
 *   /           主页面：热像画面 + 实时日志
 *   /control    控制页：继电器、电机、语音状态
 *   /config     配置页：WiFi 凭据 + AI API Key
 *
 * 浏览器 -> ESP32（WebSocket 文本行）：
 *   {"cmd":"relay_on"} {"cmd":"relay_off"} {"cmd":"status"}
 *   {"cmd":"motor_fwd"} motor_back / motor_left / motor_right / motor_stop
 *
 * ESP32 -> 浏览器：
 *   {"evt":"frame",...} {"evt":"status",...} {"evt":"ack",...}
 *   {"evt":"log",...}   {"evt":"voice",...}
 * ========================================================================== */

/* 启动 WiFi + HTTP/WebSocket 服务；必须在 nvs_flash_init() 之后调用 */
esp_err_t web_monitor_start(void);

/* thermal 任务每生成一帧调用 */
void web_monitor_push_frame(const uint8_t *idx, uint8_t dir,
                            uint16_t w, uint16_t h,
                            int32_t tmax, int32_t tmin,
                            uint32_t fpa, float fps);

/* 日志钩子 */
int web_monitor_log_vprintf(const char *fmt, va_list ap);

/* ---- 给语音模块用的小接口 ---- */
bool         web_monitor_wifi_connected(void);   /* STA 是否拿到 IP */
bool         web_monitor_ai_configured(void);    /* AI Key 是否已填 */
const char  *web_monitor_api_key(void);          /* 空串表示没配 */
const char  *web_monitor_ai_host(void);          /* 默认 api.deepseek.com */

/* 助手称呼（网页可改，存 NVS，默认「老傻子」）：唤醒词 + LLM 自我介绍都用它 */
const char  *web_monitor_assistant_name(void);

/* 是否使用 AI 语音（网页开关，存 NVS，默认开）：关掉后在线语音（唤醒/识别/对话）整体暂停 */
bool         web_monitor_use_ai(void);

/* 语音结果广播：text=识别文本，cmd=命中的命令名（未命中传 NULL），ok=是否已执行 */
void web_monitor_push_voice(const char *text, const char *cmd, int ok);

/* AI 一轮对话（用户那句 + AI 回答），cmd=本轮触发的动作名，ok=动作是否执行成功。
 * 网页 /chat 页按此分左右气泡；未联网时页面照样显示历史，不会变成 404。 */
void web_monitor_push_ai(const char *user_text, const char *reply,
                         const char *cmd, int ok);

#endif
