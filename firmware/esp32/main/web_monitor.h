#ifndef __WEB_MONITOR_H
#define __WEB_MONITOR_H

#include <stdint.h>
#include <stdarg.h>
#include "esp_err.h"

/* ============================================================================
 * 监控网站：WiFi(STA) + WebSerial(USB-C) 双通道，同一份页面协议
 *
 * 通道 A - WiFi：连 NVS 里保存的 WiFi（未配置时开热点配网），
 *          托管网页，浏览器用 WebSocket 连 ESP32。
 * 通道 B - WebSerial：浏览器用 USB-C(COM7 USB-Serial-JTAG 或 COM10) 直接
 *          与 UART0 通信，走同一套 JSON 文本行协议。
 *
 * 两个通道都输出/接收逐行 JSON：
 *   浏览器 -> ESP32: {"cmd":"relay_on"} / relay_off / status
 *   ESP32 -> 浏览器: {"evt":"frame",...} / {"evt":"status",...} / {"evt":"log",...}
 *
 * 只监控不替代屏幕：STM32 ILI9341 是主显示，网页是镜像 + 控制。
 * ========================================================================== */

/* 启动 WiFi(STA) + HTTP/WebSocket 服务；初始化日志转发。
 * 必须在 nvs_flash_init() 之后调用。 */
esp_err_t web_monitor_start(void);

/* thermal 任务每生成一帧调用：把旋转后的索引图 + 极值推给两个通道。
 * idx: 160×120（或旋转后 120×160）的 8bit 索引，长度 w*h。
 * tmax/tmin: 0.01℃。 fpa: 探测器原始值。 fps: 当前帧率。 */
void web_monitor_push_frame(const uint8_t *idx, uint8_t dir,
                            uint16_t w, uint16_t h,
                            int32_t tmax, int32_t tmin,
                            uint32_t fpa, float fps);

/* 日志钩子：由 ESP-IDF 日志系统回调，转发 "I/W/E..." 行给网页。
 * 在 main 里用 esp_log_set_vprintf(web_monitor_log_vprintf) 安装。 */
int web_monitor_log_vprintf(const char *fmt, va_list ap);

#endif
