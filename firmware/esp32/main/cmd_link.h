/* ============================================================================
 * cmd_link.h —— ESP32 侧独立命令链路（UART2）
 *
 * 引脚落值（改接线只需改这里）：
 *   CMD_TX_PIN = GPIO47 -> STM32 PB11 (USART3_RX)   [J2 第 13 脚]
 *   CMD_RX_PIN = GPIO48 <- STM32 PB10 (USART3_TX)   [J2 第 14 脚]
 *   共地必须接（J2 第 1/2/8/33/34/37/38 脚任一）
 *
 * 为什么不是 GPIO4/5：
 *   - J2 排针根本没有 GPIO5（40 脚里只引出 GPIO4）
 *   - GPIO33~37 被八线 PSRAM 占用（Core Board 带 8MB Octal PSRAM）
 *   - GPIO36/37/60/61 是 strapping / RGB LED / BOOT 键，不能挪作信号
 *   - GPIO58/59 是 UART0 日志口，留给烧录调试
 *   - 选 47/48 还因为它们在 J2 上是相邻两脚（13、14），接线最短最省事
 * ========================================================================== */
#ifndef CMD_LINK_H
#define CMD_LINK_H

#include <stdint.h>
#include "esp_err.h"
#include "link_cmd.h"      /* 命令码与帧格式（与 STM32 共享） */

#define CMD_TX_PIN      47      /* J2 第 13 脚 -> STM32 PB11 */
#define CMD_RX_PIN      48      /* J2 第 14 脚 <- STM32 PB10 */

/* 等 ACK 的超时（毫秒） */
#define CMD_ACK_TIMEOUT_MS  300

esp_err_t cmd_link_init(void);

/* 发一条命令并等 ACK；result 返回 STM32 的执行结果（0=成功） */
esp_err_t cmd_link_send_cmd(uint8_t cmd, uint8_t *result);

/* 带参数的版本：电机命令用 arg 传速度（0~100，0=全速） */
esp_err_t cmd_link_send_arg(uint8_t cmd, uint8_t arg, uint8_t *result);

#endif /* CMD_LINK_H */
