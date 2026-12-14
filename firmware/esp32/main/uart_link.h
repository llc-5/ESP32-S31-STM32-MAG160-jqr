#ifndef __UART_LINK_H
#define __UART_LINK_H

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "link_uart.h"

/* ============================================================================
 * ESP32-S31 <-> STM32F103 热成像 UART 链路
 *
 * 物理层：UART1，TX=GPIO38(J2-22)，RX=GPIO43(J2-17)，4.5Mbps 8N1，3.3V TTL。
 * 协议（166B 图像包 / 7B 命令帧 / 7B ACK）见 link_uart.h，两端逐字一致。
 *
 * 该模块独占 UART1，用 mutex 保证「一整包图像」与「一帧命令」不交错。
 * 图像包由 thermal 任务单向发出；继电器命令由网页触发，发后同步等 ACK。
 * ========================================================================== */

esp_err_t uart_link_init(void);

/* 发一整包 166B 图像（调用方已填好 magic/帧号/行号/dir/xor）。
 * mutex 保护，返回 ESP_OK 表示整包写入 UART FIFO 成功。 */
/* 运行时切波特率（自动探测用） */
esp_err_t uart_link_set_baud(uint32_t baud);

/* 在该波特率下握手一次：发 GET_STATUS 等 ACK。
 * 返回该波特率表示对端应答正常，返回 0 表示对端不认这档速率。 */
uint32_t uart_link_probe(uint32_t baud);

/* 整帧一次性发送：len = 行数 × 每行包长，中间不插空闲 */
esp_err_t uart_link_send_frame(const uint8_t *buf, size_t len);

esp_err_t uart_link_send_image(const uint8_t *pkt, size_t len);

/* 发继电器命令并等待 STM32 的 ACK。
 * cmd: LINK_CMD_RELAY_ON / LINK_CMD_RELAY_OFF / LINK_CMD_GET_STATUS
 * result: 输出 ACK 的 RESULT 字节（NULL 表示不关心） */
esp_err_t uart_link_send_cmd(uint8_t cmd, uint8_t *result);

#endif
