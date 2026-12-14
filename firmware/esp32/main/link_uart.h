#ifndef __LINK_UART_H
#define __LINK_UART_H

#include <stdint.h>

/* ============================================================================
 * ESP32-S31 -> STM32F103CBT6 热成像链路协议（UART 版，两端必须逐字一致）
 *
 * 来源：照搬 E:/ESP32S31/STM-ESP-MAG160/ESP32/main/link_proto.h，
 *       仅把物理层从 SPI 改为 UART，包格式 / 索引语义 / 方向 / 布局一律不改。
 *
 * 一包 = 一整行「伪彩索引」，共 166 字节：
 *   [0]   0xA5        magic1
 *   [1]   0x5A        magic2（双 magic，便于错位后重新同步）
 *   [2]   frame_id    帧号 0~255 循环，仅调试用
 *   [3]   row         行号（0~119）
 *   [4]   dir         当前显示方向 0~3（见下方 LINK_DIR_* 定义）
 *   [5]   xor         整包 166 字节异或 == 0（含本字节）
 *   [6..165]          160 个 8bit 调色板索引（0~255，不是 RGB565）
 *                     dir=0/2 时 160 字节全用；dir=1/3 时只有前 120 字节有效，
 *                     其余填 0 —— 保持包长固定，STM32 接收缓冲长度不用动态改。
 *
 * 为什么传「已经旋转好的图」而不是让 STM32 转：
 *   旋转需要整帧缓冲（160×120 = 19200 字节），STM32F103CBT6 只有 20KB SRAM，
 *   加上包缓冲和栈就超了。ESP32 有 PSRAM，旋转在这里做，STM32 只管按行放大写屏。
 *
 * 为什么传索引而不是 RGB565：
 *   热成像伪彩本质只有 256 色。传索引 1 字节/像素，带宽直接减半。
 *   160×120 索引只要 19200 字节/帧；放大交给 STM32 顺手做。
 *
 * 物理层：UART，3Mbps 8N1，3.3V TTL，ESP32 为主机单向发送画面。
 *   整帧一次性灌进发送 FIFO（不再逐包插 120us 空闲）：
 *   dir 0/2 共 19920 B ≈ 66ms/帧；dir 1/3 共 20160 B ≈ 67ms/帧。
 *   4.5Mbps 是 STM32 侧 USART1 理论上限（72MHz/16），线短可再提。
 *
 * 接线（目标板：乐鑫 ESP32-S31-Function-CoreBoard-1，J2 排针）：
 *   ESP32 GPIO38 (TX, J2-22) -> STM32 PA10 (USART1_RX)
 *   ESP32 GPIO43 (RX, J2-17) <- STM32 PA9  (USART1_TX)
 *   ESP32 GPIO43 需 10K 上拉到 3.3V
 *   GND 共地（必须接，否则高速率下全是误码）
 *
 * 命令帧（网站 -> ESP32 -> STM32，走同一条 TX 线，与图像包共用字节流）：
 *   用颠倒 magic [5A][A5] 与图像包 [A5][5A] 区分，收满 2 字节即可判定包型。
 *   [0] 0x5A   cmd_magic1
 *   [1] 0xA5   cmd_magic2
 *   [2] CMD    0x01=继电器闭合 0x02=继电器断开 0x03=状态查询
 *   [3..5] 0  保留
 *   [6] xor    5A ^ A5 ^ CMD ^ 0 ^ 0 ^ 0
 *
 * ACK（STM32 -> ESP32，走反向线 PA9->GPIO43，方向与图像包相反，不会混）：
 *   [0] 0xA5
 *   [1] 0x5A
 *   [2] 0x04   type=ACK
 *   [3] CMD    回显命令
 *   [4] RESULT 0x00=成功 0x01=失败
 *   [5] 0x00
 *   [6] xor    整包 7 字节异或 == 0
 * ========================================================================== */

/* 源画幅 160×120（热成像原生分辨率） */
#define LINK_PIX_W        160u
#define LINK_PIX_H        120u
#define LINK_ROW_BYTES    160u    /* dir 0/2：每行 160 字节 */
#define LINK_ROW_BYTES_ROT 120u   /* dir 1/3：每行 120 字节（旋转后只有 120 列） */
#define LINK_HDR_BYTES    6u
#define LINK_PKT_BYTES    (LINK_HDR_BYTES + LINK_ROW_BYTES)  /* 166，非旋转时的包长 */
#define LINK_PKT_BYTES_MAX LINK_PKT_BYTES

/* 包长随方向变：旋转后不再用 0 补齐到 166，省掉每帧 25% 的填充字节。
 * 两端都按「第 4 字节 dir 已知后」算包长，异或也只算实际长度。
 *   dir 0/2：6+160 = 166 B/行 × 120 行 = 19920 B
 *   dir 1/3：6+120 = 126 B/行 × 160 行 = 20160 B */
#define LINK_PKT_LEN(dir_) (LINK_HDR_BYTES + \
        (((dir_) == LINK_DIR_90 || (dir_) == LINK_DIR_270) ? LINK_ROW_BYTES_ROT : LINK_ROW_BYTES))
#define LINK_ROWS(dir_)    ((((dir_) == LINK_DIR_90 || (dir_) == LINK_DIR_270) ? LINK_PIX_W : LINK_PIX_H))

/* 显示方向：按键循环切换
 *   dir 0：原样      160×120 → 160×120 @ (40,70)
 *   dir 1：顺时针90° 120×160 → 120×160 @ (60,40)
 *   dir 2：180°      160×120 → 160×120 @ (40,70)（内容已翻转）
 *   dir 3：逆时针90° 120×160 → 120×160 @ (60,40)（内容已翻转）
 * 旋转在 ESP32 端完成，STM32 只按 dir 选写屏区域和行宽。 */
#define LINK_DIR_0        0u
#define LINK_DIR_90       1u
#define LINK_DIR_180      2u
#define LINK_DIR_270      3u
#define LINK_DIR_COUNT    4u

/* 图像包 magic */
#define LINK_MAGIC1       0xA5u
#define LINK_MAGIC2       0x5Au

/* 命令帧 magic（颠倒，与图像包区分） */
#define LINK_CMD_MAGIC1   0x5Au
#define LINK_CMD_MAGIC2   0xA5u
#define LINK_CMD_BYTES    7u

/* 命令字 */
#define LINK_CMD_RELAY_ON    0x01u
#define LINK_CMD_RELAY_OFF   0x02u
#define LINK_CMD_GET_STATUS  0x03u
#define LINK_RSP_ACK         0x04u

/* ACK 结果 */
#define LINK_RESULT_OK       0x00u
#define LINK_RESULT_FAIL     0x01u

/* 特殊索引（与 palette_table.h 对应） */
#define LINK_IDX_BORDER   0u      /* 描边：黑 */
#define LINK_IDX_MAX      254u    /* 最高温：亮橙 */
#define LINK_IDX_MIN      255u    /* 最低温：青 */

/* STM32 端显示布局（240×320 竖屏）—— 160×120 原生 1:1 居中
 * 横屏(dir 0/2)：160×120 @ (40,70)
 * 竖屏(dir 1/3)：120×160 @ (60,40)
 * 顶部留白放中文模式名「铁红」：横屏 70px、竖屏 40px。 */
#define LINK_DISP_W       160u
#define LINK_DISP_H       120u
#define LINK_DISP_X0      40u
#define LINK_DISP_X1      60u
#define LINK_DISP_Y0      70u
#define LINK_DISP_Y1      40u

/* 物理层 */
#define LINK_UART_BAUD    3000000UL     /* 方案2：1.5M -> 3M（STM32 上限 4.5M） */
/* 旧固件兼容速率：STM32 还没烧新 hex 时，ESP32 探测不到 ACK 就自动回落到这档 */
#define LINK_UART_BAUD_LEGACY 1500000UL
#define LINK_UART_DATA    8u
#define LINK_UART_STOP    1u
#define LINK_UART_PARITY  0u

#endif
