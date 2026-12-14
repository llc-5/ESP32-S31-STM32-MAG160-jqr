/* ============================================================================
 * link_cmd.h —— 独立命令链路协议（两端共享，必须逐字一致）
 *
 * 为什么单独一根链路：
 *   图像流是连续不断的 166 字节包，命令帧插进去会被 STM32 当成像素数据吞掉
 *   （STM32 正处在"收集 166 字节"状态时不检查 magic），表现为：
 *     - 命令不执行（继电器 IN 一直是高电平）
 *     - 该图像包作废（画面抖一下、瞬间丢帧）
 *   所以命令走一条独立的物理链路，与图像流完全隔离。
 *
 * 物理层：
 *   ESP32-S31 : UART2  TX=IO47  RX=IO48
 *   STM32F103 : USART3 TX=PB10  RX=PB11   （PA2 被屏幕 DC 占用，故用 USART3）
 *   115200 8N1，交叉接线 + 共地
 *
 * 帧格式（7 字节，与图像链路命令帧长度一致，便于复用解析逻辑）：
 *   [0] 0x5A  magic1
 *   [1] 0xA5  magic2
 *   [2] cmd
 *   [3] arg     （电机类命令用作速度 0~100，0 表示默认全速；其余命令填 0）
 *   [4] 0
 *   [5] 0
 *   [6] xor   = 前 6 字节异或
 *
 * 应答（STM32 -> ESP32，同样 7 字节）：
 *   [0] 0x5A  [1] 0xA5  [2] 0x04(RSP_ACK)  [3] cmd  [4] result  [5] 0  [6] xor
 * ========================================================================== */

#ifndef LINK_CMD_H
#define LINK_CMD_H

/* 命令链路波特率：命令量极小，115200 足够，且对线路质量要求低 */
#define CMD_BAUD             115200u

#define CMD_FRAME_BYTES      7u
#define CMD_MAGIC1           0x5Au
#define CMD_MAGIC2           0xA5u

/* 命令码 —— 继电器 */
#define CMD_RELAY_ON         0x01u   /* 闭合继电器 */
#define CMD_RELAY_OFF        0x02u   /* 断开继电器 */
#define CMD_GET_STATUS       0x03u   /* 查询状态（result 回 bit0=继电器 bit1=电机转动） */

/* 命令码 —— 电机（TB6612 双路，arg = 速度 0~100，0 视为全速） */
#define CMD_MOTOR_FWD        0x10u   /* 两轮正转：前进 */
#define CMD_MOTOR_BACK       0x11u   /* 两轮反转：后退 */
#define CMD_MOTOR_LEFT       0x12u   /* 原地左转：左轮反转 + 右轮正转 */
#define CMD_MOTOR_RIGHT      0x13u   /* 原地右转：左轮正转 + 右轮反转 */
#define CMD_MOTOR_STOP       0x14u   /* 双轮停转（IN1=IN2=0，滑行停止） */

/* 应答 */
#define CMD_RSP_ACK          0x04u
#define CMD_RESULT_OK        0x00u
#define CMD_RESULT_FAIL      0x01u

#endif /* LINK_CMD_H */
