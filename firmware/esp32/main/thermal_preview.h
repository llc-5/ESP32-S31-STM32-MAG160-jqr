#ifndef __THERMAL_PREVIEW_H
#define __THERMAL_PREVIEW_H

#include "esp_err.h"

/* ============================================================================
 * MAG160Core 热成像 → ESP32-S31 → STM32F103（SPI 逐行送 8bit 伪彩索引）
 *
 * 与原来 camera_preview 的区别：
 *   - 数据源：OV2640 DVP 摄像头 → MAG160Core USB Bulk 取流
 *   - 输出：240×240 RGB565 → 160×120 的 256 色索引（放大交给 STM32）
 *   - 链路协议从 485 字节/包 变成 165 字节/包，见 link_proto.h
 * ========================================================================== */

/* 无限循环：取流 → 生成索引 → 逐行发给 STM32。出错才返回 */
esp_err_t thermal_run(void);

#endif
