# MAG160 热成像系统（ESP32-S31 + STM32F103 + ILI9341）

MAG160Core 热成像模组（160×120，USB 输出）的完整显示与监控方案。

```
MAG160Core --USB--> ESP32-S31 --UART 4.5Mbps--> STM32F103C8T6 --SPI--> ILI9341 240×320
                        |
                        +-- WiFi STA --> 浏览器（监控网页）
                        +-- USB-C ----> 浏览器（WebSerial，同一页面）
```

- **ESP32-S31**：USB Host 读 MAG160 原始帧 → FFC 快门校正 → 二维查表测温 → 铁红伪彩索引 → 按行打包经 UART 发送；同时托管监控网页。
- **STM32F103C8T6**：UART 收 166 字节/行 → 查 256 色调色板转 RGB565 → 160×120 原生 1:1 写 ILI9341；PB5 控制继电器。
- **网页**：实时热像、最高/最低温、帧率、设备状态、串口日志、继电器闭合/断开。仅监控，不替代屏幕。

## 目录结构

```
firmware/esp32/     ESP32-S31 工程（ESP-IDF，目标 esp32s31）
firmware/stm32/     STM32F103 工程（Keil MDK，Project.uvprojx）
docs/使用手册.docx   系统说明、烧录、网页使用、故障排查、技术参数
docs/接线图.docx     完整接线表 + 连接示意图
docs/wiring_diagram.png  连接示意图原图
```

## 硬件

| 部件 | 型号 |
| --- | --- |
| 主控 | 乐鑫 ESP32-S31-Function-CoreBoard-1 |
| 显示控制 | STM32F103C8T6 最小系统板 |
| 显示屏 | ILI9341 2.4 寸，240×320，SPI |
| 热成像 | MAG160Core（USB Bulk，VID 0x833C） |
| 执行 | 3.3V 逻辑继电器模块（接 PB5） |

## 关键接线

| 信号 | ESP32 | STM32 |
| --- | --- | --- |
| UART TX → RX | GPIO38（J2-22） | PA10（USART1_RX） |
| UART RX ← TX | GPIO43（J2-17） | PA9（USART1_TX） |
| 上拉 | GPIO43 经 10kΩ 到 3.3V | — |
| 共地 | GND | GND |

屏幕：RES=PA0、CS=PA1、DC=PA2、SCK=PA5、MOSI=PA7、BL=PA4（VCC 只能 3.3V）。
继电器：IN=PB5（低电平吸合）。

完整接线见 `docs/接线图.docx`。

## 构建与烧录

### ESP32

环境：ESP-IDF v6.1.1，目标 `esp32s31`。

```bash
idf.py set-target esp32s31
idf.py build
idf.py -p <串口> -b 921600 flash
```

实测串口为 COM10（CP210x）。固件产物：`build/ESP32-MAG.bin`。

依赖说明：USB Host 组件（`espressif/usb`）需从组件仓库获取，或使用随工程提供的 `dependencies.lock` 与本地 `managed_components`。

### STM32

用 Keil MDK 打开 `firmware/stm32/Project.uvprojx`，编译后下载。编译产物 `Objects/Project.hex`。

本工程实测：Code 5164 字节、RAM 约 2.5KB，0 Error 0 Warning。

## 网页使用

1. 上电后 ESP32 自动连接 WiFi `G203`，串口日志打印 `WiFi 已连接, IP=x.x.x.x`。
2. 同一网段浏览器打开 `http://该IP/`。
3. 页面选择「WiFi（WebSocket）」→ 连接。
4. USB 数据线方式：选择「WebSerial」，需从 localhost 或 HTTPS 打开页面。

## 链路协议

一包 166 字节 = 6 字节头（`A5 5A` + 帧号 + 行号 + 方向 + 异或）+ 160 字节铁红调色板索引。
120 包/帧；整包异或为 0。命令帧用颠倒 magic `5A A5`（7 字节）与图像包区分。

两端定义逐字一致，见 `link_uart.h`（两个工程各有一份副本）。

## 温度说明

使用 MAG160Core 出厂二维温度查找表（raw + FPA），范围约 -7℃ ~ 53℃。
原厂每台标定系数无法获取，绝对温度约 ±1℃ 误差，相对温差与极值位置可信。**不适用于计量场合**。

## 已知限制

- 4.5Mbps 对杜邦线长度敏感：超过 20cm 建议两端同时降到 3Mbps。
- 摄像头（OV2640）与 TF 卡功能未实现（本版本范围外）。
- 板载音频（ES8311 / J9 扬声器）未启用。

## 文档

- `docs/使用手册.docx`：系统概述、硬件清单、接线要点、烧录、网页使用、显示方向、温度说明、常见问题、技术参数、文件说明。
- `docs/接线图.docx`：连接总览、UART 链路、屏接线、模组、继电器、供电、引脚速查、上电复查与验证顺序。
