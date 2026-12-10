# MAG160 热成像系统（ESP32-S31 + STM32F103 + ILI9341）

MAG160Core 热成像模组（160×120，USB 输出）的完整显示与监控方案。

```
MAG160Core --USB--> ESP32-S31 --UART 1.5Mbps--> STM32F103C8T6 --SPI--> ILI9341 240×320
                        |
                        +-- WiFi STA --> 浏览器（监控网页）
                        +-- USB-C ----> 浏览器（WebSerial，同一页面）
```

- **ESP32-S31**：USB Host 读 MAG160 原始帧 → FFC 快门校正 → 二维查表测温 → 铁红伪彩索引 → 按行打包经 UART 发送；同时托管监控网页。
- **STM32F103C8T6**：UART 收 166 字节/行 → 查 256 色调色板转 RGB565 → 160×120 原生 1:1 写 ILI9341；PB5 控制继电器。
- **网页**：实时热像、最高/最低温、帧率、设备状态、串口日志、继电器闭合/断开。仅监控，不替代屏幕。

## 配置化设计（重要）

代码里**没有任何硬编码凭据**：

| 内容 | 存放位置 | 如何修改 |
| --- | --- | --- |
| 监控网页 `index.html`、配网页 `config.html` | ESP32 的 SPIFFS 分区 | 改 `firmware/esp32/spiffs/` 后重传文件分区，**不必重编译** |
| WiFi 名称 / 密码 | NVS 分区 | 连热点配网，或网页「⚙ 配置网络」 |
| AI API Key | NVS 分区 | 同上 |

首次上电（NVS 为空）会自动开热点 **MAG160-Setup**（密码 `mag160setup`），手机连上后打开 `http://192.168.4.1/` 会自动跳到配网页。

> 热点在任何情况下都会保留（APSTA 模式），所以 WiFi 密码填错也能连热点重配，不需要按复位键。

## 目录结构

```
firmware/esp32/          ESP32-S31 工程（ESP-IDF，目标 esp32s31）
firmware/esp32/partitions.csv   自定义分区表（app 1.1875MB + storage 704KB）
firmware/esp32/spiffs/          网页源文件（打包成 storage 分区镜像）
firmware/stm32/          STM32F103 工程（Keil MDK，Project.uvprojx）
docs/使用手册.docx       系统说明、烧录、网页使用、故障排查、技术参数
docs/接线图.docx         完整接线表 + 连接示意图
docs/wiring_diagram.png  连接示意图原图
```

## 硬件

| 部件 | 型号 |
| --- | --- |
| 主控 | 乐鑫 ESP32-S31-Function-CoreBoard-1 |
| 显示控制 | STM32F103C8T6 最小系统板（晶振 8MHz） |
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

`idf.py flash` 会同时烧 app 和 SPIFFS 文件系统（分区表见 `partitions.csv`）。

**只改网页时**（不重编译 C 代码）：

```bash
idf.py -p <串口> flash        # 增量，几秒完成
```

实测串口为 COM10（CP210x）。固件产物：`build/ESP32-MAG.bin`。

依赖说明：USB Host 组件（`espressif/usb`）需从组件仓库获取，或使用随工程提供的 `dependencies.lock` 与本地 `managed_components`。

### STM32

用 Keil MDK 打开 `firmware/stm32/Project.uvprojx`，编译后下载。编译产物 `Objects/Project.hex`。

本工程实测：Code 5932 字节、RAM 约 3.4KB，0 Error 0 Warning。

## 网页使用

**首次配网**：手机连热点 `MAG160-Setup`（密码 `mag160setup`）→ 打开 `http://192.168.4.1/`（自动进配置页）→ 填 WiFi 名/密码 → 保存，设备重启后自动连接。

**正常使用**：

1. 串口日志会打印 `WiFi 已连接, IP=x.x.x.x`。
2. 同一网段浏览器打开 `http://该IP/`。
3. 页面选择「WiFi（WebSocket）」→ 连接。
4. 改 WiFi 时点页面右上角「⚙ 配置网络」。
5. USB 数据线方式：选择「WebSerial」，需从 localhost 或 HTTPS 打开页面。

## 链路协议

一包 166 字节 = 6 字节头（`A5 5A` + 帧号 + 行号 + 方向 + 异或）+ 160 字节铁红调色板索引。
120 包/帧；整包异或为 0。命令帧用颠倒 magic `5A A5`（7 字节）与图像包区分。

两端定义逐字一致，见 `link_uart.h`（两个工程各有一份副本）。

STM32 用 DMA1_Channel5 循环模式 + 1024 字节环形缓冲接收，主循环按 magic 扫描重新同步（UART 无 CS 包络，不依赖空闲中断）。

## 波特率与信号完整性

当前链路为 **1.5Mbps**（72MHz ÷ 1.5M = BRR 48，精确整除）。

> **为什么不更快？** 在面包板 + 杜邦线上，4.5Mbps 误码率过高——实测 `MAGIC` 能命中 857 次，但 166 字节的包整包异或校验全部失败（任一字节出错即全废），表现为屏幕一直显示"未连接"。
> 降到 1.5Mbps 后链路稳定。若把线路焊到洞洞板或缩短到 5cm 以内，可改回 3~4.5Mbps：只需同时修改两端 `link_uart.h` 的 `LINK_UART_BAUD` 并重新烧录。

STM32 屏幕下方有 **UART 诊断面板**，排查时很有用：

| 指标 | 含义 | 判读 |
| --- | --- | --- |
| `RX` | 收到字节总数 | **0 = 物理层不通**（接线/共地/波特率） |
| `MAGIC` | 命中 `A5 5A` 次数 | 明显多于实际包数说明发生错位 |
| `XORB` | 整包校验失败次数 | 大量增长 = 误码或错位 |
| `PKTOK` | 校验通过的包数 | **应持续增长**，为 0 则图像不会出现 |
| `ORE` | USART 溢出次数 | >0 说明读取跟不上 |

## 温度说明

使用 MAG160Core 出厂二维温度查找表（raw + FPA），范围约 -7℃ ~ 53℃。
原厂每台标定系数无法获取，绝对温度约 ±1℃ 误差，相对温差与极值位置可信。**不适用于计量场合**。

## 已知限制

- 1.5Mbps 是为面包板/杜邦线选的保守值；焊板后可提升到 3~4.5Mbps。
- 帧率约 6 fps（受 1.5Mbps 限制），源模组为 15 fps。
- 摄像头（OV2640）与 TF 卡功能未实现（本版本范围外）。
- 板载音频（ES8311 / J9 扬声器）未启用；语音控制功能尚未实现。

## 文档

- `docs/使用手册.docx`：系统概述、硬件清单、接线要点、烧录、网页使用、显示方向、温度说明、常见问题、技术参数、文件说明。
- `docs/接线图.docx`：连接总览、UART 链路、屏接线、模组、继电器、供电、引脚速查、上电复查与验证顺序。
