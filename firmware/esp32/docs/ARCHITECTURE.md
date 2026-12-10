# ESP32-MAG 架构与链路契约（v1.0）

> 目标板：乐鑫 ESP32-S31-Function-CoreBoard-1（J2 排针）
> 基准固件：`E:/ESP32S31/STM-ESP-MAG160`（USB 取流/测温/伪彩）与 `E:/ESP32S31/MAG160`（FFC/极值叠加）
> 建立日期：2026-12-10

## 1. 系统组成

```
MAG160Core ──USB──> ESP32-S31 ──UART──> STM32F103 ──SPI──> ILI9341 240×320
                        │
                        ├── WiFi(STA) ──> 浏览器（监控网站）
                        └── USB-C ─────> 浏览器（WebSerial，同一页面）
```

- **ESP32-S31**：USB Host 读 MAG160 160×120 原始帧；FFC 校正；查二维温度表测温；
  1%~99% 百分位拉伸生成 8bit 铁红伪彩索引；叠加最高/最低温十字与数字；按方向旋转；
  一路经 UART 送 STM32，一路经 WebSocket 送网页。
- **STM32F103**：UART 收帧，查 256 色调色板，按 160×120 原生 1:1 居中写 ILI9341；
  PB5 控制继电器；SPI 屏驱动与中文字模直接移植参考工程。
- **网站**：实时热像、最高温、帧率、设备信息、串口日志、继电器闭合/断开。只监控，不替代屏幕。

## 2. 与原参考工程的差异（必须记住）

| 项 | 参考工程 STM-ESP-MAG160 | 本工程 |
| --- | --- | --- |
| ESP32 板 | 慧勤智远 CB V1.1（P1） | 乐鑫 Core Board（J2） |
| 链路 | SPI 166B 索引包（IO9/8/12/15） | **UART 帧**（GPIO38 TX / GPIO43 RX） |
| 屏幕驱动 | STM32 现成 ili9341.c | **照搬，不改**（脚位一致：PA0/1/2/5/7/4） |
| 网站 | 无 | 新增，WiFi + WebSerial 双通道 |
| 继电器 | 无 | 新增，F103 PB5 低电平吸合 |

## 3. UART 链路契约（新增，两端逐字一致）

> **设计原则**：包格式、索引语义、测温、伪彩、屏幕驱动**全部照搬**参考工程
> `E:/ESP32S31/STM-ESP-MAG160`，只把物理层从 SPI 改成 UART。不降采样、不重造协议。

物理层：USART1，3.3V TTL，**4.5 Mbps 8N1**。
- 带宽依据：166B × 120 包 = 19920B/帧；115200 下需 1.7s/帧（不可用），
  4.5Mbps 下约 44ms/帧（≈22fps），高于 MAG160 源 15fps。
- 接线 >20cm 时两端同降到 3Mbps（约 66ms/帧，仍够 15fps）。
分辨率保持 **160×120 原生 1:1**，与屏幕一致。

### 3.1 帧格式（照搬参考工程的 166B 索引包）

```
[0]   0xA5        magic1
[1]   0x5A        magic2（双 magic，错位后重新同步）
[2]   frame_id    帧号 0~255 循环
[3]   row         行号（0~119）
[4]   dir         显示方向 0~3
[5]   xor         A5^5A^frame_id^row^dir^160字节索引（整包异或为 0）
[6..165]          160 个 8bit 铁红调色板索引
```

一帧 = 120 包 × 166B = 19920B。UART 115200 下理论 1.73s/帧（约 0.6fps）——
**太慢**。故UART 首版波特率需设为 **2 Mbps 以上**；ESP32-S31 UART 支持 4.5Mbps，
STM32F103 USART1 在 72MHz 下最高 4.5Mbps。取 **4.5Mbps 8N1** 时约 44ms/帧 ≈ 22fps，
高于热成像源 15fps，不丢帧。接线 >20cm 时两端同降到 3Mbps（约 66ms/帧，仍够 15fps）。

### 3.2 索引语义（与 palette_table.h 逐字一致）

```
0 ~ 253  铁红渐变（黑 → 深紫 → 红 → 橙 → 黄 → 白）
254      亮橙：最高温十字与数字
255      青色：最低温十字与数字
描边     索引 0（黑）
```

### 3.3 命令通道（网站 → ESP32 → STM32）

- 命令走 ESP32→STM32 的同一条 TX 线（GPIO38→PA10），与图像包混在同一字节流里。
- 为彻底避免混淆，命令帧用**颠倒 magic** `[5A][A5]`，图像包用 `[A5][5A]`；
  STM32 收到首字节后看第二个字节即可判定包型。

```
[5A][A5][CMD][0x00][0x00][0x00][XOR]   —— 7 字节短帧
CMD: 0x01=继电器闭合  0x02=继电器断开  0x03=状态查询
XOR = 5A ^ A5 ^ CMD ^ 0 ^ 0 ^ 0

STM32 回 ACK（走反向线 PA9→GPIO43，与图像包不同方向，不会混）:
[A5][5A][0x04][CMD][RESULT][0x00][XOR]
CMD: 0x01=继电器闭合  0x02=继电器断开  0x03=状态查询
RESULT: 0x00=成功  0x01=失败
```

### 3.4 网页协议（ESP32 ↔ 浏览器，与链路解耦）

WebSocket（WiFi）与 WebSerial（USB-C）共用一份 JSON：

```
浏览器 → ESP32:  {"cmd":"relay_on"} / {"cmd":"relay_off"} / {"cmd":"get_status"}
ESP32 → 浏览器:  {"evt":"status","fps":15,"tmax":38.5,"connected":true}
                 {"evt":"log","level":"I","msg":"..."}
                 {"evt":"frame","w":160,"h":120,"data":"<base64 索引图>"}
```

网页端用 Canvas 按同一铁红调色板把索引渲染成伪彩（或 ESP32 直接发 RGB565 由网页显示）。


## 4. 引脚映射（乐鑫 Core Board）

### 4.1 ESP32 侧

| 功能 | GPIO | J2 脚 |
| --- | --- | --- |
| UART1 TX → F103 PA10 | GPIO38 | 22 |
| UART1 RX ← F103 PA9 | GPIO43 | 17 |
| MAG160 USB Host | 板载 USB-A | — |
| WiFi | 内置 | — |
| 日志/烧录 | USB-C（COM10） | — |

### 4.2 STM32 侧

| 功能 | 引脚 |
| --- | --- |
| USART1 RX ← ESP32 GPIO38 | PA10 |
| USART1 TX → ESP32 GPIO43 | PA9 |
| ILI9341 RES/CS/DC/SCK/MOSI/LED | PA0/PA1/PA2/PA5/PA7/PA4 |
| 继电器 IN（低吸合） | PB5 |
| 3.3V 供电 | VCC（禁 5V） |

## 5. 网页控制协议（ESP32 ↔ 浏览器）

WebSocket（WiFi）与 WebSerial（USB-C）共用一个 JSON 文本协议：

```
浏览器 → ESP32:  {"cmd":"relay_on"} / {"cmd":"relay_off"} / {"cmd":"get_status"}
ESP32 → 浏览器:  {"evt":"status","fps":15,"tmax":38.5,"connected":true}
                 {"evt":"log","level":"I","msg":"..."}
                 {"evt":"frame","w":160,"h":120,"data":"<base64 160x120 索引>"}
```

> 网页协议在 3.4 节已定义，本节为同一份契约的复述，两处必须逐字一致；
> 修改时请同步更新。图像数据发**索引**而非 RGB565，网页端用同一铁红调色板查表渲染，
> 带宽从 38400B/帧降到 19200B/帧。

帧数据网页端用 Canvas 渲染（铁红查表在网页端做，或从 ESP32 直接发 RGB565）。
