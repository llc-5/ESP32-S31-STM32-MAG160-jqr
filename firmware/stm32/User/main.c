/* ============================================================================
 * STM32F103C8T6 接收端 —— MAG160 热成像 160×120 伪彩图 + 继电器控制
 *
 * 数据来源：ESP32-S31 经 UART1 逐行送来 8bit 调色板索引。
 *   一包 166 字节 = 6 字节头 + 160 字节索引，120 行一帧，4.5Mbps。
 *   协议见 link_uart.h（与 ESP32 端逐字一致）。
 *
 * 本端职责：
 *   1. USART1(PA10=RX/PA9=TX) 4.5Mbps + DMA1_Channel5 循环接收
 *      UART 没有 SPI 的 CS 包络，靠 USART1 IDLE 中断切包
 *   2. 校验 magic / 行号 / 异或
 *   3. 查 s_palette 把 8bit 索引转 RGB565，160×120 原生 1:1 居中写屏
 *   4. 写 ILI9341（硬件 SPI1 @18MHz）
 *   5. 收 5A A5 命令帧 -> PB5 继电器（低吸合）-> 回 ACK
 *
 * 屏接线（沿用原工程 ili9341.h）：
 *   PA0=RES  PA1=CS  PA2=DC  PA5=SCK  PA7=SDI  PA4=LED(背光)
 * 链路接线：
 *   PA10=USART1_RX <- ESP32 GPIO38(TX)
 *   PA9 =USART1_TX -> ESP32 GPIO43(RX)
 *   PB5 =继电器 IN（低电平吸合）
 *   GND 必须与 ESP32 共地
 *
 * 内存：STM32F103C8T6 只有 20KB SRAM，放不下 160×120 整帧（19200B），
 * 所以按「一行一包」流送：收一行立刻查表写屏，不存整帧。
 * ========================================================================== */

#include <stdbool.h>
#include <string.h>

#include "stm32f10x.h"
#include "delay.h"
#include "ili9341.h"
#include "link_uart.h"
#include "mode_glyphs.h"
#include "palette_table.h"

/* ---- 继电器（PB5，低电平吸合）---- */
#define RELAY_PORT        GPIOB
#define RELAY_PIN         GPIO_Pin_5
#define RELAY_ON()        GPIO_ResetBits(RELAY_PORT, RELAY_PIN)
#define RELAY_OFF()       GPIO_SetBits(RELAY_PORT, RELAY_PIN)

/* ---- UART 链路 DMA 位（STM32F1 DMA_CCR 位序，勿凭印象写）----
 *   bit0 EN, bit1 TCIE, bit2 HTIE, bit3 TEIE, bit4 DIR, bit5 CIRC,
 *   bit6 PINC, bit7 MINC, bit8:9 PSIZE, bit10:11 MSIZE ---- */
#define LINK_DMA_CCR_EN        (1UL << 0)
#define LINK_DMA_CCR_CIRC      (1UL << 5)   /* 循环模式：持续接收，IDLE 切包 */
#define LINK_DMA_CCR_MINC      (1UL << 7)

/* DMA1_Channel5 的 ISR/IFCR 位（通道5 = bit16..19 区间，用 CGIF5=bit17? 见下）
 * STM32F1: 通道 n 的 4 个标志在 ISR 中占 bit[(n-1)*4 .. (n-1)*4+3]。
 * 通道5 -> bit16(GIF5) bit17(TCIF5) bit18(HTIF5) bit19(TEIF5)。
 * 循环模式下主要清 GIF。 */
#define LINK_DMA_IFCR_CGIF5    (1UL << 16)

/* USART1 状态位 */
#define LINK_USART_SR_RXNE     (1UL << 5)
#define LINK_USART_SR_IDLE     (1UL << 4)
#define LINK_USART_SR_ORE      (1UL << 3)

/* 接收缓冲：DMA 普通模式收 LINK_PKT_BYTES 字节后自动停止，
 * 主循环处理完再重新武装，DMA 不会在读取期间覆盖它。 */
static uint8_t  s_rx[LINK_PKT_BYTES];

/* 一行像素：最大 160 像素 × 2 字节（高字节在前） */
static uint8_t  s_row[160 * 2];

/* 输出→源列的映射表，160×120 原生 1:1 */
static uint8_t  s_map160[160];
static uint8_t  s_map120[120];

/* 包就绪标志 / 本包字节数（IDLE 中断里填） */
static volatile uint8_t s_pkt_ready;    /* 1 = IDLE 已到，主循环可处理 */
static volatile uint16_t s_pkt_len;     /* 本次实际收到字节数 */

/* 计数 */
static uint16_t n_ok, n_timeout, n_magic, n_xor, n_row;
static uint16_t n_frame;

/* 无信号检测 */
#define NO_SIGNAL_LIMIT   8u
static uint16_t s_no_signal_ticks;
static uint8_t  s_warn_on;

/* =========================================================================== */
/* 初始化 */
/* =========================================================================== */
static void relay_init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin   = RELAY_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RELAY_PORT, &gpio);
    RELAY_OFF();                       /* 上电默认断开 */
}

static void link_uart_init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    DMA_InitTypeDef   dma;
    NVIC_InitTypeDef  nvic;

    /* 时钟：GPIOA(APB2 bit2) USART1(APB2 bit14) DMA1(AHB bit0) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* PA9=TX 复用推挽，PA10=RX 浮空输入 */
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    /* USART1 4.5Mbps 8N1。72MHz/4.5Mbps -> USARTDIV=16.0 -> BRR=0x100 */
    uart.USART_BaudRate            = LINK_UART_BAUD;
    uart.USART_WordLength          = USART_WordLength_8b;
    uart.USART_StopBits            = USART_StopBits_1;
    uart.USART_Parity              = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &uart);

    /* DMA1_Channel5 <- USART1_DR，普通模式：收满 LINK_PKT_BYTES 即停，
     * 主循环处理完重新武装。这样 DMA 不会在读取期间覆盖缓冲。 */
    DMA_DeInit(DMA1_Channel5);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    dma.DMA_MemoryBaseAddr     = (uint32_t)s_rx;
    dma.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize         = LINK_PKT_BYTES;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode               = DMA_Mode_Normal;
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel5, &dma);
    DMA_Cmd(DMA1_Channel5, ENABLE);

    /* 使能 USART1 的 RXNE 由 DMA 触发 */
    USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE);

    /* IDLE 中断：一包字节流结束的判据 */
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE);
    USART_Cmd(USART1, ENABLE);

    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

/* USART1 IDLE 中断：清 IDLE 标志，记录本包收到的字节数。
 * 普通模式下 DMA 收满会自动停，这里只需告诉主循环「可以取了」。 */
void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_IDLE) != RESET) {
        /* 读 SR 再读 DR 清 IDLE */
        (void)USART1->SR;
        (void)USART1->DR;

        /* 已收字节数 = 总长 - 剩余计数 */
        uint16_t remain = DMA_GetCurrDataCounter(DMA1_Channel5);
        uint16_t got = (uint16_t)(LINK_PKT_BYTES - remain);
        if (got > 0) {
            s_pkt_len = got;
            s_pkt_ready = 1;
        }
        /* 停 DMA，等主循环处理完再武装下一包 */
        DMA_Cmd(DMA1_Channel5, DISABLE);
    }
}

/* =========================================================================== */
/* 显示辅助（照搬参考工程） */
/* =========================================================================== */
static void expand_row(const uint8_t *src, const uint8_t *map, uint16_t dst_w)
{
    uint16_t x;
    for (x = 0; x < dst_w; x++) {
        uint16_t c = s_palette[src[map[x]]];
        s_row[x * 2]     = (uint8_t)(c >> 8);
        s_row[x * 2 + 1] = (uint8_t)(c & 0xFF);
    }
}

static void draw_glyph24(uint16_t x, uint16_t y, const uint8_t *g,
                         uint16_t fg, uint16_t bg)
{
    uint8_t rb[24 * 2];
    uint8_t r, c;
    for (r = 0; r < 24; r++) {
        const uint8_t *m = g + (uint16_t)r * 3;
        for (c = 0; c < 24; c++) {
            uint16_t col = ((m[c >> 3] >> (7 - (c & 7))) & 1) ? fg : bg;
            rb[c * 2]     = (uint8_t)(col >> 8);
            rb[c * 2 + 1] = (uint8_t)(col & 0xFF);
        }
        LCD_DrawRGB565Row(x, (uint16_t)(y + r), 24, rb);
    }
}

static void show_mode(uint16_t top_h)
{
    uint16_t y, x0;
    LCD_FillArea(0, 0, LCD_WIDTH, top_h, BLACK);
    if (top_h < 26) return;
    y  = (uint16_t)((top_h - 24) / 2);
    x0 = (uint16_t)((LCD_WIDTH - 48) / 2);
    draw_glyph24(x0,      y, s_mode_glyphs[MG_TIE],  WHITE, BLACK);
    draw_glyph24(x0 + 24, y, s_mode_glyphs[MG_HONG], WHITE, BLACK);
}

static void draw_glyph_line(uint16_t y, const uint8_t *idx, uint8_t n)
{
    uint8_t i;
    uint16_t x = (uint16_t)((LCD_WIDTH - (uint16_t)n * MG_W) / 2);
    for (i = 0; i < n; i++) {
        draw_glyph24((uint16_t)(x + (uint16_t)i * MG_W), y,
                     s_mode_glyphs[idx[i]], WHITE, BLACK);
    }
}

static void show_no_signal(void)
{
    static const uint8_t line1[] = {
        MG_WEI, MG_LIAN, MG_JIE, MG_RE, MG_CHENG,
        MG_XIANG, MG_SHE, MG_XIANG, MG_TOU
    };
    static const uint8_t line2[] = { MG_WU, MG_SHU, MG_RU };
    LCD_Fill(BLACK);
    draw_glyph_line(128, line1, (uint8_t)(sizeof(line1) / sizeof(line1[0])));
    draw_glyph_line(168, line2, (uint8_t)(sizeof(line2) / sizeof(line2[0])));
}

static void no_signal_bump(void)
{
    if (s_no_signal_ticks < NO_SIGNAL_LIMIT) s_no_signal_ticks++;
    if (s_no_signal_ticks == NO_SIGNAL_LIMIT && !s_warn_on) {
        s_warn_on = 1;
        show_no_signal();
    }
}

/* =========================================================================== */
/* 命令帧处理：5A A5 CMD 00 00 00 XOR（7 字节），回 ACK */
/* =========================================================================== */
static void send_ack(uint8_t cmd, uint8_t result)
{
    uint8_t ack[LINK_CMD_BYTES];
    ack[0] = LINK_MAGIC1;          /* ACK 用正向 magic A5 5A */
    ack[1] = LINK_MAGIC2;
    ack[2] = LINK_RSP_ACK;
    ack[3] = cmd;
    ack[4] = result;
    ack[5] = 0;
    uint8_t xr = 0;
    for (int i = 0; i < 6; i++) xr ^= ack[i];
    ack[6] = xr;

    for (int i = 0; i < LINK_CMD_BYTES; i++) {
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) { }
        USART_SendData(USART1, ack[i]);
    }
}

static void handle_cmd(void)
{
    uint8_t cmd, chk = 0;
    if (s_pkt_len != LINK_CMD_BYTES) return;
    if (s_rx[0] != LINK_CMD_MAGIC1 || s_rx[1] != LINK_CMD_MAGIC2) return;
    for (int i = 0; i < LINK_CMD_BYTES; i++) chk ^= s_rx[i];
    if (chk != 0) return;

    cmd = s_rx[2];
    switch (cmd) {
    case LINK_CMD_RELAY_ON:
        RELAY_ON();
        send_ack(cmd, LINK_RESULT_OK);
        break;
    case LINK_CMD_RELAY_OFF:
        RELAY_OFF();
        send_ack(cmd, LINK_RESULT_OK);
        break;
    case LINK_CMD_GET_STATUS:
        send_ack(cmd, LINK_RESULT_OK);
        break;
    default:
        send_ack(cmd, LINK_RESULT_FAIL);
        break;
    }
}

/* 整包异或应为 0 */
static uint8_t pkt_xor_ok(void)
{
    uint32_t i;
    uint8_t x = 0;
    for (i = 0; i < LINK_PKT_BYTES; i++) x ^= s_rx[i];
    return (x == 0);
}

/* 重新武装 DMA 收下一包 */
static void rx_rearm(void)
{
    DMA_Cmd(DMA1_Channel5, DISABLE);
    DMA_SetCurrDataCounter(DMA1_Channel5, LINK_PKT_BYTES);
    DMA_Cmd(DMA1_Channel5, ENABLE);
}

/* =========================================================================== */
int main(void)
{
    uint8_t started = 0;
    static uint8_t last_dir = 0;
    uint16_t i;

    delay_init();
    LCD_Init();
    LCD_Fill(BLACK);

    relay_init();
    link_uart_init();

    /* 1:1 映射表 */
    for (i = 0; i < 160; i++) s_map160[i] = (uint8_t)i;
    for (i = 0; i < 120; i++) s_map120[i] = (uint8_t)i;

    show_mode(LINK_DISP_Y0);
    LCD_ShowString(2, 300, "waiting ESP32...", WHITE, BLACK, 1);

    while (1)
    {
        uint8_t row, dir;
        uint16_t rows, dst_w, disp_h, ox, oy, top_h, y, y0, y1;
        const uint8_t *map;
        bool rot;

        if (!s_pkt_ready) {
            /* 还没有完整包：累计无信号 */
            static uint16_t idle_cnt;
            if (++idle_cnt > 2000) { idle_cnt = 0; n_timeout++; no_signal_bump(); }
            continue;
        }
        s_pkt_ready = 0;

        /* 命令帧（5A A5，7字节）先处理；处理完必定重武装 */
        if (s_pkt_len == LINK_CMD_BYTES &&
            s_rx[0] == LINK_CMD_MAGIC1 && s_rx[1] == LINK_CMD_MAGIC2) {
            handle_cmd();
            rx_rearm();
            continue;
        }

        /* 图像包必须是 166B + magic A5 5A */
        if (s_pkt_len != LINK_PKT_BYTES) { n_timeout++; no_signal_bump(); rx_rearm(); continue; }
        if (s_rx[0] != LINK_MAGIC1 || s_rx[1] != LINK_MAGIC2) { n_magic++; no_signal_bump(); rx_rearm(); continue; }
        if (!pkt_xor_ok()) { n_xor++; no_signal_bump(); rx_rearm(); continue; }

        dir = s_rx[4];
        if (dir >= LINK_DIR_COUNT) dir = LINK_DIR_0;
        rot    = (dir == LINK_DIR_90 || dir == LINK_DIR_270);
        rows   = rot ? LINK_PIX_W : LINK_PIX_H;
        dst_w  = rot ? 120 : 160;
        ox     = rot ? LINK_DISP_X1 : LINK_DISP_X0;
        oy     = rot ? LINK_DISP_Y1 : LINK_DISP_Y0;
        disp_h = rot ? 160 : LINK_DISP_H;
        top_h  = oy;
        map    = rot ? s_map120 : s_map160;

        if (dir != last_dir) {
            last_dir = dir;
            LCD_Fill(BLACK);
            show_mode(top_h);
            if (!started) LCD_ShowString(2, 300, "waiting ESP32...", WHITE, BLACK, 1);
        }

        row = s_rx[3];
        if (row >= rows) { n_row++; no_signal_bump(); rx_rearm(); continue; }

        if (s_warn_on) {
            s_warn_on = 0;
            last_dir = 0xFF;
            LCD_Fill(BLACK);
        }
        s_no_signal_ticks = 0;

        if (n_ok < 0xFFFF) n_ok++;

        if (!started) {
            started = 1;
            LCD_FillArea(0, 288, LCD_WIDTH, LCD_HEIGHT - 288, BLACK);
        }

        expand_row(s_rx + LINK_HDR_BYTES, map, dst_w);

        y0 = (uint16_t)(((uint32_t)row * disp_h) / rows);
        y1 = (uint16_t)((((uint32_t)row + 1u) * disp_h) / rows);
        if (y1 <= y0) y1 = (uint16_t)(y0 + 1u);
        for (y = y0; y < y1 && (uint16_t)(oy + y) < LCD_HEIGHT; y++) {
            LCD_DrawRGB565Row(ox, (uint16_t)(oy + y), dst_w, s_row);
        }

        if (row == rows - 1) {
            if (n_frame < 0xFFFF) n_frame++;
        }

        /* 本包已用完，武装下一包 */
        rx_rearm();
    }
}
