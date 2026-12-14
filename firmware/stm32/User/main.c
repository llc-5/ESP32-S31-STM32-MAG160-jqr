/* ============================================================================
 * STM32F103C8T6 接收端 —— MAG160 热成像 160×120 伪彩图 + 继电器控制
 *
 * 数据来源：ESP32-S31 经 UART1 逐行送来 8bit 调色板索引。
 *   一包 166 字节 = 6 字节头 + 160 字节索引，120 行一帧，4.5Mbps。
 *   协议见 link_uart.h（与 ESP32 端逐字一致）。
 *
 * 本端职责：
 *   1. USART1(PA10=RX/PA9=TX) 4.5Mbps + DMA1_Channel5 循环接收
 *      总线连续不断流，靠 magic 扫描同步切包（不用 IDLE）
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
#include <stdio.h>

#include "stm32f10x.h"
#include "delay.h"
#include "ili9341.h"
#include "link_uart.h"
#include "link_cmd.h"
#include "mode_glyphs.h"
#include "palette_table.h"

/* ---- 继电器（PB5，低电平吸合）---- */
#define RELAY_PORT        GPIOB
#define RELAY_PIN         GPIO_Pin_5
#define RELAY_ON()        GPIO_ResetBits(RELAY_PORT, RELAY_PIN)
#define RELAY_OFF()       GPIO_SetBits(RELAY_PORT, RELAY_PIN)

/* ---- 电机（两片 TB6612，四路，TIM4 CH1~CH4 PWM 调速）----
 * 引脚按开发板排针图（LCKFB-DKX-STM32F103C8T6，U2）分配：
 *   板1（TB1）四输入：PA11 / PA12 / PA15 / PB3   （排针 8~11 脚，连成一片）
 *        PWMA = PB6 (TIM4_CH1)  → 电机 M1      （排针 14 脚，图上标 TB1）
 *        PWMB = PB7 (TIM4_CH2)  → 电机 M2      （排针 15 脚，图上标 TB1）
 *   板2（TB2）四输入：PB12 / PB13 / PB14 / PB15  （排针 1~4 脚，图上标 TB2）
 *        PWMA = PB8 (TIM4_CH3)  → 电机 M3      （排针 16 脚，图上标 TB2）
 *        PWMB = PB9 (TIM4_CH4)  → 电机 M4      （排针 17 脚，图上标 TB2）
 *
 * 屏幕脚没动：PA0=RES PA1=CS PA2=DC PA4=LED PA5=SCK PA7=MOSI（排针 25~32）
 * 串口也没动：PA9/PA10=USART1 图像链路（排针 6/7 脚）
 *               PB10/PB11=USART3 命令链路（排针 35/36 脚）
 * 继电器 PB5（排针 13 脚）不动。
 *
 * PA15=JTDI、PB3=JTDO 默认被 JTAG 占着，motor_init() 里把 SWJ 配成
 * “关 JTAG、留 SWD”，这两个脚才当普通 IO 用。ST-Link 走 SWD，烧录不受影响。
 * PA11/PA12 是 USB 的 D-/D+，本项目不用 STM32 的 USB，不影响烧录；
 * 别再同时插 STM32 的 USB 口（插上会干扰这两根方向线）。
 *
 * 两板 STBY 直接接 3.3V（图上原写 PB11，那是 USART3_RX）；
 * 若要软件控 STBY，可改接空出来的 PB4，并把 MOTOR_STBY_EN 打开。
 *
 * 左右归属：默认 板1 = 左侧两轮，板2 = 右侧两轮（原地左转 = 板1 反转 + 板2 正转）。
 *   若你的车是板1 前轮、板2 后轮（前后差速转向），把 MOTOR_SIDE_BY_BOARD 改成 0，
 *   转向就按“两板 A 通道为左、B 通道为右”来算。
 *
 * PWM：72MHz / 3600 = 20kHz，ARR=3599，PSC=0，占空比 0~100%。
 */
#define MOTOR_PWM_PERIOD   3600
#define MOTOR_STBY_EN      0        /* 1 = 用 PA15 软控两板 STBY；0 = STBY 硬件接 3.3V */
#define MOTOR_SIDE_BY_BOARD 1       /* 1 = 板1左/板2右；0 = 板1前/板2后 */


static uint8_t s_motor_state;             /* 0 停 1 前进 2 后退 3 左转 4 右转 */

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

/* 一行像素：最大 160 像素 × 2 字节（高字节在前） */
static uint8_t  s_row[160 * 2];

/* 输出→源列的映射表，160×120 原生 1:1 */
static uint8_t  s_map160[160];
static uint8_t  s_map120[120];

/* ---- 环形接收缓冲 ----
 * ESP32 侧 uart_write_bytes 只是塞进 TX 环形缓冲就返回，不等待总线发完，
 * 所以 UART 总线实际上连续不断流。STM32 不能靠 IDLE 切包（包间没有空闲），
 * 必须用循环 DMA + 环形缓冲 + magic 扫描重新同步。
 * 1024B ≈ 6 包，足以吸收抖动；主循环处理速度约 3 倍于接收速度。 */
#define RX_RING_SIZE      4096     /* 方案2：1024 -> 4096。3Mbps 下 1024 只有 2.7ms 余量，
                                    * 4096 给到 ~11ms，够主循环批量消费不丢字节。必须 2 的幂 */
static uint8_t  s_ring[RX_RING_SIZE];
static uint16_t s_rd;                    /* 主循环读指针 */

/* 扫描状态机：区分图像包（A5 5A）与命令帧（5A A5） */
#define ST_IDLE           0
#define ST_IMG_MAGIC2     1
#define ST_IMG_COLLECT    2
#define ST_CMD_MAGIC2     3
#define ST_CMD_COLLECT    4
static uint8_t  s_st;
static uint8_t  s_pkt[LINK_PKT_BYTES_MAX];  /* 正在拼的包（最大 166） */
static uint8_t  s_cmd[LINK_CMD_BYTES];      /* 正在拼的命令帧 */
static uint16_t s_cnt;
/* 当前图像包应有长度（按 dir 定，见 LINK_PKT_LEN）。
 * ⚠ 必须有初值！初值 0 会让 ST_IMG_COLLECT 里的 `s_cnt >= s_img_len` 在收满 3 个字节时
 * 就判「包完整」，状态机永远走不到 s_cnt==5（真正按 dir 定包长的那一步），
 * 于是 row/dir 永远是 0、行数据是陈旧 0、查表全黑 —— 屏上看不出任何图，
 * 但 PKTOK/OKROW 却在涨。默认按最大包长 166 起，收到第 5 字节后立刻按 dir 改。 */
static uint16_t s_img_len = LINK_PKT_BYTES;

/* 计数 */
static uint16_t n_ok, n_timeout, n_xor, n_row;
static uint16_t n_frame;
/* 32 位计数 + 最后一包的包头快照：用于把「收到的是什么」直接显示到屏上 */
static uint32_t n_ok_cnt, n_frame_cnt;
static uint8_t  s_last_hdr[LINK_HDR_BYTES];
static uint8_t  s_row_max;       /* 收到过的最大行号：159/119 说明整帧能凑齐，157/117 说明尾部丢了 */
static uint16_t n_dir_chg;       /* 方向切换次数：>2 说明对端 dir 在乱跳（每切一次整屏要重填 68ms） */

/* ---- 诊断统计（屏幕显示，用于定位"到底收没收到数据"）----
 * RX bytes  > 0 说明物理层通了（波特率/接线大致正确），问题在协议同步；
 * RX bytes == 0 说明一个字节都没收到，是接线、共地或波特率问题。 */
static uint32_t s_bytes_total;   /* 从环形缓冲读出的总字节数 */
static uint32_t s_magic_ok;      /* 命中 A5 5A 的次数 */
static uint16_t s_xor_bad;       /* 整包异或校验失败次数 */
static uint32_t s_pkt_ok;        /* 校验通过的包数 */
static uint16_t s_ore_cnt;       /* USART 溢出次数 */

/* 无信号检测 */
#define NO_SIGNAL_LIMIT   8u
static uint16_t s_no_signal_ticks;
static uint8_t  s_warn_on;

/* ===========================================================================
 * 独立命令链路（USART3: PB10=TX / PB11=RX，115200 8N1）
 *
 * 为什么单独一条线：图像流是连续的 166 字节包，命令帧插进去时 STM32 正处在
 * 「收集 166 字节」状态，会把命令当成像素数据吞掉 —— 表现为命令不执行
 * （继电器 IN 一直高电平）、该图像包作废（画面抖一下）。物理隔离后互不干扰。
 * ========================================================================== */
static uint8_t  s_cbuf[CMD_FRAME_BYTES];      /* 中断里拼帧 */
static uint8_t  s_cframe[CMD_FRAME_BYTES];    /* 收满后交付主循环 */
static volatile uint8_t s_ccnt;
static volatile uint8_t s_cframe_ready;
static uint8_t  s_relay_state;                /* 0=断开 1=闭合 */

void USART3_IRQHandler(void)
{
    uint8_t b;

    if (USART_GetITStatus(USART3, USART_IT_RXNE) == RESET) return;
    b = (uint8_t)USART_ReceiveData(USART3);

    if (s_ccnt == 0) {
        if (b == CMD_MAGIC1) s_cbuf[s_ccnt++] = b;
    } else if (s_ccnt == 1) {
        if (b == CMD_MAGIC2) s_cbuf[s_ccnt++] = b;
        else if (b != CMD_MAGIC1) s_ccnt = 0;
    } else {
        s_cbuf[s_ccnt++] = b;
        if (s_ccnt >= CMD_FRAME_BYTES) {
            uint8_t i;
            for (i = 0; i < CMD_FRAME_BYTES; i++) s_cframe[i] = s_cbuf[i];
            s_cframe_ready = 1;
            s_ccnt = 0;
        }
    }
}

/* =========================================================================== */
/* 初始化 */
/* =========================================================================== */
static void cmd_uart_init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* PB10 = USART3_TX 复用推挽 */
    gpio.GPIO_Pin   = GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* PB11 = USART3_RX 浮空输入 */
    gpio.GPIO_Pin  = GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio);

    uart.USART_BaudRate            = CMD_BAUD;
    uart.USART_WordLength          = USART_WordLength_8b;
    uart.USART_StopBits            = USART_StopBits_1;
    uart.USART_Parity              = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &uart);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART3, ENABLE);

    nvic.NVIC_IRQChannel                   = USART3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 0;   /* 命令优先级最高，保证及时响应 */
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
}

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

/* 四个轮子的接线表：p1=IN1, p2=IN2, ch=TIM4 通道 */
typedef struct {
    GPIO_TypeDef *p1port; uint16_t p1pin;
    GPIO_TypeDef *p2port; uint16_t p2pin;
    uint8_t ch;
} motor_wire_t;

static const motor_wire_t MOTORS[4] = {
    { GPIOA, GPIO_Pin_11, GPIOA, GPIO_Pin_12, 1 },   /* 板1 AIN1/AIN2 = PA11/PA12 */
    { GPIOA, GPIO_Pin_15, GPIOB, GPIO_Pin_3,  2 },   /* 板1 BIN1/BIN2 = PA15/PB3  */
    { GPIOB, GPIO_Pin_12, GPIOB, GPIO_Pin_13, 3 },   /* 板2 AIN1/AIN2 = PB12/PB13 */
    { GPIOB, GPIO_Pin_14, GPIOB, GPIO_Pin_15, 4 },   /* 板2 BIN1/BIN2 = PB14/PB15 */
};

#if MOTOR_SIDE_BY_BOARD
static const uint8_t LEFT_IDX[2]  = { 0, 1 };        /* 板1 两轮 = 左 */
static const uint8_t RIGHT_IDX[2] = { 2, 3 };        /* 板2 两轮 = 右 */
#else
static const uint8_t LEFT_IDX[2]  = { 0, 2 };        /* 两板的 A 通道 = 左 */
static const uint8_t RIGHT_IDX[2] = { 1, 3 };        /* 两板的 B 通道 = 右 */
#endif

/* 单个电机方向：dir>0 正转，dir<0 反转，0 停止（IN1=IN2=0，滑行） */
static void motor_dir(int i, int dir)
{
    const motor_wire_t *m = &MOTORS[i];
    if (dir > 0) {
        GPIO_SetBits(m->p1port, m->p1pin);   GPIO_ResetBits(m->p2port, m->p2pin);
    } else if (dir < 0) {
        GPIO_ResetBits(m->p1port, m->p1pin); GPIO_SetBits(m->p2port, m->p2pin);
    } else {
        GPIO_ResetBits(m->p1port, m->p1pin); GPIO_ResetBits(m->p2port, m->p2pin);
    }
}

/* 四路占空比统一设置：0~100（>100 当 100） */
static void motor_duty(uint8_t duty)
{
    uint16_t ccr;
    if (duty > 100) duty = 100;
    ccr = (uint16_t)((uint32_t)duty * MOTOR_PWM_PERIOD / 100);
    TIM_SetCompare1(TIM4, ccr);      /* PB6 板1 A */
    TIM_SetCompare2(TIM4, ccr);      /* PB7 板1 B */
    TIM_SetCompare3(TIM4, ccr);      /* PB8 板2 A */
    TIM_SetCompare4(TIM4, ccr);      /* PB9 板2 B */
}

static void motor_init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;
    int i;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    /* PB3 默认是 JTAG 的 JTDO，要当普通 IO 必须先关 JTAG。
     * 只关 JTAG，SWD(PA13/PA14) 保留 —— ST-Link 烧录/调试照常。 */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    /* 8 个方向脚：推挽输出 */
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    for (i = 0; i < 4; i++) {
        gpio.GPIO_Pin = MOTORS[i].p1pin;
        GPIO_Init(MOTORS[i].p1port, &gpio);
        gpio.GPIO_Pin = MOTORS[i].p2pin;
        GPIO_Init(MOTORS[i].p2port, &gpio);
    }

#if MOTOR_STBY_EN
    /* 可选：PB4 软控两板 STBY（默认不启用，STBY 直接接 3.3V）
     * 注意 PB4 在关 JTAG 后才变普通 IO，本函数上面已经做了 SWJ 配置 */
    gpio.GPIO_Pin = GPIO_Pin_4;
    GPIO_Init(GPIOB, &gpio);
    GPIO_SetBits(GPIOB, GPIO_Pin_4);
#endif

    /* 4 路 PWM 脚：PB6~PB9 复用推挽 */
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Pin  = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_Init(GPIOB, &gpio);

    /* TIM4：72MHz / 3600 = 20kHz */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = MOTOR_PWM_PERIOD - 1;
    tb.TIM_Prescaler         = 0;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM4, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;              /* 上电 0%，电机不转 */
    TIM_OC1Init(TIM4, &oc);
    TIM_OC2Init(TIM4, &oc);
    TIM_OC3Init(TIM4, &oc);
    TIM_OC4Init(TIM4, &oc);
    TIM_OC1PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM4, ENABLE);
    TIM_Cmd(TIM4, ENABLE);

    /* 上电先停：四路方向全低 + 占空比 0，避免上电冲一下 */
    motor_duty(0);
    for (i = 0; i < 4; i++) motor_dir(i, 0);
    s_motor_state = 0;
}

/* 按命令码驱动四轮；speed 0~100（0 视为全速）；返回 1 成功 */
static int motor_apply(uint8_t cmd, uint8_t speed)
{
    uint8_t duty = (speed == 0 || speed > 100) ? 100 : speed;
    int k;

    switch (cmd) {
    case CMD_MOTOR_FWD:
        for (k = 0; k < 4; k++) motor_dir(k, 1);
        motor_duty(duty); s_motor_state = 1; return 1;
    case CMD_MOTOR_BACK:
        for (k = 0; k < 4; k++) motor_dir(k, -1);
        motor_duty(duty); s_motor_state = 2; return 1;
    case CMD_MOTOR_LEFT:
        for (k = 0; k < 2; k++) motor_dir(LEFT_IDX[k], -1);    /* 左侧反转 */
        for (k = 0; k < 2; k++) motor_dir(RIGHT_IDX[k], 1);    /* 右侧正转 */
        motor_duty(duty); s_motor_state = 3; return 1;
    case CMD_MOTOR_RIGHT:
        for (k = 0; k < 2; k++) motor_dir(LEFT_IDX[k], 1);
        for (k = 0; k < 2; k++) motor_dir(RIGHT_IDX[k], -1);
        motor_duty(duty); s_motor_state = 4; return 1;
    case CMD_MOTOR_STOP:
        motor_duty(0);
        for (k = 0; k < 4; k++) motor_dir(k, 0);
        s_motor_state = 0; return 1;
    default:
        return 0;
    }
}

static void link_uart_init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    DMA_InitTypeDef   dma;

    /* 时钟：GPIOA(APB2 bit2) USART1(APB2 bit14) DMA1(AHB bit0) */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* PA9=TX 复用推挽，PA10=RX。3Mbps 下 RX 用上拉输入而不是浮空：
     * 浮空输入在长杜邦线 + 面包板上极易被邻近跳线串扰，一个字节出错整包异或就废。
     * 上拉不会改变 3.3V 逻辑电平，只是把悬空时的电平钉在高位。 */
    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    /* USART1 = 3.000 Mbps 8N1（LINK_UART_BAUD）。
     * 72MHz/(16×3.0M) = 1.5 → 尾数 1 / 小数 8 → BRR = 0x18，实际 3.000000 Mbps，误差 0%。
     * （书里那个 0x100 是 4.5Mbps 的算例：72/(16×4.5)=1.0 → BRR=0x100，别照抄） */
    uart.USART_BaudRate            = LINK_UART_BAUD;
    uart.USART_WordLength          = USART_WordLength_8b;
    uart.USART_StopBits            = USART_StopBits_1;
    uart.USART_Parity              = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &uart);

    /* DMA1_Channel5 <- USART1_DR，循环模式 + RX_RING_SIZE(4096) 环形缓冲。
     * 总线连续不断流，必须一直收；主循环按 magic 扫描切包。 */
    DMA_DeInit(DMA1_Channel5);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    dma.DMA_MemoryBaseAddr     = (uint32_t)s_ring;
    dma.DMA_DIR                = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize         = RX_RING_SIZE;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel5, &dma);
    DMA_Cmd(DMA1_Channel5, ENABLE);

    /* 使能 USART1 的 RXNE 由 DMA 触发 */
    USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE);

    /* 不开 IDLE 中断：总线不间断，IDLE 不出现；分包完全靠主循环扫 magic。 */
    USART_Cmd(USART1, ENABLE);
}

/* ===========================================================================
 * 环形缓冲读取：取当前 DMA 写指针，返回「还没读的字节数」
 * =========================================================================== */
static uint16_t rx_pending(void)
{
    uint16_t wr = (uint16_t)(RX_RING_SIZE - DMA_GetCurrDataCounter(DMA1_Channel5));
    wr &= (RX_RING_SIZE - 1);
    return (uint16_t)((wr - s_rd) & (RX_RING_SIZE - 1));
}

/* 从环形缓冲取一个字节（调用前需保证 rx_pending()>0） */
static uint8_t rx_pop(void)
{
    uint8_t b = s_ring[s_rd];
    s_rd = (uint16_t)((s_rd + 1) & (RX_RING_SIZE - 1));
    return b;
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

/* 诊断面板：把这些数字显示出来，一眼能判断问题在哪一层
 *   RX=0        → 一个字节都没收到：接线 / 共地 / 波特率
 *   RX>0 但 PKT=0 → 数据在进但包不合法：同步或校验问题
 *   ORE>0       → USART 溢出，读取跟不上
 */
static void show_diag(void)
{
    char b[48];
    uint16_t y = 194;

    LCD_FillArea(0, 190, LCD_WIDTH, LCD_HEIGHT - 190, BLACK);

    LCD_ShowString(4, y, "-- UART DIAG --", WHITE, BLACK, 1); y += 12;

    sprintf(b, "RX   : %lu", (unsigned long)s_bytes_total);
    LCD_ShowString(4, y, b, s_bytes_total ? GREEN : RED, BLACK, 1); y += 12;

    sprintf(b, "MAGIC: %lu", (unsigned long)s_magic_ok);
    LCD_ShowString(4, y, b, WHITE, BLACK, 1); y += 12;

    sprintf(b, "XORB : %u  PKTOK:%lu", s_xor_bad, (unsigned long)s_pkt_ok);
    LCD_ShowString(4, y, b, s_xor_bad ? RED : (s_pkt_ok ? GREEN : WHITE), BLACK, 1); y += 12;

    /* 关键行：校验通过的包里，行号合法的有几个、成帧几个 */
    sprintf(b, "OKROW: %lu  FRAME:%lu", (unsigned long)n_ok_cnt, (unsigned long)n_frame_cnt);
    LCD_ShowString(4, y, b, n_ok_cnt ? GREEN : RED, BLACK, 1); y += 12;

    sprintf(b, "HDR: %02X %02X %02X %02X %02X %02X",
            s_last_hdr[0], s_last_hdr[1], s_last_hdr[2],
            s_last_hdr[3], s_last_hdr[4], s_last_hdr[5]);
    LCD_ShowString(4, y, b, WHITE, BLACK, 1); y += 12;

    /* 最后一包的 dir / row / 该 dir 应有的行数 + 见过的最大行号（MX 与 R 差 1 就说明尾部包在丢） */
    sprintf(b, "D:%u R:%u/%u MX:%u", (unsigned)s_last_hdr[4], (unsigned)s_last_hdr[3],
            (unsigned)((s_last_hdr[4] == LINK_DIR_90 || s_last_hdr[4] == LINK_DIR_270)
                       ? LINK_PIX_W : LINK_PIX_H),
            (unsigned)s_row_max);
    LCD_ShowString(4, y, b, WHITE, BLACK, 1); y += 12;

    sprintf(b, "ORE:%u NR:%u DC:%u", s_ore_cnt, (unsigned)n_row, (unsigned)n_dir_chg);
    LCD_ShowString(4, y, b, (s_ore_cnt || n_row) ? RED : WHITE, BLACK, 1); y += 12;

    sprintf(b, "RLY:%u M:%u", s_relay_state, s_motor_state);
    LCD_ShowString(4, y, b, WHITE, BLACK, 1);
}

static void no_signal_bump(void)
{
    if (s_no_signal_ticks < 0xFFFF) s_no_signal_ticks++;

    /* 第一次达到阈值：清屏并给出中文提示 + 诊断 */
    if (s_no_signal_ticks == NO_SIGNAL_LIMIT && !s_warn_on) {
        s_warn_on = 1;
        LCD_Fill(BLACK);
        show_no_signal();
        show_diag();
        return;
    }
    /* 之后每累计 4 次刷新一次诊断，让计数持续更新（能看出是否在变化） */
    if (s_warn_on && (s_no_signal_ticks % 4) == 0) {
        show_diag();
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

/* ===========================================================================
 * 独立命令链路：ACK 发送 + 命令执行（走 USART3，与图像流无关）
 * ========================================================================== */
static void cmd_send_ack(uint8_t cmd, uint8_t result)
{
    uint8_t f[CMD_FRAME_BYTES];
    int i;

    f[0] = CMD_MAGIC1;
    f[1] = CMD_MAGIC2;
    f[2] = CMD_RSP_ACK;
    f[3] = cmd;
    f[4] = result;
    f[5] = 0;
    f[6] = (uint8_t)(CMD_MAGIC1 ^ CMD_MAGIC2 ^ CMD_RSP_ACK ^ cmd ^ result);

    for (i = 0; i < (int)CMD_FRAME_BYTES; i++) {
        while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET) { }
        USART_SendData(USART3, f[i]);
    }
    while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET) { }  /* 等最后一字节发完 */
}

static void cmd_handle(const uint8_t *f)
{
    uint8_t chk = 0, cmd, result;
    int i;

    for (i = 0; i < (int)CMD_FRAME_BYTES; i++) chk ^= f[i];
    if (chk != 0) return;                 /* 校验失败直接丢，不回 ACK */

    cmd = f[2];
    result = CMD_RESULT_FAIL;

    switch (cmd) {
    case CMD_RELAY_ON:
        RELAY_ON();                       /* PB5 拉低，继电器吸合 */
        s_relay_state = 1;
        result = CMD_RESULT_OK;
        break;
    case CMD_RELAY_OFF:
        RELAY_OFF();                      /* PB5 拉高，继电器断开 */
        s_relay_state = 0;
        result = CMD_RESULT_OK;
        break;
    case CMD_GET_STATUS:
        result = CMD_RESULT_OK;
        break;
    case CMD_MOTOR_FWD:
    case CMD_MOTOR_BACK:
    case CMD_MOTOR_LEFT:
    case CMD_MOTOR_RIGHT:
    case CMD_MOTOR_STOP:
        result = motor_apply(cmd, f[3]) ? CMD_RESULT_OK : CMD_RESULT_FAIL;
        break;
    default:
        break;
    }
    cmd_send_ack(cmd, result);
}

/* 主循环调用：取走完整命令帧并处理（先拷贝，避免中断覆盖） */
static void cmd_poll(void)
{
    uint8_t f[CMD_FRAME_BYTES];
    int i;

    if (!s_cframe_ready) return;
    for (i = 0; i < (int)CMD_FRAME_BYTES; i++) f[i] = s_cframe[i];
    s_cframe_ready = 0;
    cmd_handle(f);
}

static void handle_cmd(void)
{
    uint8_t cmd, chk = 0;
    for (int i = 0; i < LINK_CMD_BYTES; i++) chk ^= s_cmd[i];
    if (chk != 0) return;

    cmd = s_cmd[2];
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
static uint8_t pkt_xor_ok(uint16_t len)
{
    uint32_t i;
    uint8_t x = 0;
    for (i = 0; i < len; i++) x ^= s_pkt[i];
    return (x == 0);
}

/* 显示状态（跨包保持） */
static uint8_t s_started;
static uint8_t s_last_dir;

/* ===========================================================================
 * 处理一个已通过异或校验的完整图像包：查表 + 按行写屏
 * =========================================================================== */
static void img_packet(void)
{
    uint8_t row, dir;
    uint16_t rows, dst_w, disp_h, ox, oy, top_h, y, y0, y1;
    const uint8_t *map;
    bool rot;

    dir = s_pkt[4];

    /* 把最后一包的包头留一份，供诊断行显示（不管包是否合法都记） */
    s_last_hdr[0] = s_pkt[0]; s_last_hdr[1] = s_pkt[1]; s_last_hdr[2] = s_pkt[2];
    s_last_hdr[3] = s_pkt[3]; s_last_hdr[4] = s_pkt[4]; s_last_hdr[5] = s_pkt[5];

    if (dir >= LINK_DIR_COUNT) dir = LINK_DIR_0;
    rot    = (dir == LINK_DIR_90 || dir == LINK_DIR_270);
    rows   = rot ? LINK_PIX_W : LINK_PIX_H;
    dst_w  = rot ? 120 : 160;
    ox     = rot ? LINK_DISP_X1 : LINK_DISP_X0;
    oy     = rot ? LINK_DISP_Y1 : LINK_DISP_Y0;
    disp_h = rot ? 160 : LINK_DISP_H;
    top_h  = oy;
    map    = rot ? s_map120 : s_map160;

    if (dir != s_last_dir) {
        s_last_dir = dir;
        if (n_dir_chg < 0xFFFF) n_dir_chg++;
        LCD_Fill(BLACK);
        show_mode(top_h);
        if (!s_started)
            LCD_ShowString(2, 300, "waiting ESP32...", WHITE, BLACK, 1);
    }

    row = s_pkt[3];
    if (row >= rows) { if (n_row < 0xFFFF) n_row++; no_signal_bump(); return; }
    if (row > s_row_max) s_row_max = row;

    if (s_warn_on) {
        /* 恢复出图：不要整屏 LCD_Fill —— 那是 76,800 像素，SPI 18MHz 下要 68ms，
         * 这 68ms 里 3Mbps 的流会灌爆 4096 环形缓冲，反而把后面的包全冲乱。
         * 只清顶部标题区，图像区交给接下来的行数据逐行覆盖。 */
        s_warn_on = 0;
        show_mode(top_h);
    }
    s_no_signal_ticks = 0;

    if (n_ok < 0xFFFF) n_ok++;
    if (n_ok_cnt < 0xFFFFFFFFUL) n_ok_cnt++;

    if (!s_started) {
        s_started = 1;
        LCD_FillArea(0, 288, LCD_WIDTH, LCD_HEIGHT - 288, BLACK);
    }

    expand_row(s_pkt + LINK_HDR_BYTES, map, dst_w);

    y0 = (uint16_t)(((uint32_t)row * disp_h) / rows);
    y1 = (uint16_t)((((uint32_t)row + 1u) * disp_h) / rows);
    if (y1 <= y0) y1 = (uint16_t)(y0 + 1u);
    for (y = y0; y < y1 && (uint16_t)(oy + y) < LCD_HEIGHT; y++) {
        LCD_DrawRGB565Row(ox, (uint16_t)(oy + y), dst_w, s_row);
    }

    if (row == rows - 1) {
        if (n_frame < 0xFFFF) n_frame++;
        if (n_frame_cnt < 0xFFFFFFFFUL) n_frame_cnt++;
    }
}

/* ===========================================================================
 * 吃掉一个字节：按 magic 重新分包的扫描状态机
 *   图像包：A5 5A | frame | row | dir | xor | 行数据
 *           包长按「第 4 字节 dir 到手后」确定：dir 1/3 -> 126 B，dir 0/2 -> 166 B
 *   命令帧：5A A5 | CMD | arg | arg | arg | xor（7 字节）
 * =========================================================================== */
static void feed_byte(uint8_t b)
{
    if (s_bytes_total < 0xFFFFFFFFUL) s_bytes_total++;

    switch (s_st) {
    /* ---- 图像包：A5 5A ... ---- */
    case ST_IDLE:
        if (b == LINK_MAGIC1)          { s_pkt[0] = b; s_cnt = 1; s_st = ST_IMG_MAGIC2; }
        else if (b == LINK_CMD_MAGIC1) { s_cmd[0] = b; s_cnt = 1; s_st = ST_CMD_MAGIC2; }
        break;

    case ST_IMG_MAGIC2:
        if (b == LINK_MAGIC2) {
            s_pkt[1] = b; s_cnt = 2; s_st = ST_IMG_COLLECT;
            if (s_magic_ok < 0xFFFFFFFFUL) s_magic_ok++;
        } else if (b == LINK_MAGIC1) { s_pkt[0] = b; s_cnt = 1; }   /* 连续 A5，保持 */
        else                         { s_st = ST_IDLE; }
        break;

    case ST_IMG_COLLECT:
        if (s_cnt < LINK_PKT_BYTES_MAX) s_pkt[s_cnt] = b;   /* 防越界，多余字节丢掉 */
        s_cnt++;
        if (s_cnt == 5u) {                     /* frame/row/dir 都到手，定包长 */
            uint8_t d = s_pkt[4];
            s_img_len = (uint16_t)(LINK_HDR_BYTES +
                        ((d == LINK_DIR_90 || d == LINK_DIR_270) ? LINK_ROW_BYTES_ROT
                                                                 : LINK_ROW_BYTES));
        }
        if (s_img_len != 0u && s_cnt >= s_img_len) {
            s_st = ST_IDLE;
            if (pkt_xor_ok(s_img_len)) {
                if (s_pkt_ok < 0xFFFFFFFFUL) s_pkt_ok++;
                img_packet();
                /* 没画成功任何一行时，定期刷新诊断（一旦能出图就不再刷，避免占带宽） */
                if (n_ok_cnt == 0 && (s_pkt_ok & 0x3FFu) == 0) show_diag();
            } else {
                if (s_xor_bad < 0xFFFF) s_xor_bad++;
                if (n_xor < 0xFFFF) n_xor++;
                no_signal_bump();
            }
        }
        break;

    /* ---- 命令帧：5A A5 ...（7 字节）---- */
    case ST_CMD_MAGIC2:
        if (b == LINK_CMD_MAGIC2)      { s_cmd[1] = b; s_cnt = 2; s_st = ST_CMD_COLLECT; }
        else if (b == LINK_MAGIC1)     { s_pkt[0] = b; s_cnt = 1; s_st = ST_IMG_MAGIC2; }
        else                           { s_st = ST_IDLE; }
        break;

    case ST_CMD_COLLECT:
        s_cmd[s_cnt++] = b;
        if (s_cnt >= LINK_CMD_BYTES) {
            s_st = ST_IDLE;
            handle_cmd();
        }
        break;

    default:
        s_st = ST_IDLE;
        break;
    }
}

/* =========================================================================== */
int main(void)
{
    uint16_t i;

    delay_init();
    LCD_Init();
    LCD_Fill(BLACK);

    relay_init();
    motor_init();
    link_uart_init();
    cmd_uart_init();          /* USART3: PB10/PB11, 115200, 独立命令链路 */

    /* 1:1 映射表 */
    for (i = 0; i < 160; i++) s_map160[i] = (uint8_t)i;
    for (i = 0; i < 120; i++) s_map120[i] = (uint8_t)i;

    show_mode(LINK_DISP_Y0);
    LCD_ShowString(2, 300, "waiting ESP32...", WHITE, BLACK, 1);

    while (1)
    {
        uint16_t avail;

        /* 命令链路优先：收到完整命令帧就立刻执行（与图像流互不干扰） */
        cmd_poll();

        /* 扫描环形缓冲：按 magic 重新同步切包。
         * 总线连续不断流，所以不靠空闲判断边界，纯靠 A5 5A / 5A A5 同步。 */
        avail = rx_pending();
        if (avail == 0) {
            /* 没数据：先清 USART 溢出标志，否则 ORE 置位会阻断后续接收 */
            if (USART1->SR & LINK_USART_SR_ORE) {
                (void)USART1->SR;
                (void)USART1->DR;
                if (s_ore_cnt < 0xFFFF) s_ore_cnt++;
            }
            /* 累计无信号：这里数的是「主循环空转次数」，不是时间。
             * 原来写 2000，空转一次约 0.5us，等于不到 1ms 没数据就记一次，
             * 帧间隔（几十 ms）里能连记十几次，把 NO_SIGNAL_LIMIT(8) 白送满，
             * 屏幕就会在正常收帧时闪出「无信号」。改成 20 万次 ≈ 100ms 级。 */
            static uint32_t idle_cnt;
            if (++idle_cnt > 200000UL) {
                idle_cnt = 0;
                n_timeout++;
                no_signal_bump();
            }
            continue;
        }

        /* 方案2 配套：批量消费。
         * 以前每个字节都调一次 rx_pending()（算 DMA 计数），3Mbps 下每字节只有
         * 3.3us 预算，逐字节算开销太紧；改成一次取一批（最多 256 B ≈ 0.85ms），
         * 把 DMA 计数开销摊到 256 个字节上。
         * 每批回外层重新 cmd_poll()，命令链路延迟仍 < 1ms。 */
        if (avail > 256u) avail = 256u;
        while (avail--) feed_byte(rx_pop());
    }
}
