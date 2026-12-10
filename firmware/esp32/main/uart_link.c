/* ============================================================================
 * ESP32-S31 <-> STM32F103 热成像 UART 链路实现
 *
 * UART1: TX=GPIO38(J2-22) -> STM32 PA10(RX)
 *        RX=GPIO43(J2-17) <- STM32 PA9(TX)
 *        4.5Mbps 8N1, 3.3V TTL, 必须共地
 *
 * UART0(U0TXD/U0RXD 专用脚) 留给烧录/日志/CP2102N，互不冲突。
 *
 * 分包机制：UART 没有 SPI 的 CS 包络，STM32 靠 USART1 的 IDLE 中断切包。
 * 因此每发完一包 166B，插入约 120us 总线空闲，保证对端 IDLE 可靠触发。
 * 120 包/帧 -> 空闲开销 14.4ms + 传输 44ms = 58ms/帧 ≈ 17fps，够 15fps 源。
 * ========================================================================== */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_err.h"

#include "uart_link.h"

static const char *TAG = "UART_LINK";

#define UART_LINK_NUM        UART_NUM_1
#define UART_LINK_TX_PIN     (38)
#define UART_LINK_RX_PIN     (43)
#define UART_LINK_TX_BUF     (LINK_PKT_BYTES * 4)
#define UART_LINK_RX_BUF     (256)
#define UART_LINK_PACKET_GAP_US   (120)   /* 包间空闲，供 STM32 IDLE 分包 */
#define UART_LINK_ACK_TIMEOUT_MS  (300)

static SemaphoreHandle_t s_tx_mutex;
static bool s_initialized;

esp_err_t uart_link_init(void)
{
    if (s_initialized) return ESP_OK;   /* 幂等：main 与 thermal 都会调 */

    uart_config_t cfg = {
        .baud_rate  = LINK_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(UART_LINK_NUM,
                                        UART_LINK_RX_BUF, UART_LINK_TX_BUF,
                                        0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install: %s", esp_err_to_name(err));
        return err;
    }
    err = uart_param_config(UART_LINK_NUM, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config: %s", esp_err_to_name(err));
        return err;
    }
    err = uart_set_pin(UART_LINK_NUM, UART_LINK_TX_PIN, UART_LINK_RX_PIN,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin: %s", esp_err_to_name(err));
        return err;
    }

    s_tx_mutex = xSemaphoreCreateMutex();
    if (!s_tx_mutex) return ESP_ERR_NO_MEM;
    s_initialized = true;

    /* 回读实际波特率：ESP32 分数分频可能有微小偏差，打出来便于和 STM32 对账 */
    uint32_t actual_baud = 0;
    if (uart_get_baudrate(UART_LINK_NUM, &actual_baud) == ESP_OK) {
        ESP_LOGI(TAG, "UART1 链路就绪: TX=IO%d RX=IO%d 目标 %u 8N1, 实际 %u (偏差 %.2f%%)",
                 UART_LINK_TX_PIN, UART_LINK_RX_PIN, (unsigned)LINK_UART_BAUD,
                 (unsigned)actual_baud,
                 LINK_UART_BAUD ? ((double)actual_baud - (double)LINK_UART_BAUD) * 100.0 / (double)LINK_UART_BAUD : 0.0);
    } else {
        ESP_LOGI(TAG, "UART1 链路就绪: TX=IO%d RX=IO%d @ %u 8N1",
                 UART_LINK_TX_PIN, UART_LINK_RX_PIN, (unsigned)LINK_UART_BAUD);
    }
    return ESP_OK;
}

esp_err_t uart_link_send_image(const uint8_t *pkt, size_t len)
{
    if (len == 0 || len > UART_LINK_TX_BUF) return ESP_ERR_INVALID_SIZE;

    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    int wr = uart_write_bytes(UART_LINK_NUM, (const char *)pkt, len);
    xSemaphoreGive(s_tx_mutex);

    if (wr != (int)len) {
        ESP_LOGW(TAG, "发包短写: %d/%d", wr, (int)len);
        return ESP_ERR_INVALID_SIZE;
    }

    /* 包间空闲，让 STM32 的 IDLE 中断切包。不占 mutex，避免挡住命令帧。 */
    esp_rom_delay_us(UART_LINK_PACKET_GAP_US);
    return ESP_OK;
}

esp_err_t uart_link_send_cmd(uint8_t cmd, uint8_t *result)
{
    uint8_t frame[LINK_CMD_BYTES];
    uint8_t ack[LINK_CMD_BYTES];
    uint8_t xr;

    xr = (uint8_t)(LINK_CMD_MAGIC1 ^ LINK_CMD_MAGIC2 ^ cmd);
    frame[0] = LINK_CMD_MAGIC1;
    frame[1] = LINK_CMD_MAGIC2;
    frame[2] = cmd;
    frame[3] = 0;
    frame[4] = 0;
    frame[5] = 0;
    frame[6] = xr;

    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    int wr = uart_write_bytes(UART_LINK_NUM, (const char *)frame, sizeof(frame));
    if (wr != (int)sizeof(frame)) {
        xSemaphoreGive(s_tx_mutex);
        return ESP_ERR_INVALID_SIZE;
    }

    /* 同步等 ACK。读之前先清空可能残留的旧字节。 */
    int len = uart_read_bytes(UART_LINK_NUM, ack, sizeof(ack),
                              pdMS_TO_TICKS(UART_LINK_ACK_TIMEOUT_MS));
    xSemaphoreGive(s_tx_mutex);

    if (len != (int)sizeof(ack)) {
        ESP_LOGW(TAG, "命令 0x%02X 等 ACK 超时(收 %d 字节)", cmd, len);
        return ESP_ERR_TIMEOUT;
    }
    if (ack[0] != LINK_MAGIC1 || ack[1] != LINK_MAGIC2 ||
        ack[2] != LINK_RSP_ACK || ack[3] != cmd) {
        ESP_LOGW(TAG, "ACK 头/命令不匹配: %02X %02X %02X %02X",
                 ack[0], ack[1], ack[2], ack[3]);
        return ESP_ERR_INVALID_RESPONSE;
    }
    /* 整包异或应为 0 */
    uint8_t chk = 0;
    for (int i = 0; i < (int)sizeof(ack); i++) chk ^= ack[i];
    if (chk != 0) {
        ESP_LOGW(TAG, "ACK 校验失败: xor=%02X", chk);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (result) *result = ack[4];
    return ESP_OK;
}
