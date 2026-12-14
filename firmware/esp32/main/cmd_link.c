/* ============================================================================
 * cmd_link.c —— ESP32 侧独立命令链路（UART2，115200 8N1）
 *
 * 引脚：TX=IO4 -> STM32 PB11(RX)；RX=IO5 <- STM32 PB10(TX)；必须共地。
 * 与图像流（UART1）完全隔离，命令不会被当成像素数据吞掉。
 * ========================================================================== */

#include <string.h>

#include "esp_log.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "cmd_link.h"
#include "link_cmd.h"

static const char *TAG = "CMD";

#define CMD_UART_NUM     UART_NUM_2
#define CMD_RX_BUF       256
#define CMD_TX_BUF       256

static SemaphoreHandle_t s_mutex;
static bool s_ready;

esp_err_t cmd_link_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = CMD_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(CMD_UART_NUM, CMD_RX_BUF, CMD_TX_BUF, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CMD_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(CMD_UART_NUM, CMD_TX_PIN, CMD_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

#ifdef CONFIG_IDF_TARGET_ESP32S31
    /* 命令链路是 5V 逻辑？不，是 3.3V；无需电平设置，保持默认 */
#endif

    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) return ESP_ERR_NO_MEM;

    s_ready = true;
    ESP_LOGI(TAG, "命令链路就绪: UART2 TX=IO%d RX=IO%d @ %u 8N1",
             CMD_TX_PIN, CMD_RX_PIN, (unsigned)CMD_BAUD);
    return ESP_OK;
}

/* 校验一段 7 字节是否是针对 cmd 的合法 ACK */
static bool ack_valid(const uint8_t *p, uint8_t cmd)
{
    if (p[0] != CMD_MAGIC1 || p[1] != CMD_MAGIC2 ||
        p[2] != CMD_RSP_ACK || p[3] != cmd) return false;
    uint8_t x = 0;
    for (int i = 0; i < (int)CMD_FRAME_BYTES; i++) x ^= p[i];
    return (x == 0);
}

esp_err_t cmd_link_send_cmd(uint8_t cmd, uint8_t *result)
{
    return cmd_link_send_arg(cmd, 0, result);
}

esp_err_t cmd_link_send_arg(uint8_t cmd, uint8_t arg, uint8_t *result)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;

    uint8_t frame[CMD_FRAME_BYTES];
    frame[0] = CMD_MAGIC1;
    frame[1] = CMD_MAGIC2;
    frame[2] = cmd;
    frame[3] = arg;
    frame[4] = 0;
    frame[5] = 0;
    frame[6] = (uint8_t)(CMD_MAGIC1 ^ CMD_MAGIC2 ^ cmd ^ arg);

    xSemaphoreTake(s_mutex, portMAX_DELAY);

    /* 清掉 RX 侧残留，避免上电毛刺把 ACK 挤偏 */
    uart_flush_input(CMD_UART_NUM);

    int wr = uart_write_bytes(CMD_UART_NUM, (const char *)frame, sizeof(frame));
    if (wr != (int)sizeof(frame)) {
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "命令 0x%02X 发送短写 %d", cmd, wr);
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t buf[CMD_FRAME_BYTES];
    int len = uart_read_bytes(CMD_UART_NUM, buf, sizeof(buf),
                              pdMS_TO_TICKS(CMD_ACK_TIMEOUT_MS));

    bool ok = false;
    uint8_t ack[CMD_FRAME_BYTES];

    if (len == (int)CMD_FRAME_BYTES && ack_valid(buf, cmd)) {
        memcpy(ack, buf, CMD_FRAME_BYTES);
        ok = true;
    } else if (len > 0) {
        /* 兜底：前面有残留字节时，在已收内容里搜索对齐位置 */
        for (int i = 0; i + (int)CMD_FRAME_BYTES <= len; i++) {
            if (ack_valid(buf + i, cmd)) {
                memcpy(ack, buf + i, CMD_FRAME_BYTES);
                ok = true;
                ESP_LOGW(TAG, "ACK 前有 %d 字节残留，已对齐", i);
                break;
            }
        }
    }

    xSemaphoreGive(s_mutex);

    if (!ok) {
        ESP_LOGW(TAG, "命令 0x%02X 无有效 ACK（收 %d 字节）", cmd, len);
        return ESP_ERR_TIMEOUT;
    }

    if (result) *result = ack[4];
    ESP_LOGI(TAG, "命令 0x%02X ACK result=%u", cmd, ack[4]);
    return ESP_OK;
}
