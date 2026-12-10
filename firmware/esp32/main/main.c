/* ============================================================================
 * ESP32-S31-Function-CoreBoard-1 热成像主控入口
 *
 * 职责：
 *   1. NVS / 日志钩子 / 监控网站(WiFi+WebSerial)
 *   2. 启动 thermal 任务：USB 读 MAG160 -> 测温/伪彩 -> UART 送 STM32 -> 推网页
 *
 * 注意：USB Host + MAG160 取流对时序敏感，thermal 任务优先级提到 6。
 * ========================================================================== */

#include <stdio.h>
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "thermal_preview.h"
#include "web_monitor.h"
#include "uart_link.h"

static const char *TAG = "MAIN";

static void thermal_task(void *arg)
{
    esp_err_t err = thermal_run();
    ESP_LOGE(TAG, "thermal_run 退出: %s", esp_err_to_name(err));
    vTaskDelete(NULL);
}

void app_main(void)
{
    /* NVS：WiFi 与 USB Host 都需要 */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    /* 日志转发钩子：让 ESP_LOGx 同时出现在网页监控。
     * printf 仍走 UART0，串口调试不受影响。 */
    esp_log_set_vprintf(web_monitor_log_vprintf);

    ESP_LOGI(TAG, "=========================================");
    ESP_LOGI(TAG, "ESP32-S31 MAG160 热成像监控 启动");
    ESP_LOGI(TAG, "链路: UART1 GPIO38(TX)/GPIO43(RX) @4.5Mbps");
    ESP_LOGI(TAG, "网页: WiFi(凭据存 NVS) + 配网热点 + WebSerial(USB-C)");
    ESP_LOGI(TAG, "=========================================");

    /* 监控网站（WiFi + HTTP/WebSocket） */
    ESP_ERROR_CHECK(web_monitor_start());

    /* UART 链路初始化（thermal 内也会调 th_link_init，重复初始化幂等） */
    ESP_ERROR_CHECK(uart_link_init());

    /* 热成像任务：优先级 6，栈给足 */
    xTaskCreate(thermal_task, "thermal", 8192, NULL, 6, NULL);
}
