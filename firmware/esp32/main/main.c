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
#include "cmd_link.h"
#include "uart_link.h"
#include "audio/board_audio.h"
#include "audio/voice_ai.h"
#include "guard.h"

static const char *TAG = "MAIN";

static void thermal_task(void *arg)
{
    esp_err_t err = thermal_run();
    ESP_LOGE(TAG, "thermal_run 退出: %s", esp_err_to_name(err));
    vTaskDelete(NULL);
}


/* 开机自检：先确认「ESP32 → STM32」这条命令链路到底通不通，再谈语音。
 * 关掉的话把这里改成 false。 */
/* 过热保护器：开机不再自动做继电器测试动作（避免被测板被误上电） */
static const bool k_relay_boot_test = false;

static void relay_boot_test(void)
{
    uint8_t res = 0xFF;
    esp_err_t err;

    err = cmd_link_send_cmd(CMD_GET_STATUS, &res);
    ESP_LOGI(TAG, "链路自检 1/3 查询状态：%s，STM32 返回 0x%02X", esp_err_to_name(err), res);

    err = cmd_link_send_cmd(CMD_RELAY_ON, &res);
    ESP_LOGI(TAG, "链路自检 2/3 闭合继电器：%s，STM32 返回 0x%02X（此时应听到继电器嗒一声）",
             esp_err_to_name(err), res);

    vTaskDelay(pdMS_TO_TICKS(800));

    err = cmd_link_send_cmd(CMD_RELAY_OFF, &res);
    ESP_LOGI(TAG, "链路自检 3/3 断开继电器：%s，STM32 返回 0x%02X", esp_err_to_name(err), res);
}

/* 音频启动任务：初始化板载 codec -> 播开机提示音 -> 启动常驻送静音 -> 在线语音识别 */
static void audio_boot_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    if (ba_init() != ESP_OK) {
        ESP_LOGE(TAG, "音频初始化失败，语音功能不可用（图像/网页不受影响）");
        vTaskDelete(NULL);
        return;
    }
    ba_play_tone(1000, 150, 8000);
    vTaskDelay(pdMS_TO_TICKS(100));
    ba_start_keepalive();          /* 常驻送静音，录音才不会断续 */
    voice_ai_start();
    ESP_LOGI(TAG, "板载麦克风 + 功放已就绪；在线识别等「联网 + API Key」齐全后自动工作");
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
    ESP_LOGI(TAG, "图像链路: UART1 IO38(TX)/IO43(RX)");
    ESP_LOGI(TAG, "命令链路: UART2 IO%d(TX)/IO%d(RX) @115200（独立，与图像流隔离）",
             CMD_TX_PIN, CMD_RX_PIN);
    ESP_LOGI(TAG, "网页: WiFi(凭据存 NVS) + 配网热点 + WebSerial(USB-C)");
    ESP_LOGI(TAG, "=========================================");

    /* 独立命令链路先起，网页收到继电器指令时就能用 */
    ESP_ERROR_CHECK(cmd_link_init());

    /* 命令链路 + 继电器开机自检（不依赖语音，单独验证链路是否通） */
    if (k_relay_boot_test) {
        relay_boot_test();
    }

    /* 监控网站（WiFi + HTTP/WebSocket） */
    ESP_ERROR_CHECK(web_monitor_start());

    /* 过热保护：SPI SD 挂载（失败回退 SPIFFS）+ 阈值/锁定加载 + 后台任务 */
    if (guard_init() != ESP_OK) {
        ESP_LOGE(TAG, "过热保护初始化失败（保护功能不可用）");
    }
    guard_start();
    ESP_LOGI(TAG, "内部RAM: 空闲=%u 最大块=%u DMA=%u PSRAM空闲=%u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    /* UART 链路初始化（thermal 内也会调 th_link_init，重复初始化幂等） */
    ESP_ERROR_CHECK(uart_link_init());

    /* 热成像任务：优先级 6，栈给足 */
    xTaskCreate(thermal_task, "thermal", 8192, NULL, 6, NULL);

    /* 板载音频自检（ES8311 + 麦 + 喇叭），独立任务不挡上屏 */
    xTaskCreatePinnedToCore(audio_boot_task, "audio_boot", 8192, NULL, 4, NULL, 1);
}
