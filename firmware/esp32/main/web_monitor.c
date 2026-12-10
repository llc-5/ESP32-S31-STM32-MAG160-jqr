/* ============================================================================
 * 监控网站实现：WiFi(STA) + HTTP/WebSocket + WebSerial(UART0) 双通道
 *
 * - UART0(U0TXD/U0RXD 专用脚, CP2102N) 保持 esp_log 输出，供烧录/串口调试；
 *   同时 esp_log_set_vprintf 钩子把日志行转成 {"evt":"log"} 广播给网页。
 *   网页 WebSerial 模式从 UART0 读：以 '{' 开头的是 JSON，其余按文本日志显示。
 * - WebSocket 帧推送用 base64 索引图，网页用同款调色板渲染。
 * - 只监控：STM32 ILI9341 是主显示，网页是镜像 + 控制。
 * ========================================================================== */

#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "web_monitor.h"
#include "uart_link.h"
#include "link_uart.h"
#include "web_page_html.h"

static const char *TAG = "WEB";

#define WIFI_SSID      "G203"
#define WIFI_PASS      "g203rgzn"
#define HTTP_PORT      80
#define WS_URI         "/ws"
#define WS_MAX_FRAME   (25600 + 512)

/* WebSocket 客户端 fd（单客户端足够；多客户端可扩数组） */
static int s_ws_fd = -1;
static httpd_handle_t s_httpd;
static SemaphoreHandle_t s_ws_lock;

/* 最近一帧状态，供 status 查询 */
static int32_t  s_last_tmax, s_last_tmin;
static uint32_t s_last_fpa;
static float    s_last_fps;
static uint8_t  s_last_dir, s_last_w, s_last_h;
static uint32_t s_frames;
static bool     s_relay_on;

/* base64 */
static const char b64t[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
static int b64_encode(const uint8_t *in, int len, char *out)
{
    int i = 0, j = 0;
    while (i + 2 < len) {
        unsigned v = (in[i] << 16) | (in[i+1] << 8) | in[i+2];
        out[j++] = b64t[(v >> 18) & 63];
        out[j++] = b64t[(v >> 12) & 63];
        out[j++] = b64t[(v >> 6) & 63];
        out[j++] = b64t[v & 63];
        i += 3;
    }
    if (i < len) {
        unsigned v = in[i] << 16;
        if (i + 1 < len) v |= in[i+1] << 8;
        out[j++] = b64t[(v >> 18) & 63];
        out[j++] = b64t[(v >> 12) & 63];
        out[j++] = (i + 1 < len) ? b64t[(v >> 6) & 63] : '=';
        out[j++] = '=';
    }
    out[j] = 0;
    return j;
}

/* 向所有通道发一行 JSON（WebSocket 为主；UART0 侧的日志另走 vprintf） */
static void ws_send_text(const char *s)
{
    if (!s_httpd || s_ws_fd < 0) return;
    xSemaphoreTake(s_ws_lock, portMAX_DELAY);
    httpd_ws_frame_t f = {
        .final = true, .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)s, .len = strlen(s),
    };
    esp_err_t err = httpd_ws_send_frame_async(s_httpd, s_ws_fd, &f);
    xSemaphoreGive(s_ws_lock);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGD(TAG, "ws send: %s", esp_err_to_name(err));
    }
}

static void send_status(void)
{
    char buf[256];
    snprintf(buf, sizeof(buf),
             "{\"evt\":\"status\",\"connected\":true,\"relay\":%d,"
             "\"fps\":%.1f,\"tmax\":%d,\"tmin\":%d,\"fpa\":%lu,"
             "\"w\":%d,\"h\":%d,\"dir\":%d,\"frames\":%lu}",
             s_relay_on ? 1 : 0, s_last_fps,
             (int)s_last_tmax, (int)s_last_tmin, (unsigned long)s_last_fpa,
             s_last_w, s_last_h, s_last_dir, (unsigned long)s_frames);
    ws_send_text(buf);
}

/* ---- HTTP handlers ---- */
static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_send(req, (const char *)WEB_PAGE_HTML, WEB_PAGE_HTML_LEN);
    return ESP_OK;
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        /* 握手阶段；fd 在后续消息 handler 里用 httpd_req_to_sockfd 取得 */
        ESP_LOGI(TAG, "WebSocket 客户端握手");
        return ESP_OK;
    }

    httpd_ws_frame_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    esp_err_t err = httpd_ws_recv_frame(req, &pkt, 0);
    if (err != ESP_OK) return err;
    if (pkt.len == 0) pkt.len = 1;
    uint8_t *buf = calloc(1, pkt.len + 1);
    if (!buf) return ESP_ERR_NO_MEM;
    pkt.payload = buf;
    err = httpd_ws_recv_frame(req, &pkt, pkt.len);
    if (err != ESP_OK) { free(buf); return err; }

    int fd = httpd_req_to_sockfd(req);
    s_ws_fd = fd;
    char *txt = (char *)buf;
    ESP_LOGI(TAG, "WS 收到: %s", txt);

    if (strstr(txt, "relay_on")) {
        uint8_t result = 0xff;
        esp_err_t e = uart_link_send_cmd(LINK_CMD_RELAY_ON, &result);
        if (e == ESP_OK && result == LINK_RESULT_OK) s_relay_on = true;
        char ack[96];
        snprintf(ack, sizeof(ack),
                 "{\"evt\":\"ack\",\"cmd\":\"relay_on\",\"result\":%d}",
                 (e == ESP_OK && result == 0) ? 0 : 1);
        ws_send_text(ack);
    } else if (strstr(txt, "relay_off")) {
        uint8_t result = 0xff;
        esp_err_t e = uart_link_send_cmd(LINK_CMD_RELAY_OFF, &result);
        if (e == ESP_OK && result == LINK_RESULT_OK) s_relay_on = false;
        char ack[96];
        snprintf(ack, sizeof(ack),
                 "{\"evt\":\"ack\",\"cmd\":\"relay_off\",\"result\":%d}",
                 (e == ESP_OK && result == 0) ? 0 : 1);
        ws_send_text(ack);
    } else if (strstr(txt, "status")) {
        send_status();
    }
    free(buf);
    return ESP_OK;
}

static httpd_uri_t uri_index = {
    .uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_ws = {
    .uri = WS_URI, .method = HTTP_GET, .handler = ws_handler, .user_ctx = NULL,
    .is_websocket = true, .handle_ws_control_frames = true,
    .supported_subprotocol = NULL,
};

/* ---- WiFi ---- */
static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi 断开，重连...");
        esp_wifi_connect();
        s_ws_fd = -1;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "WiFi 已连接, IP=" IPSTR, IP2STR(&e->ip_info.ip));
    }
}

static void start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = HTTP_PORT;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.stack_size = 6144;
    esp_err_t err = httpd_start(&s_httpd, &cfg);
    if (err != ESP_OK) { ESP_LOGE(TAG, "httpd_start: %s", esp_err_to_name(err)); return; }
    httpd_register_uri_handler(s_httpd, &uri_index);
    httpd_register_uri_handler(s_httpd, &uri_ws);
    ESP_LOGI(TAG, "网页服务已启动, 端口 %d, WS=%s", HTTP_PORT, WS_URI);
}

esp_err_t web_monitor_start(void)
{
    s_ws_lock = xSemaphoreCreateMutex();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                        &wifi_event, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                        &wifi_event, NULL, NULL));

    wifi_config_t sta = {0};
    strncpy((char *)sta.sta.ssid, WIFI_SSID, sizeof(sta.sta.ssid) - 1);
    strncpy((char *)sta.sta.password, WIFI_PASS, sizeof(sta.sta.password) - 1);
    sta.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());

    start_http();
    return ESP_OK;
}

void web_monitor_push_frame(const uint8_t *idx, uint8_t dir,
                            uint16_t w, uint16_t h,
                            int32_t tmax, int32_t tmin,
                            uint32_t fpa, float fps)
{
    s_last_tmax = tmax; s_last_tmin = tmin; s_last_fpa = fpa;
    s_last_fps = fps; s_last_dir = dir; s_last_w = w; s_last_h = h;
    s_frames++;

    if (s_ws_fd < 0 || !s_httpd) return;  /* 没客户端就不做 base64，省 CPU */

    int n = w * h;
    int blen = ((n + 2) / 3) * 4;
    char *b64 = malloc(blen + 1);
    if (!b64) return;
    b64_encode(idx, n, b64);

    /* 帧 JSON：data 为 base64 索引（长度固定 25600） */
    int cap = blen + 160;
    char *msg = malloc(cap);
    if (!msg) { free(b64); return; }
    snprintf(msg, cap,
             "{\"evt\":\"frame\",\"w\":%d,\"h\":%d,\"dir\":%d,"
             "\"fps\":%.1f,\"tmax\":%d,\"tmin\":%d,\"fpa\":%lu,\"data\":\"%s\"}",
             w, h, dir, fps, (int)tmax, (int)tmin, (unsigned long)fpa, b64);
    ws_send_text(msg);
    free(msg); free(b64);
}

int web_monitor_log_vprintf(const char *fmt, va_list ap)
{
    /* 保留原始串口日志（烧录/调试口） */
    char line[512];
    int len = vsnprintf(line, sizeof(line), fmt, ap);
    if (len < 0) return len;
    /* 去掉尾部换行 */
    while (len > 0 && (line[len-1] == '\n' || line[len-1] == '\r')) line[--len] = 0;

    /* 转发给 WebSocket 网页（UART0 侧网页直接读原始日志文本） */
    char *json = malloc(len + 96);
    if (json) {
        /* 简单转义引号 */
        int j = 0;
        for (int i = 0; i < len && j < len + 60; i++) {
            if (line[i] == '"' || line[i] == '\\') json[j++] = '\\';
            json[j++] = line[i];
        }
        json[j] = 0;
        char lvl = 'I';
        if (strncmp(line, "W (", 3) == 0 || strncmp(line, "W(", 2) == 0) lvl = 'W';
        else if (strncmp(line, "E (", 3) == 0 || strncmp(line, "E(", 2) == 0) lvl = 'E';
        char out[640];
        snprintf(out, sizeof(out), "{\"evt\":\"log\",\"level\":\"%c\",\"msg\":\"%s\"}", lvl, json);
        ws_send_text(out);
        free(json);
    }
    /* 原始行仍输出到 UART0 */
    return printf("%s\n", line);
}
