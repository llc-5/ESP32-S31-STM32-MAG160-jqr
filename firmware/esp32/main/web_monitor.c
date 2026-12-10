/* ============================================================================
 * 监控网站 + 设备配置（全配置化：网页在 SPIFFS，凭据在 NVS）
 *
 * 设计要点：
 *   1. 网页文件放在 SPIFFS 分区（storage），改网页只需重传文件，不必重编译。
 *   2. WiFi 凭据与 AI API Key 存 NVS，代码里不出现任何凭据，公开仓库也不泄密。
 *   3. 无配置时开热点 MAG160-Setup，手机连上去填表配网（/config 页面）。
 *   4. 有配置时用 APSTA：一边连目标 WiFi，一边保留热点兜底，
 *      即使密码写错也能连热点重配（不必按复位键）。
 *
 * 路由：
 *   GET  /            监控主页（spiffs/index.html）
 *   GET  /config      配网页（spiffs/config.html）
 *   POST /api/config  保存 WiFi/Key 到 NVS 并重启
 *   GET  /ws          WebSocket：热像帧、状态、日志、继电器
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
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_spiffs.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "web_monitor.h"
#include "uart_link.h"
#include "link_uart.h"

static const char *TAG = "WEB";

/* ---- NVS 存储 ---- */
#define NVS_NS          "magcfg"
#define KEY_SSID        "ssid"
#define KEY_PASS        "pass"
#define KEY_APIKEY      "apikey"

/* ---- 配网热点 ---- */
#define AP_SSID         "MAG160-Setup"
#define AP_PASS         "mag160setup"
#define HTTP_PORT       80
#define WS_URI          "/ws"

#define SPIFFS_MOUNT    "/spiffs"
#define PATH_INDEX      "/spiffs/index.html"
#define PATH_CONFIG     "/spiffs/config.html"

static int s_ws_fd = -1;
static httpd_handle_t s_httpd;
static SemaphoreHandle_t s_ws_lock;

/* 最近一帧状态 */
static int32_t  s_last_tmax, s_last_tmin;
static uint32_t s_last_fpa;
static float    s_last_fps;
static uint8_t  s_last_dir, s_last_w, s_last_h;
static uint32_t s_frames;
static bool     s_relay_on;

/* 当前配置 */
static char s_ssid[33];
static char s_pass[65];
static char s_apikey[128];
static bool s_has_config;
static bool s_ap_only;      /* 纯热点模式（未配网）：访问 / 时自动跳配网页 */

/* ---------------------------------------------------------------------------
 * NVS 读写
 * ------------------------------------------------------------------------- */
static bool cfg_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;

    size_t sz = sizeof(s_ssid);
    bool ok = (nvs_get_str(h, KEY_SSID, s_ssid, &sz) == ESP_OK && s_ssid[0]);

    sz = sizeof(s_pass);
    if (nvs_get_str(h, KEY_PASS, s_pass, &sz) != ESP_OK) s_pass[0] = 0;

    sz = sizeof(s_apikey);
    if (nvs_get_str(h, KEY_APIKEY, s_apikey, &sz) != ESP_OK) s_apikey[0] = 0;

    nvs_close(h);
    return ok;
}

static esp_err_t cfg_save(const char *ssid, const char *pass, const char *apikey)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    nvs_set_str(h, KEY_SSID, ssid);
    nvs_set_str(h, KEY_PASS, pass ? pass : "");
    if (apikey) nvs_set_str(h, KEY_APIKEY, apikey);
    err = nvs_commit(h);
    nvs_close(h);
    return err;
}

/* ---------------------------------------------------------------------------
 * base64（发送索引图用）
 * ------------------------------------------------------------------------- */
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

/* ---------------------------------------------------------------------------
 * WebSocket 发送
 * ------------------------------------------------------------------------- */
static void ws_send_text(const char *s)
{
    if (!s_httpd || s_ws_fd < 0) return;
    xSemaphoreTake(s_ws_lock, portMAX_DELAY);
    httpd_ws_frame_t f = {
        .final = true, .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)s, .len = strlen(s),
    };
    httpd_ws_send_frame_async(s_httpd, s_ws_fd, &f);
    xSemaphoreGive(s_ws_lock);
}

static void send_status(void)
{
    char buf[360];
    snprintf(buf, sizeof(buf),
             "{\"evt\":\"status\",\"connected\":true,\"relay\":%d,"
             "\"fps\":%.1f,\"tmax\":%d,\"tmin\":%d,\"fpa\":%lu,"
             "\"w\":%d,\"h\":%d,\"dir\":%d,\"frames\":%lu,"
             "\"ssid\":\"%s\",\"apikey\":%d}",
             s_relay_on ? 1 : 0, s_last_fps,
             (int)s_last_tmax, (int)s_last_tmin, (unsigned long)s_last_fpa,
             s_last_w, s_last_h, s_last_dir, (unsigned long)s_frames,
             s_has_config ? s_ssid : "", s_apikey[0] ? 1 : 0);
    ws_send_text(buf);
}

/* ---------------------------------------------------------------------------
 * 静态文件（从 SPIFFS 读）
 * ------------------------------------------------------------------------- */
static esp_err_t send_file(httpd_req_t *req, const char *path, const char *mime)
{
    FILE *f = fopen(path, "r");
    if (!f) {
        ESP_LOGE(TAG, "打开失败: %s", path);
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "file not found");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, mime);
    char buf[512];
    size_t n;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
        if (httpd_resp_send_chunk(req, buf, (ssize_t)n) != ESP_OK) {
            fclose(f);
            return ESP_FAIL;
        }
    }
    fclose(f);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t index_handler(httpd_req_t *req)
{
    /* 未配网时直接给配置页，避免用户对着监控页找不到配网入口 */
    if (s_ap_only) {
        httpd_resp_set_status(req, "302 Found");
        httpd_resp_set_hdr(req, "Location", "/config");
        httpd_resp_send(req, NULL, 0);
        return ESP_OK;
    }
    return send_file(req, PATH_INDEX, "text/html; charset=utf-8");
}
static esp_err_t config_handler(httpd_req_t *req)
{
    return send_file(req, PATH_CONFIG, "text/html; charset=utf-8");
}

/* 保存配置 */
/* ---- 轻量 JSON 字段提取（IDF 6.1 不带 cJSON，配网请求格式固定，无需完整解析器）----
 * 从 {"ssid":"xxx","password":"yyy"} 里取 key 对应的字符串值。
 * 支持 \" 与 \\ 两种转义；找不到返回 false。 */
static bool json_get_str(const char *js, const char *key, char *out, size_t out_sz)
{
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);

    const char *p = strstr(js, pat);
    if (!p) return false;
    p += strlen(pat);

    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != ':') return false;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    if (*p != '"') return false;
    p++;

    size_t i = 0;
    while (*p && *p != '"') {
        if (*p == '\\' && p[1]) p++;
        if (i < out_sz - 1) out[i++] = *p;
        p++;
    }
    out[i] = 0;
    return (*p == '"');
}

static esp_err_t api_config_post(httpd_req_t *req)
{
    char body[512];
    int len = req->content_len;
    if (len <= 0 || len >= (int)sizeof(body)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad length");
        return ESP_FAIL;
    }
    int got = 0;
    while (got < len) {
        int r = httpd_req_recv(req, body + got, len - got);
        if (r <= 0) { httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "recv"); return ESP_FAIL; }
        got += r;
    }
    body[got] = 0;

    char ssid[64] = {0}, pass[80] = {0}, key[160] = {0};
    if (!json_get_str(body, "ssid", ssid, sizeof(ssid)) || !ssid[0]) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "ssid required");
        return ESP_FAIL;
    }
    if (!json_get_str(body, "password", pass, sizeof(pass))) pass[0] = 0;
    if (!json_get_str(body, "api_key", key, sizeof(key)))  key[0]  = 0;

    if (strlen(ssid) > 32 || strlen(pass) > 64 || strlen(key) > 127) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too long");
        return ESP_FAIL;
    }

    esp_err_t err = cfg_save(ssid, pass, key);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "nvs save failed");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, "saved");
    ESP_LOGI(TAG, "配置已保存: ssid=%s key=%s，1.5 秒后重启", ssid, key[0] ? "已设置" : "空");

    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
    return ESP_OK;
}

/* WebSocket */
static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "WebSocket 握手");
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

    s_ws_fd = httpd_req_to_sockfd(req);
    char *txt = (char *)buf;

    if (strstr(txt, "relay_on")) {
        uint8_t result = 0xff;
        esp_err_t e = uart_link_send_cmd(LINK_CMD_RELAY_ON, &result);
        if (e == ESP_OK && result == LINK_RESULT_OK) s_relay_on = true;
        char ack[96];
        snprintf(ack, sizeof(ack), "{\"evt\":\"ack\",\"cmd\":\"relay_on\",\"result\":%d}",
                 (e == ESP_OK && result == 0) ? 0 : 1);
        ws_send_text(ack);
    } else if (strstr(txt, "relay_off")) {
        uint8_t result = 0xff;
        esp_err_t e = uart_link_send_cmd(LINK_CMD_RELAY_OFF, &result);
        if (e == ESP_OK && result == LINK_RESULT_OK) s_relay_on = false;
        char ack[96];
        snprintf(ack, sizeof(ack), "{\"evt\":\"ack\",\"cmd\":\"relay_off\",\"result\":%d}",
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
static httpd_uri_t uri_config = {
    .uri = "/config", .method = HTTP_GET, .handler = config_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_api_cfg = {
    .uri = "/api/config", .method = HTTP_POST, .handler = api_config_post, .user_ctx = NULL,
};
static httpd_uri_t uri_ws = {
    .uri = WS_URI, .method = HTTP_GET, .handler = ws_handler, .user_ctx = NULL,
    .is_websocket = true, .handle_ws_control_frames = true,
};

static void start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = HTTP_PORT;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.stack_size = 6144;
    cfg.lru_purge_enable = true;

    esp_err_t err = httpd_start(&s_httpd, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start: %s", esp_err_to_name(err));
        return;
    }
    httpd_register_uri_handler(s_httpd, &uri_index);
    httpd_register_uri_handler(s_httpd, &uri_config);
    httpd_register_uri_handler(s_httpd, &uri_api_cfg);
    httpd_register_uri_handler(s_httpd, &uri_ws);
    ESP_LOGI(TAG, "网页服务已启动: 端口 %d", HTTP_PORT);
}

/* ---------------------------------------------------------------------------
 * WiFi 事件
 * ------------------------------------------------------------------------- */
static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi 断开，3 秒后重试（热点 " AP_SSID " 仍可用）");
        s_ws_fd = -1;
        vTaskDelay(pdMS_TO_TICKS(3000));
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(TAG, "有设备连入配置热点，可打开 http://192.168.4.1/config");
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "WiFi 已连接, IP=" IPSTR "  打开 http://" IPSTR "/",
                 IP2STR(&e->ip_info.ip), IP2STR(&e->ip_info.ip));
    }
}

/* ---------------------------------------------------------------------------
 * 启动
 * ------------------------------------------------------------------------- */
static esp_err_t mount_spiffs(void)
{
    esp_vfs_spiffs_conf_t cfg = {
        .base_path = SPIFFS_MOUNT,
        .partition_label = "storage",
        .max_files = 4,
        .format_if_mount_failed = true,
    };
    esp_err_t err = esp_vfs_spiffs_register(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPIFFS 挂载失败: %s", esp_err_to_name(err));
        return err;
    }
    size_t total = 0, used = 0;
    esp_spiffs_info("storage", &total, &used);
    ESP_LOGI(TAG, "SPIFFS 就绪: 总 %u 字节, 已用 %u", (unsigned)total, (unsigned)used);
    return ESP_OK;
}

esp_err_t web_monitor_start(void)
{
    s_ws_lock = xSemaphoreCreateMutex();

    /* 文件系统（网页） */
    ESP_ERROR_CHECK(mount_spiffs());

    /* 读配置 */
    s_has_config = cfg_load();
    ESP_LOGI(TAG, "配置: ssid=%s, apikey=%s",
             s_has_config ? s_ssid : "(未配置)",
             s_apikey[0] ? "已设置" : "未设置");

    /* 网络栈 */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                        &wifi_event, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                        &wifi_event, NULL, NULL));

    /* 热点始终开启，保证任何情况下都能配网 */
    wifi_config_t ap = {0};
    strncpy((char *)ap.ap.ssid, AP_SSID, sizeof(ap.ap.ssid) - 1);
    ap.ap.ssid_len = strlen(AP_SSID);
    strncpy((char *)ap.ap.password, AP_PASS, sizeof(ap.ap.password) - 1);
    ap.ap.max_connection = 4;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;

    if (s_has_config) {
        /* 有配置：APSTA —— 一边连目标 WiFi，一边保留热点兜底 */
        wifi_config_t sta = {0};
        strncpy((char *)sta.sta.ssid, s_ssid, sizeof(sta.sta.ssid) - 1);
        strncpy((char *)sta.sta.password, s_pass, sizeof(sta.sta.password) - 1);
        sta.sta.threshold.authmode = s_pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
        ESP_LOGI(TAG, "尝试连接 WiFi: %s（热点 " AP_SSID " 同时可用）", s_ssid);
    } else {
        /* 无配置：纯热点，等用户配网 */
        s_ap_only = true;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
        ESP_LOGI(TAG, "未配置 WiFi。请连接热点 \"%s\"（密码 %s）后打开 http://192.168.4.1/",
                 AP_SSID, AP_PASS);
    }
    ESP_ERROR_CHECK(esp_wifi_start());

    start_http();
    return ESP_OK;
}

/* ---------------------------------------------------------------------------
 * 帧推送
 * ------------------------------------------------------------------------- */
void web_monitor_push_frame(const uint8_t *idx, uint8_t dir,
                            uint16_t w, uint16_t h,
                            int32_t tmax, int32_t tmin,
                            uint32_t fpa, float fps)
{
    s_last_tmax = tmax; s_last_tmin = tmin; s_last_fpa = fpa;
    s_last_fps = fps; s_last_dir = dir; s_last_w = w; s_last_h = h;
    s_frames++;

    if (s_ws_fd < 0 || !s_httpd) return;

    int n = w * h;
    int blen = ((n + 2) / 3) * 4;
    char *b64 = malloc(blen + 1);
    if (!b64) return;
    b64_encode(idx, n, b64);

    int cap = blen + 180;
    char *msg = malloc(cap);
    if (!msg) { free(b64); return; }
    snprintf(msg, cap,
             "{\"evt\":\"frame\",\"w\":%d,\"h\":%d,\"dir\":%d,"
             "\"fps\":%.1f,\"tmax\":%d,\"tmin\":%d,\"fpa\":%lu,\"data\":\"%s\"}",
             w, h, dir, fps, (int)tmax, (int)tmin, (unsigned long)fpa, b64);
    ws_send_text(msg);
    free(msg); free(b64);
}

/* ---------------------------------------------------------------------------
 * 日志转发
 * ------------------------------------------------------------------------- */
int web_monitor_log_vprintf(const char *fmt, va_list ap)
{
    char line[512];
    int len = vsnprintf(line, sizeof(line), fmt, ap);
    if (len < 0) return len;
    while (len > 0 && (line[len-1] == '\n' || line[len-1] == '\r')) line[--len] = 0;

    char *json = malloc(len + 96);
    if (json) {
        int j = 0;
        for (int i = 0; i < len && j < len + 60; i++) {
            if (line[i] == '"' || line[i] == '\\') json[j++] = '\\';
            json[j++] = line[i];
        }
        json[j] = 0;
        char lvl = 'I';
        if (line[0] == 'W') lvl = 'W';
        else if (line[0] == 'E') lvl = 'E';
        char out[640];
        snprintf(out, sizeof(out), "{\"evt\":\"log\",\"level\":\"%c\",\"msg\":\"%s\"}", lvl, json);
        ws_send_text(out);
        free(json);
    }
    return printf("%s\n", line);
}
