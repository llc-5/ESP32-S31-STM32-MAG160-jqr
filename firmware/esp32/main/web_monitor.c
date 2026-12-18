/* ============================================================================
 * 监控网站（三页版）+ 设备配置
 *
 * 设计要点：
 *   1. 网页文件在 SPIFFS：/ (主页) /control (控制) /config (配置)
 *      改网页只需重传文件，不必重编译 C 代码。
 *   2. WiFi 凭据与 AI Key 存 NVS，代码里不出现任何凭据。
 *   3. 无配置时开热点 MAG160-Setup，手机连上去填表。
 *   4. 多客户端：主页面看画面、控制页同时操作，互不踢人（最多 4 个）。
 *
 * 路由：
 *   GET  /            主页面：热像状态摘要 + 日志（热像画面只在本地屏显示）
 *   GET  /control     控制页：继电器 + 电机 + 语音状态
 *   GET  /config      配置页：WiFi + AI Key
 *   GET  /style.css   公共样式
 *   GET  /mag.js      公共脚本
 *   POST /api/config  保存配置（ssid 可留空，只改 AI Key 也能存）
 *   GET  /api/status  状态（含热成像是否在成像 th / fage）
 *   GET  /ws          WebSocket：状态 / ACK / 日志 / 语音（不传帧）
 *   GET  /（星号兜底）  旧地址（/index.html 等）302 回正规路由，
 *                     其余返回带链接和本机 IP 的 404 页
 * ========================================================================== */

#define WEB_USE_MDNS    1          /* 1 = 开 mDNS（http://mag160.local/） */

#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <ctype.h>
#include <stdlib.h>
#include <time.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/stat.h>

#include "lwip/sockets.h"
#include "netinet/tcp.h"
#include "lwip/netdb.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_tls.h"
#include "esp_crt_bundle.h"
#include "esp_sntp.h"
#include <stdlib.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_http_client.h"
#include "lwip/tcp.h"
#include "lwip/netif.h"
#include "lwip/priv/tcp_priv.h"
#include "esp_spiffs.h"
#if WEB_USE_MDNS
#include "mdns.h"
#endif
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "web_monitor.h"
#include "uart_link.h"
#include "cmd_link.h"
#include "link_cmd.h"
#include "audio/voice_ai.h"
#include "audio/board_audio.h"
#include "guard.h"

#define BA_PA_PIN 57   /* NS4150B 使能脚，与 board_audio.c 的 BA_PA_GPIO 一致 */

static const char *TAG = "WEB";

/* ---- NVS 存储 ---- */
#define NVS_NS          "magcfg"
#define KEY_SSID        "ssid"
#define KEY_PASS        "pass"
#define KEY_APIKEY      "apikey"
#define KEY_AIHOST      "aihost"
#define KEY_STATICIP    "sip"        /* 静态 IP：空串 = 用 DHCP */
#define KEY_NAME        "name"       /* 助手称呼（唤醒名 + AI 自我介绍），默认「老傻子」 */
#define NAME_DEFAULT    "老傻子"
#define KEY_USEAI       "useai"      /* 是否启用 AI 语音（1=开 0=关），网页可手动切换，存 NVS */

/* ---- 配网热点 ---- */
#define AP_SSID         "MAG160-Setup"
#define AP_PASS         "mag160setup"
#define HTTP_PORT       80
#define WS_URI          "/ws"
#define WS_MAX_CLIENTS  4

#define SPIFFS_MOUNT    "/spiffs"
#define PATH_INDEX      "/spiffs/index.html"
#define PATH_CONTROL    "/spiffs/control.html"
#define PATH_CONFIG     "/spiffs/config.html"
#define PATH_CSS        "/spiffs/style.css"
#define PATH_JS         "/spiffs/mag.js"
#define PATH_CHAT       "/spiffs/chat.html"
#define PATH_BOOTWAV    "/spiffs/boot.wav"
#define PATH_BOOTWAV_TMP "/spiffs/boot.tmp"

/* 默认 AI 端点（DeepSeek 语音识别），网页上可改 */
#define AI_HOST_DEFAULT "api.deepseek.com"

static int s_ws_fd[WS_MAX_CLIENTS];
static httpd_handle_t s_httpd;
static SemaphoreHandle_t s_ws_lock;
static SemaphoreHandle_t s_chat_lock;

/* ---- WebSocket 发送队列 ----
 * 所有 ws 帧都入队，由单独的 ws_tx 任务统一发。
 * 不能在 ESP_LOG 钩子或 ws_handler 里直接调 httpd_ws_send_frame_async：
 * 实测客户端断开时，httpd 会在自己的任务里打一行 W 日志 → 钩子里重入 httpd 的发送
 * 路径 → 整个 httpd（连带其他任务）卡死，串口再无任何输出。
 * 队列放 PSRAM（只存字符串）；发送时拷进任务的内部 RAM 栈里再发给 lwIP。 */
#define WSQ_SLOTS       32
#define WSQ_LEN         896
static char           *s_wsq;            /* WSQ_SLOTS * WSQ_LEN，PSRAM */
static volatile int    s_wsq_head, s_wsq_tail, s_wsq_cnt;
static SemaphoreHandle_t s_wsq_lock;
static SemaphoreHandle_t s_wsq_sem;

/* 前置声明：对话页的处理器与 JSON 转义在文件靠后的位置实现 */
static esp_err_t api_chat_get(httpd_req_t *req);
static size_t json_escape(const char *in, char *out, size_t cap);

/* 最近一帧状态 */
static int32_t  s_last_tmax, s_last_tmin;
static uint32_t s_last_fpa;
static float    s_last_fps;
static uint8_t  s_last_dir, s_last_w, s_last_h;
static uint32_t s_frames;
static volatile bool s_relay_on;
static volatile uint8_t s_motor;          /* 1 前进 2 后退 3 左转 4 右转 0 停 */

/* 热成像最近一帧的状态摘要：只通过 /api/status 上报「有没有在成像」，
 * 整帧索引图不再传给网页（热像画面只显示在本地 LCD 屏上）。
 * 之前网页 /frame.raw 以 13fps 连续拉 19.2KB/帧 ≈ 250KB/s，把 WiFi 发送队列
 * 长期占满，导致 ASR 上传卡死、页面加载慢。 */
static volatile uint16_t s_fr_w = 160, s_fr_h = 120;
static volatile uint8_t  s_fr_dir;
static volatile int64_t  s_last_frame_us;   /* 最近一帧热像数据到达的时刻；0=还没收到过 */

/* 当前配置 */
static char s_ssid[33];
static char s_pass[65];
static char s_apikey[128];
static char s_aihost[64];
static char s_static_ip[16];       /* 空串 = DHCP；填了就是固定地址（如 192.168.1.200） */
static char s_name[48];            /* 助手称呼，默认 NAME_DEFAULT */
static bool s_use_ai = true;       /* 是否使用 AI 语音（网页开关，存 NVS） */
static bool s_static_applied;      /* 本次上电是否已经切到静态 IP（避免反复切） */
static bool s_sntp_started;        /* SNTP 只启动一次 */
static bool s_has_config;

/* STA 实时状态 */
static char s_ip_str[16] = "0.0.0.0";
static volatile bool s_sta_connected;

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

    sz = sizeof(s_aihost);
    if (nvs_get_str(h, KEY_AIHOST, s_aihost, &sz) != ESP_OK || !s_aihost[0]) {
        strncpy(s_aihost, AI_HOST_DEFAULT, sizeof(s_aihost) - 1);
        s_aihost[sizeof(s_aihost) - 1] = 0;
    }

    sz = sizeof(s_static_ip);
    if (nvs_get_str(h, KEY_STATICIP, s_static_ip, &sz) != ESP_OK) s_static_ip[0] = 0;

    sz = sizeof(s_name);
    if (nvs_get_str(h, KEY_NAME, s_name, &sz) != ESP_OK || !s_name[0]) {
        strncpy(s_name, NAME_DEFAULT, sizeof(s_name) - 1);
        s_name[sizeof(s_name) - 1] = 0;
    }

    {
        uint8_t ua = 1;
        if (nvs_get_u8(h, KEY_USEAI, &ua) == ESP_OK) s_use_ai = (ua != 0);
    }

    nvs_close(h);
    return ok;
}

static esp_err_t cfg_save(const char *ssid, const char *pass,
                          const char *apikey, const char *aihost,
                          const char *staticip, const char *name)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    if (ssid && ssid[0]) nvs_set_str(h, KEY_SSID, ssid);
    if (pass) nvs_set_str(h, KEY_PASS, pass);
    if (apikey) nvs_set_str(h, KEY_APIKEY, apikey);
    if (aihost && aihost[0]) nvs_set_str(h, KEY_AIHOST, aihost);
    /* 静态 IP：传进来的是空串就删掉键，回到 DHCP */
    if (staticip) {
        if (staticip[0]) nvs_set_str(h, KEY_STATICIP, staticip);
        else             nvs_erase_key(h, KEY_STATICIP);
    }
    if (name) nvs_set_str(h, KEY_NAME, name[0] ? name : NAME_DEFAULT);
    err = nvs_commit(h);
    nvs_close(h);
    return err;
}

/* ---------------------------------------------------------------------------
 * 静态 IP
 *   s_static_ip 为空 -> DHCP（默认）
 *   填了 x.x.x.y    -> 停掉 DHCP 客户端，写死地址；掩码固定 255.255.255.0，
 *                     网关取同网段 x.x.x.1，DNS 也指到网关（家用路由基本都这样）
 *   改完必须重新 connect，网卡才会用新地址重新拿 ARP/路由。
 * ------------------------------------------------------------------------- */
static void wifi_apply_ip(void)
{
    esp_netif_t *nif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!nif) {
        ESP_LOGW(TAG, "拿不到 STA 网卡句柄，静态 IP 未生效");
        return;
    }

    if (!s_static_ip[0]) {
        esp_netif_dhcpc_start(nif);       /* 已经是 start 状态会返回错误，忽略即可 */
        ESP_LOGI(TAG, "IP 模式: DHCP");
        return;
    }

    esp_ip4_addr_t ip = {0};
    if (esp_netif_str_to_ip4(s_static_ip, &ip) != ESP_OK) {
        ESP_LOGW(TAG, "静态 IP 格式不对: %s，回退 DHCP", s_static_ip);
        s_static_ip[0] = 0;
        esp_netif_dhcpc_start(nif);
        return;
    }

    /* 网关：把最后一段换成 1，例如 192.168.1.200 -> 192.168.1.1 */
    char gw[16];
    strncpy(gw, s_static_ip, sizeof(gw) - 1);
    gw[sizeof(gw) - 1] = 0;
    char *dot = strrchr(gw, '.');
    if (dot) { dot[1] = '1'; dot[2] = 0; }

    esp_netif_dhcpc_stop(nif);
    esp_netif_ip_info_t info = {0};
    info.ip = ip;
    esp_netif_str_to_ip4("255.255.255.0", (esp_ip4_addr_t *)&info.netmask);
    esp_netif_str_to_ip4(gw, (esp_ip4_addr_t *)&info.gw);

    esp_err_t err = esp_netif_set_ip_info(nif, &info);
    ESP_LOGI(TAG, "IP 模式: 静态 %s / 网关 %s -> %s",
             s_static_ip, gw, err == ESP_OK ? "已生效" : esp_err_to_name(err));

    esp_netif_dns_info_t dns = {0};
    dns.ip.type = ESP_IPADDR_TYPE_V4;
    dns.ip.u_addr.ip4.addr = info.gw.addr;
    esp_netif_set_dns_info(nif, ESP_NETIF_DNS_MAIN, &dns);
}

/* 延迟切换网络：先让 HTTP 响应发出去，再动网卡。
 * 换 SSID / 换静态 IP 都会重建这条件 TCP 连接，如果先切，
 * 网页那边只会看到「保存失败」，实际上配置已经存好了。 */
static void wifi_switch_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(400));

    s_sta_connected = false;
    strcpy(s_ip_str, "0.0.0.0");

    /* 这里不直接套静态 IP：换网络时不知道新网段，先按 DHCP 连上，
     * 再由 IP_EVENT_STA_GOT_IP 里 same_subnet24 判断要不要切。
     * 这样换到一个网段不同的 WiFi 时，静态 IP 只会「不生效」而不会导致失联。 */
    s_static_applied = false;

    if (s_has_config) {
        wifi_config_t sta = {0};
        strncpy((char *)sta.sta.ssid, s_ssid, sizeof(sta.sta.ssid) - 1);
        strncpy((char *)sta.sta.password, s_pass, sizeof(sta.sta.password) - 1);
        sta.sta.threshold.authmode = s_pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        esp_wifi_set_mode(WIFI_MODE_APSTA);
        esp_wifi_set_config(WIFI_IF_STA, &sta);
    }

    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_wifi_connect();
    ESP_LOGI(TAG, "网络已切换: ssid=%s ip=%s，热点 " AP_SSID " 仍可用",
             s_ssid, s_static_ip[0] ? s_static_ip : "DHCP");

    vTaskDelete(NULL);
}

/* 比较两个点分地址的前三段是否相同（"192.168.1.119" 与 "192.168.1.200" -> true） */
static bool same_subnet24(const char *a, const char *b)
{
    int dots = 0;
    for (size_t i = 0; a[i] && b[i]; i++) {
        if (a[i] != b[i]) return false;
        if (a[i] == '.') {
            if (++dots == 3) return true;
        }
    }
    return false;
}

/* ---------------------------------------------------------------------------
 * WebSocket 多客户端广播
 * ------------------------------------------------------------------------- */
static void ws_slot_del(int i)
{
    s_ws_fd[i] = -1;
}

/* 真正往 socket 发一帧：只在 ws_tx 任务里调用（见下方 ws_tx_task） */
static void ws_send_text_sync(const char *s)
{
    if (!s_httpd) return;

    /* 只发给 httpd 现在确实还认的 fd：客户端断开后槽位里留的旧 fd 不碰 */
    int fds[WS_MAX_CLIENTS];
    size_t nf = WS_MAX_CLIENTS;
    if (httpd_get_client_list(s_httpd, &nf, fds) != ESP_OK) nf = 0;

    xSemaphoreTake(s_ws_lock, portMAX_DELAY);
    httpd_ws_frame_t f = {
        .final = true, .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)s, .len = strlen(s),
    };
    for (int i = 0; i < WS_MAX_CLIENTS; i++) {
        if (s_ws_fd[i] < 0) continue;
        bool alive = false;
        for (size_t k = 0; k < nf; k++) {
            if (fds[k] == s_ws_fd[i]) { alive = true; break; }
        }
        if (!alive) { ws_slot_del(i); continue; }
        if (httpd_ws_send_frame_async(s_httpd, s_ws_fd[i], &f) != ESP_OK) {
            ws_slot_del(i);            /* 对端已关，直接踢掉，避免反复报错 */
        }
    }
    xSemaphoreGive(s_ws_lock);
}

/* 入队即可，调用者（日志钩子 / ws_handler / 语音任务）不会被 socket 发送阻塞 */
static void ws_send_text(const char *s)
{
    if (!s || !s[0] || !s_wsq || !s_wsq_lock) return;
    if (xSemaphoreTake(s_wsq_lock, pdMS_TO_TICKS(20)) != pdTRUE) return;
    if (s_wsq_cnt >= WSQ_SLOTS) {
        /* 满了丢最旧的一条，保证最新消息（对话/语音）能出去 */
        s_wsq_tail = (s_wsq_tail + 1) % WSQ_SLOTS;
        s_wsq_cnt--;
    }
    char *dst = s_wsq + (size_t)s_wsq_head * WSQ_LEN;
    strncpy(dst, s, WSQ_LEN - 1);
    dst[WSQ_LEN - 1] = 0;
    s_wsq_head = (s_wsq_head + 1) % WSQ_SLOTS;
    s_wsq_cnt++;
    xSemaphoreGive(s_wsq_lock);
    if (s_wsq_sem) xSemaphoreGive(s_wsq_sem);
}

/* 唯一的 WebSocket 发送任务 */
static void ws_tx_task(void *arg)
{
    static char local[WSQ_LEN];     /* 栈在内部 RAM，发给 lwIP 的缓冲必须是内部 RAM */
    for (;;) {
        if (xSemaphoreTake(s_wsq_sem, portMAX_DELAY) != pdTRUE) continue;
        xSemaphoreTake(s_wsq_lock, portMAX_DELAY);
        if (s_wsq_cnt <= 0) { xSemaphoreGive(s_wsq_lock); continue; }
        memcpy(local, s_wsq + (size_t)s_wsq_tail * WSQ_LEN, WSQ_LEN);
        s_wsq_tail = (s_wsq_tail + 1) % WSQ_SLOTS;
        s_wsq_cnt--;
        xSemaphoreGive(s_wsq_lock);
        ws_send_text_sync(local);
    }
}

static void ws_slot_add(int fd)
{
    xSemaphoreTake(s_ws_lock, portMAX_DELAY);
    for (int i = 0; i < WS_MAX_CLIENTS; i++) {
        if (s_ws_fd[i] == fd) { xSemaphoreGive(s_ws_lock); return; }
    }
    for (int i = 0; i < WS_MAX_CLIENTS; i++) {
        if (s_ws_fd[i] < 0) { s_ws_fd[i] = fd; break; }
    }
    xSemaphoreGive(s_ws_lock);
}

static int ws_client_count(void)
{
    int n = 0;
    for (int i = 0; i < WS_MAX_CLIENTS; i++) if (s_ws_fd[i] >= 0) n++;
    return n;
}

static void send_status(void)
{
    char buf[620];
    snprintf(buf, sizeof(buf),
             "{\"evt\":\"status\",\"connected\":true,\"relay\":%d,\"motor\":%d,"
             "\"fps\":%.1f,\"tmax\":%d,\"tmin\":%d,\"fpa\":%lu,"
             "\"w\":%d,\"h\":%d,\"dir\":%d,\"frames\":%lu,"
             "\"ssid\":\"%s\",\"ip\":\"%s\",\"wifi\":%d,\"key\":%d,\"ai\":%d}",
             s_relay_on ? 1 : 0, s_motor, s_last_fps,
             (int)s_last_tmax, (int)s_last_tmin, (unsigned long)s_last_fpa,
             s_last_w, s_last_h, s_last_dir, (unsigned long)s_frames,
             s_has_config ? s_ssid : "", s_ip_str,
             s_sta_connected ? 1 : 0, s_apikey[0] ? 1 : 0,
             (s_sta_connected && s_apikey[0]) ? 1 : 0);
    ws_send_text(buf);
}

/* ---------------------------------------------------------------------------
 * 静态文件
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
    size_t n, total = 0;
    int chunks = 0;
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
        esp_err_t e = httpd_resp_send_chunk(req, buf, (ssize_t)n);
        if (e != ESP_OK) {
            ESP_LOGW(TAG, "发送中断 %s: 第 %d 块（已发 %u 字节）err=%s",
                     path, chunks, (unsigned)total, esp_err_to_name(e));
            fclose(f);
            return ESP_FAIL;
        }
        total += n;
        chunks++;
    }
    fclose(f);
    httpd_resp_send_chunk(req, NULL, 0);
    ESP_LOGI(TAG, "已发送 %s: %u 字节 / %d 块", path, (unsigned)total, chunks);
    return ESP_OK;
}

static esp_err_t index_handler(httpd_req_t *req)
{
    return send_file(req, PATH_INDEX, "text/html; charset=utf-8");
}
static esp_err_t control_handler(httpd_req_t *req)
{
    return send_file(req, PATH_CONTROL, "text/html; charset=utf-8");
}
static esp_err_t config_handler(httpd_req_t *req)
{
    return send_file(req, PATH_CONFIG, "text/html; charset=utf-8");
}
static esp_err_t chat_handler(httpd_req_t *req)
{
    return send_file(req, PATH_CHAT, "text/html; charset=utf-8");
}
/* 试听：只是置标志让语音任务去播，这里立刻回 200，不阻塞 HTTP */
static esp_err_t api_say_get(httpd_req_t *req)
{
    voice_ai_say_cfg_done();
    voice_play_stat_t ps;
    voice_ai_play_stat(&ps);
    char buf[192];
    snprintf(buf, sizeof(buf),
             "{\"ok\":1,\"say\":\"配置完成咯\",\"done\":%d,\"blocks\":%d,\"fail\":%d,\"ms\":%d,\"busy\":%d}",
             ps.done, ps.blocks, ps.fail, ps.ms, ps.busy);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}
/* ASR 上传自测：/api/asrtest 发起（异步，在语音任务里跑），/api/asrtest?r=1 取结果。
 * 用内置「早上好」PCM 走真实的 cloud_asr 上传，不开麦也能验证识别链路。 */
static esp_err_t api_asrtest_get(httpd_req_t *req)
{
    char qs[32] = {0};
    bool want_result = false;
    if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) {
        char v[8] = {0};
        if (httpd_query_key_value(qs, "r", v, sizeof(v)) == ESP_OK && v[0] == '1') {
            want_result = true;
        }
    }
    char buf[320];
    if (!want_result) {
        bool started = voice_ai_asr_test_ask();
        snprintf(buf, sizeof(buf), "{\"started\":%d}", started ? 1 : 0);
    } else {
        char txt[160] = {0};
        int rc = voice_ai_asr_test_result(txt, sizeof(txt));
        /* 文本里可能有引号/反斜杠，转义后再拼 JSON */
        char esc[280];
        size_t j = 0;
        for (size_t i = 0; txt[i] && j + 6 < sizeof(esc); i++) {
            unsigned char c = (unsigned char)txt[i];
            if (c == '"' || c == '\\') { esc[j++] = '\\'; esc[j++] = (char)c; }
            else if (c == '\n') { esc[j++] = '\\'; esc[j++] = 'n'; }
            else if (c < 0x20) { esc[j++] = ' '; }
            else esc[j++] = (char)c;
        }
        esc[j] = '\0';
        snprintf(buf, sizeof(buf), "{\"rc\":%d,\"text\":\"%s\"}", rc, esc);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* 音量：GET /api/volume?v=60 设置并保存；不传 v 或 ?r=1 只读当前值 */
static esp_err_t api_volume_get(httpd_req_t *req)
{
    char q[24] = {0}, v[8] = {0};
    int vol = voice_ai_volume_get();
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "v", v, sizeof(v)) == ESP_OK) {
        int nv = atoi(v);
        vol = voice_ai_volume_set(nv);
    }
    char buf[48];
    snprintf(buf, sizeof(buf), "{\"vol\":%d}", vol);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* ---- 开机提示音：网页直接上传音频，浏览器转成 16k 单声道 WAV 后 POST 过来 ----
 * GET  /api/bootwav          查询当前是否已有自定义提示音 {exists,size}
 * GET  /api/bootwav?reset=1  删掉自定义，回到内置「早上好」
 * POST /api/bootwav          body = WAV（RIFF/WAVE），写入 /spiffs/boot.wav
 * GET  /api/bootplay         立刻在喇叭里试听当前开机提示音 */
static esp_err_t api_bootwav_get(httpd_req_t *req)
{
    char q[24] = {0}, v[8] = {0};
    bool reset = false;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "reset", v, sizeof(v)) == ESP_OK && v[0] == '1') {
        reset = true;
    }
    if (reset) {
        remove(PATH_BOOTWAV);
        ESP_LOGI(TAG, "已删除自定义开机提示音，恢复内置「早上好」");
    }
    struct stat st;
    long sz = 0;
    if (stat(PATH_BOOTWAV, &st) == 0) sz = (long)st.st_size;
    char buf[64];
    snprintf(buf, sizeof(buf), "{\"exists\":%d,\"size\":%ld}", sz > 0 ? 1 : 0, sz);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

static esp_err_t api_bootwav_post(httpd_req_t *req)
{
    char out[96];
    int len = req->content_len;

    char *buf = malloc(2048);
    FILE *f = NULL;
    bool ok = false;
    int got = 0;

    if (buf == NULL) {
        snprintf(out, sizeof(out), "{\"ok\":0,\"err\":\"nomem\"}");
        goto reply;
    }
    if (len < 44 || len > 960000) {
        snprintf(out, sizeof(out), "{\"ok\":0,\"err\":\"size %d (need 44..960000 bytes)\"}", len);
        goto reply;
    }
    f = fopen(PATH_BOOTWAV_TMP, "wb");
    if (f == NULL) {
        snprintf(out, sizeof(out), "{\"ok\":0,\"err\":\"open tmp failed (spiffs full?)\"}");
        goto reply;
    }
    bool hdr_ok = false;
    while (got < len) {
        int want = (len - got > 2048) ? 2048 : (len - got);
        int r = httpd_req_recv(req, buf, want);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) break;
        if (got == 0 && r >= 12) {
            hdr_ok = (memcmp(buf, "RIFF", 4) == 0 && memcmp(buf + 8, "WAVE", 4) == 0);
        }
        if (fwrite(buf, 1, (size_t)r, f) != (size_t)r) break;
        got += r;
    }
    fclose(f);
    f = NULL;

    if (got != len || !hdr_ok) {
        remove(PATH_BOOTWAV_TMP);
        snprintf(out, sizeof(out), "{\"ok\":0,\"err\":\"%s\"}",
                 hdr_ok ? "recv incomplete" : "not a WAV file");
        goto reply;
    }
    remove(PATH_BOOTWAV);
    if (rename(PATH_BOOTWAV_TMP, PATH_BOOTWAV) != 0) {
        remove(PATH_BOOTWAV_TMP);
        snprintf(out, sizeof(out), "{\"ok\":0,\"err\":\"rename failed\"}");
        goto reply;
    }
    ok = true;
    ESP_LOGI(TAG, "开机提示音已更新：%d 字节（/spiffs/boot.wav）", len);
    snprintf(out, sizeof(out), "{\"ok\":1,\"size\":%d}", len);

reply:
    if (f) fclose(f);
    if (buf) free(buf);
    (void)ok;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, out);
    return ESP_OK;
}

static esp_err_t api_bootplay_get(httpd_req_t *req)
{
    bool started = voice_ai_play_boot();
    char buf[48];
    snprintf(buf, sizeof(buf), "{\"ok\":%d}", started ? 1 : 0);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* AI 开关：GET /api/useai?on=1/0 设置并保存；不带参数只读当前值 */
static esp_err_t api_useai_get(httpd_req_t *req)
{
    char q[24] = {0}, v[8] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "on", v, sizeof(v)) == ESP_OK && v[0]) {
        bool on = (v[0] == '1');
        s_use_ai = on;
        nvs_handle_t h;
        if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u8(h, KEY_USEAI, on ? 1 : 0);
            nvs_commit(h);
            nvs_close(h);
        }
        ESP_LOGI(TAG, "AI 语音已手动%s（存 NVS）", on ? "开启" : "关闭");
    }
    char buf[32];
    snprintf(buf, sizeof(buf), "{\"on\":%d}", s_use_ai ? 1 : 0);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* 音频通路诊断：pa=1 才说明功放使能脚真的拉高了。
 * 带 ?lv=0/1 时先设置该电平，用来判断高有效还是低有效。 */
static esp_err_t api_audio_get(httpd_req_t *req)
{
    char q[16] = {0};
    int lv = -1;
    if (httpd_req_get_url_query_len(req) > 0) {
        httpd_req_get_url_query_str(req, q, sizeof(q));
        char v[4] = {0};
        if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
            httpd_query_key_value(q, "lv", v, sizeof(v)) == ESP_OK) {
            lv = atoi(v);
        }
    }
    esp_err_t set_ret = ESP_OK;
    if (lv == 0 || lv == 1) {
        set_ret = ba_pa_set(lv);
    }
    char buf[256];
    int pa = ba_pa_level();
    uint8_t r31 = 0, r32 = 0, r01 = 0;
    int e31 = ba_codec_reg(0x31, &r31);   /* bit5=DAC 静音 */
    int e32 = ba_codec_reg(0x32, &r32);   /* DAC 数字音量 */
    int e01 = ba_codec_reg(0x01, &r01);   /* 时钟管理：非零才说明 codec 真的在跑 */
    int sv  = voice_ai_volume_get();      /* 只读当前设定，不再强制写 100 */
    snprintf(buf, sizeof(buf),
             "{\"ready\":%d,\"pa\":%d,\"want\":%d,\"set_ok\":%d,\"pa_pin\":%d,"
             "\"reg31\":%u,\"err31\":%d,\"mute\":%d,\"vol32\":%u,\"err32\":%d,"
             "\"reg01\":%u,\"err01\":%d,\"setvol\":%d}",
             (int)ba_ready(), pa, lv, (int)(set_ret == ESP_OK), BA_PA_PIN,
             (unsigned)r31, e31, (int)((r31 >> 5) & 1), (unsigned)r32, e32,
             (unsigned)r01, e01, sv);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}
static esp_err_t css_handler(httpd_req_t *req)
{
    return send_file(req, PATH_CSS, "text/css; charset=utf-8");
}
static esp_err_t js_handler(httpd_req_t *req)
{
    return send_file(req, PATH_JS, "application/javascript; charset=utf-8");
}

static esp_err_t favicon_handler(httpd_req_t *req)
{
    httpd_resp_set_status(req, "204 No Content");
    httpd_resp_send(req, NULL, 0);
    return ESP_OK;
}

/* 实时状态：配网页保存后靠它拿到设备新 IP */
static esp_err_t api_status_get(httpd_req_t *req)
{
    char buf[1280];
    char gj[512];
    guard_event_json(gj, sizeof(gj));
    /* th/fage：热成像是否在成像。th=1 表示最近 3 秒内收到过新帧；fage=距最近一帧的秒数（-1=从没收到） */
    int fage = -1;
    int th = 0;
    if (s_last_frame_us > 0) {
        fage = (int)((esp_timer_get_time() - s_last_frame_us) / 1000000);
        th = (fage <= 3) ? 1 : 0;
    }
    snprintf(buf, sizeof(buf),
             "{\"sta\":%d,\"ip\":\"%s\",\"ssid\":\"%s\",\"wifi\":%d,"
             "\"key\":%d,\"ai\":%d,\"host\":\"%s\",\"relay\":%d,\"motor\":%d,"
             "\"fps\":%.1f,\"tmax\":%d,\"tmin\":%d,\"fpa\":%lu,"
             "\"w\":%d,\"h\":%d,\"dir\":%d,\"frames\":%lu,\"th\":%d,\"fage\":%d,\"sip\":\"%s\",\"vol\":%d,\"name\":\"%s\",\"useai\":%d,"
             "\"locked\":%d,\"guard\":%s}",
             s_sta_connected ? 1 : 0, s_ip_str,
             s_has_config ? s_ssid : "",
             s_sta_connected ? 1 : 0, s_apikey[0] ? 1 : 0,
             (s_sta_connected && s_apikey[0]) ? 1 : 0,
             s_aihost, guard_relay_on() ? 1 : 0, s_motor,
             s_last_fps, (int)s_last_tmax, (int)s_last_tmin,
             (unsigned long)s_last_fpa, s_last_w, s_last_h, s_last_dir,
             (unsigned long)s_frames, th, fage, s_static_ip, voice_ai_volume_get(), s_name,
             s_use_ai ? 1 : 0,
             guard_locked() ? 1 : 0, gj);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* ---- 过热保护接口 ---- */
static esp_err_t api_guard_get(httpd_req_t *req)
{
    char buf[640];
    guard_event_json(buf, sizeof(buf));
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* POST /api/guard/reset：人工解除过热锁定 → 喇叭问「是否上电」 */
static esp_err_t api_guard_reset_post(httpd_req_t *req)
{
    guard_reset();
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, "{\"ok\":1,\"locked\":0,\"ask\":\"是否上电\"}");
    return ESP_OK;
}

/* GET /api/guard/img?t=base|now：返回 TF/SPIFFS 里存的热像 PNG 快照 */
static esp_err_t api_guard_img_get(httpd_req_t *req)
{
    char qs[48] = {0};
    char t[12] = "now";
    if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) {
        char v[12];
        if (httpd_query_key_value(qs, "t", v, sizeof(v)) == ESP_OK) {
            strncpy(t, v, sizeof(t) - 1);
        }
    }
    const char *path = guard_img_path(strcmp(t, "base") == 0);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return send_file(req, path, "image/png");
}

static int jint(const char *js, const char *key, int def)
{
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(js, pat);
    if (!p) return def;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != ':') return def;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    return atoi(p);
}

/* POST /api/guard/thr：{"tw":700,"tc":900,"wms":3000,"cn":2}
 * tw/tc 单位 0.1℃（700=70.0℃），存 NVS 重启保持 */
static esp_err_t api_guard_thr_post(httpd_req_t *req)
{
    char body[256];
    int len = req->content_len;
    if (len <= 0 || len >= (int)sizeof(body)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad length");
        return ESP_FAIL;
    }
    int got = 0;
    while (got < len) {
        int r = httpd_req_recv(req, body + got, len - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) return ESP_FAIL;
        got += r;
    }
    body[got] = '\0';

    int tw  = jint(body, "tw",  -1);
    int tc  = jint(body, "tc",  -1);
    int wms = jint(body, "wms", -1);
    int cn  = jint(body, "cn",  -1);
    if (tw < 0 || tc < 0 || wms < 0 || cn < 0) {
        httpd_resp_set_type(req, "application/json; charset=utf-8");
        httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"字段缺失\"}");
        return ESP_OK;
    }
    guard_set_cfg(tw, tc, wms, cn);

    int a, b, c, d;
    guard_get_cfg(&a, &b, &c, &d);
    char out[160];
    snprintf(out, sizeof(out), "{\"ok\":1,\"tw\":%d,\"tc\":%d,\"wms\":%d,\"cn\":%d}", a, b, c, d);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_sendstr(req, out);
    return ESP_OK;
}

/* ---- 轻量 JSON 字段提取（IDF 6.1 不带 cJSON）---- */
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
    char body[640];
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

    char ssid[64] = {0}, pass[80] = {0}, key[160] = {0}, host[80] = {0}, sip[24] = {0};
    char name[48] = {0};
    bool has_sip = false;
    json_get_str(body, "ssid", ssid, sizeof(ssid));        /* 可留空：只改 Key */
    json_get_str(body, "password", pass, sizeof(pass));
    json_get_str(body, "api_key", key, sizeof(key));
    json_get_str(body, "ai_host", host, sizeof(host));
    has_sip = json_get_str(body, "static_ip", sip, sizeof(sip));   /* 空串 = 回到 DHCP */
    bool has_name = json_get_str(body, "name", name, sizeof(name));

    if (strlen(ssid) > 32 || strlen(pass) > 64 ||
        strlen(key) > 127 || strlen(host) > 63 || strlen(sip) > 15) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too long");
        return ESP_FAIL;
    }
    /* 称呼：1~40 字节（中文约 13 个字），空串 = 恢复默认「老傻子」 */
    if (has_name && strlen(name) > 40) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "name too long");
        return ESP_FAIL;
    }
    if (sip[0]) {
        esp_ip4_addr_t tmp = {0};
        if (esp_netif_str_to_ip4(sip, &tmp) != ESP_OK) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad static ip");
            return ESP_FAIL;
        }
        /* 只有「当前还是 DHCP」时校验网段：此时拿到的地址才是路由器真实网段。
         * 如果当前已经是静态 IP，就不校验 —— 否则一旦填错网段，用户连改回来的机会都没有。 */
        if (s_sta_connected && !s_static_ip[0] && strcmp(s_ip_str, "0.0.0.0") != 0) {
            char cur[16];
            strncpy(cur, s_ip_str, sizeof(cur) - 1);
            cur[sizeof(cur) - 1] = 0;
            char want[16];
            strncpy(want, sip, sizeof(want) - 1);
            want[sizeof(want) - 1] = 0;
            char *c1 = strrchr(cur, '.');  if (c1) *c1 = 0;      /* 192.168.1 */
            char *c2 = strrchr(want, '.'); if (c2) *c2 = 0;
            if (strcmp(cur, want) != 0) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                    "static ip not in current subnet");
                return ESP_FAIL;
            }        }
    }
    if (!ssid[0] && !key[0] && !host[0] && !key[0] && !has_sip && !has_name) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "nothing to save");
        return ESP_FAIL;
    }

    /* 密码只在「换了 SSID」时才写：否则页面上密码框是空的（不回显），
     * 一存就把已存密码清成空串，设备再也连不上路由器。
     * 换 SSID 且密码留空 = 明确表示要连开放网络。 */
    esp_err_t err = cfg_save(ssid[0] ? ssid : NULL,
                             ssid[0] ? pass : NULL,
                             key, host[0] ? host : NULL,
                             has_sip ? sip : NULL,
                             has_name ? name : NULL);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "nvs save failed");
        return ESP_FAIL;
    }

    /* 更新内存副本（供 /api/status 回显、语音模块读取） */
    if (ssid[0]) {
        strncpy(s_ssid, ssid, sizeof(s_ssid) - 1);
        s_ssid[sizeof(s_ssid) - 1] = 0;
        strncpy(s_pass, pass, sizeof(s_pass) - 1);
        s_pass[sizeof(s_pass) - 1] = 0;
        s_has_config = true;
    }
    if (key[0]) {
        strncpy(s_apikey, key, sizeof(s_apikey) - 1);
        s_apikey[sizeof(s_apikey) - 1] = 0;
    }
    if (host[0]) {
        strncpy(s_aihost, host, sizeof(s_aihost) - 1);
        s_aihost[sizeof(s_aihost) - 1] = 0;
    }
    if (has_sip) {
        strncpy(s_static_ip, sip, sizeof(s_static_ip) - 1);
        s_static_ip[sizeof(s_static_ip) - 1] = 0;
    }
    if (has_name) {
        strncpy(s_name, name[0] ? name : NAME_DEFAULT, sizeof(s_name) - 1);
        s_name[sizeof(s_name) - 1] = 0;
    }

    /* 改了 WiFi 名或 IP 方式：先回响应，再交给后台任务切网络（否则这条连接会被切断） */
    bool need_switch = (ssid[0] != 0) || has_sip;

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, "saved");
    ESP_LOGI(TAG, "配置已保存: ssid=%s key=%s host=%s sip=%s name=%s",
             ssid[0] ? ssid : "(未改)", key[0] ? "已设置" : "(未改)", s_aihost,
             s_static_ip[0] ? s_static_ip : "(DHCP)", s_name);

    if (need_switch) {
        xTaskCreate(wifi_switch_task, "wifi_switch", 3072, NULL, 4, NULL);
    }
    return ESP_OK;
}

/* ---------------------------------------------------------------------------
 * 命令执行：网页 / 语音共用一个入口
 * ------------------------------------------------------------------------- */
static void do_ack(const char *name, esp_err_t e, uint8_t result)
{
    bool ok = (e == ESP_OK && result == CMD_RESULT_OK);
    char ack[110];
    snprintf(ack, sizeof(ack), "{\"evt\":\"ack\",\"cmd\":\"%s\",\"result\":%d}",
             name, ok ? 0 : 1);
    ws_send_text(ack);
}

static bool exec_cmd(const char *name, uint8_t cmd, uint8_t arg)
{
    uint8_t result = 0xff;
    esp_err_t e = cmd_link_send_arg(cmd, arg, &result);
    do_ack(name, e, result);
    return (e == ESP_OK && result == CMD_RESULT_OK);
}

/* WebSocket */
static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        int fd = httpd_req_to_sockfd(req);
        ws_slot_add(fd);
        ESP_LOGI(TAG, "WebSocket 握手 fd=%d（在线 %d）", fd, ws_client_count());
        return ESP_OK;
    }

    httpd_ws_frame_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    esp_err_t err = httpd_ws_recv_frame(req, &pkt, 0);
    if (err != ESP_OK) return err;
    if (pkt.len == 0) pkt.len = 1;
    if (pkt.len > 256) pkt.len = 256;
    uint8_t *buf = calloc(1, pkt.len + 1);
    if (!buf) return ESP_ERR_NO_MEM;
    pkt.payload = buf;
    err = httpd_ws_recv_frame(req, &pkt, pkt.len);
    if (err != ESP_OK) { free(buf); return err; }

    ws_slot_add(httpd_req_to_sockfd(req));
    char *txt = (char *)buf;

    if (strstr(txt, "relay_on")) {
        bool locked = guard_locked();
        bool ok = locked ? false : guard_set_relay(true);
        s_relay_on = guard_relay_on();
        char ack[128];
        snprintf(ack, sizeof(ack),
                 "{\"evt\":\"ack\",\"cmd\":\"relay_on\",\"result\":%d,\"locked\":%d}",
                 ok ? 0 : 1, locked ? 1 : 0);
        ws_send_text(ack);
    } else if (strstr(txt, "relay_off")) {
        bool ok = guard_set_relay(false);
        s_relay_on = guard_relay_on();
        do_ack("relay_off", ok ? ESP_OK : ESP_FAIL, ok ? CMD_RESULT_OK : 1);
    } else if (strstr(txt, "guard_reset")) {
        guard_reset();
        ws_send_text("{\"evt\":\"ack\",\"cmd\":\"guard_reset\",\"result\":0}");
    } else if (strstr(txt, "motor_fwd")) {
        if (exec_cmd("motor_fwd", CMD_MOTOR_FWD, 0)) s_motor = 1;
    } else if (strstr(txt, "motor_back")) {
        if (exec_cmd("motor_back", CMD_MOTOR_BACK, 0)) s_motor = 2;
    } else if (strstr(txt, "motor_left")) {
        if (exec_cmd("motor_left", CMD_MOTOR_LEFT, 0)) s_motor = 3;
    } else if (strstr(txt, "motor_right")) {
        if (exec_cmd("motor_right", CMD_MOTOR_RIGHT, 0)) s_motor = 4;
    } else if (strstr(txt, "motor_stop")) {
        if (exec_cmd("motor_stop", CMD_MOTOR_STOP, 0)) s_motor = 0;
    } else if (strstr(txt, "status")) {
        send_status();
    }
    free(buf);
    return ESP_OK;
}

/* 手动跑一轮 AI 对话：/api/ai?q=你好
 * 不经过麦克风，直接测「LLM 回答 + TTS 播报」这段链路，用来判断到底是
 * 识别（听）坏了还是播报（说）坏了。不带 q 时用一句固定的测试语。 */
static esp_err_t api_ai_get(httpd_req_t *req)
{
    char q[160] = "";
    size_t qlen = httpd_req_get_url_query_len(req) + 1;
    bool started = false;

    if (qlen > 1 && qlen < 256) {
        char *qs = malloc(qlen);
        if (qs) {
            if (httpd_req_get_url_query_str(req, qs, qlen) == ESP_OK) {
                char v[160];
                if (httpd_query_key_value(qs, "q", v, sizeof(v)) == ESP_OK) {
                    /* URL 里是 UTF-8 百分号编码，网页那边用 encodeURIComponent 发过来 */
                    size_t o = 0;
                    for (size_t i = 0; v[i] && o + 1 < sizeof(q); i++) {
                        if (v[i] == '%' && isxdigit((unsigned char)v[i + 1]) &&
                            isxdigit((unsigned char)v[i + 2])) {
                            char h[3] = { v[i + 1], v[i + 2], 0 };
                            q[o++] = (char)strtol(h, NULL, 16);
                            i += 2;
                        } else if (v[i] == '+') {
                            q[o++] = ' ';
                        } else {
                            q[o++] = v[i];
                        }
                    }
                    q[o] = 0;
                }
            }
            free(qs);
        }
    }

    if (q[0] == 0) {
        snprintf(q, sizeof(q), "你好，用一句话介绍一下你自己");
    }
    if (!web_monitor_use_ai()) {
        httpd_resp_set_type(req, "application/json; charset=utf-8");
        httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"AI 已手动关闭\"}");
        return ESP_OK;
    }
    if (!web_monitor_wifi_connected() || !web_monitor_ai_configured()) {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"ok\":0,\"err\":\"未联网或未配置 Key\"}");
        return ESP_OK;
    }

    started = voice_ai_ask(q);

    char esc[400];
    json_escape(q, esc, sizeof(esc));
    char buf[512];
    snprintf(buf, sizeof(buf), "{\"ok\":%d,\"q\":\"%s\"}", started ? 1 : 0, esc);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* 网络分层诊断：/api/net?h=api.deepseek.com
 * 分三步各自报结果，用来定位到底是 DNS、TCP 还是 TLS 出问题：
 *   dns  = getaddrinfo 返回码（0 才对），并列出解析到的 IP
 *   tcp  = 连 443 端口的结果（0 才对）和耗时
 * 之前 HTTPS 一直卡在握手，需要这种分层结果才能判断是路由器拦了还是证书问题。 */
static esp_err_t api_net_get(httpd_req_t *req)
{
    char host[96] = "api.deepseek.com";
    char qs[192];

    if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) {
        char v[96];
        if (httpd_query_key_value(qs, "h", v, sizeof(v)) == ESP_OK && v[0]) {
            strncpy(host, v, sizeof(host) - 1);
            host[sizeof(host) - 1] = 0;
        }
    }

    struct addrinfo hints;
    struct addrinfo *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;

    int dns = getaddrinfo(host, "443", &hints, &res);

    char ip[32] = "";
    int tcp = -1;
    int ms = -1;
    if (dns == 0 && res != NULL) {
        struct sockaddr_in *sa = (struct sockaddr_in *)res->ai_addr;
        snprintf(ip, sizeof(ip), IPSTR, IP2STR((esp_ip4_addr_t *)&sa->sin_addr));

        int s = socket(AF_INET, SOCK_STREAM, 0);
        if (s >= 0) {
            int64_t t0 = esp_timer_get_time();
            tcp = connect(s, res->ai_addr, res->ai_addrlen);
            ms = (int)((esp_timer_get_time() - t0) / 1000);
            close(s);
        }
        freeaddrinfo(res);
    }

    char buf[320];
    time_t now = time(NULL);
    struct tm tmv;
    char ts[32] = "";
    localtime_r(&now, &tmv);
    strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tmv);

    snprintf(buf, sizeof(buf),
             "{\"host\":\"%s\",\"dns\":%d,\"ip\":\"%s\",\"tcp\":%d,\"ms\":%d,"
             "\"net\":%d,\"heap\":%u,\"time\":\"%s\"}",
             host, dns, ip, tcp, ms, (int)web_monitor_wifi_connected(),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL), ts);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* TLS 单独诊断：/api/tlstest?h=www.baidu.com
 * 故意不指定路径、不指定 HTTP，只做一次 TLS 握手并读几个字节回来，
 * 用来判断「是设备 TLS 整体坏了」还是「只有 deepseek 那个域名不行」。 */
static esp_err_t api_tlstest_get(httpd_req_t *req)
{
    char host[96] = "www.baidu.com";
    char qs[192];

    if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) {
        char v[96];
        if (httpd_query_key_value(qs, "h", v, sizeof(v)) == ESP_OK && v[0]) {
            strncpy(host, v, sizeof(host) - 1);
            host[sizeof(host) - 1] = 0;
        }
    }

    esp_tls_cfg_t cfg = {
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms = 12000,
    };

    int ret = -9999;
    int got = -1;
    unsigned char first[16];
    memset(first, 0, sizeof(first));

    esp_tls_t *tls = esp_tls_init();
    if (tls != NULL) {
        ret = esp_tls_conn_new_sync(host, strlen(host), 443, &cfg, tls);
        if (ret == 1) {
            got = esp_tls_conn_read(tls, (char *)first, sizeof(first));
        }
        esp_tls_conn_destroy(tls);
    }

    char hex[40];
    int o = 0;
    for (int i = 0; i < 8 && o < (int)sizeof(hex) - 4; i++) {
        o += snprintf(hex + o, sizeof(hex) - o, "%02x ", first[i]);
    }
    if (o == 0) {
        hex[0] = 0;
    }

    char buf[256];
    snprintf(buf, sizeof(buf),
             "{\"host\":\"%s\",\"tls\":%d,\"read\":%d,\"first\":\"%s\",\"heap\":%u}",
             host, ret, got, hex,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

/* ---- 上传链路诊断：/api/nettest?u=<url>&n=<bytes>&c=<chunk>&t=<ms> ----
 * 单独起个任务往指定 URL POST 指定字节数，用来分清「上传卡死」在 TCP 还是 TLS。
 * /api/nettest?r=1 读结果。纯调试接口，不影响正常业务。 */
static volatile int s_nt_rc = -2;
static volatile int s_nt_sent = -1;
static volatile int s_nt_status = -1;
static char s_nt_url[128];
static int  s_nt_bytes = 32768;
static int  s_nt_chunk = 4096;
static int  s_nt_tmo = 10000;
static int  s_nt_delay = 0;      /* 每块之间歇几毫秒（d=），测试限速上传 */

/* 裸 TCP 回环测试：u=tcp://<ip>:<port>，连上后把 n 字节按 c 一块发出去，
 * 同时把对端 echo 回来的字节收下来计数。用来精确看「发到第几字节开始卡、
 * 回包还收不收得到」。 */
static void nettest_raw(const char *url)
{
    char hp[64];
    strncpy(hp, url + 6, sizeof(hp) - 1);
    hp[sizeof(hp) - 1] = 0;
    char *colon = strchr(hp, ':');
    if (!colon) { s_nt_rc = -11; return; }
    *colon = 0;
    int port = atoi(colon + 1);
    int total = s_nt_bytes, chunk = s_nt_chunk, tmo = s_nt_tmo;

    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons((uint16_t)port);
    sa.sin_addr.s_addr = inet_addr(hp);

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) { s_nt_rc = -12; ESP_LOGW(TAG, "nettest raw: socket 失败 errno=%d", errno); return; }
    if (connect(fd, (struct sockaddr *)&sa, sizeof(sa)) != 0) {
        s_nt_rc = -13;
        ESP_LOGW(TAG, "nettest raw: connect 失败 errno=%d", errno);
        close(fd);
        return;
    }
    int fl = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, fl | O_NONBLOCK);

    int sent = 0, got = 0, stall_at = -1, err = 0;
    uint8_t buf[1024];
    memset(buf, 0x55, sizeof(buf));
    int64_t deadline = esp_timer_get_time() + (int64_t)tmo * 1000 * 10;   /* 最多 10 倍 tmo */
    while (sent < total && esp_timer_get_time() < deadline) {
        int step = total - sent > chunk ? chunk : (total - sent);
        if (step > (int)sizeof(buf)) step = (int)sizeof(buf);
        int w = send(fd, buf, step, 0);
        if (w > 0) {
            sent += w;
            s_nt_sent = sent;
            if (s_nt_delay > 0) {
                vTaskDelay(pdMS_TO_TICKS(s_nt_delay));
            }
        } else if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            err = errno;
            ESP_LOGW(TAG, "nettest raw: send 出错 sent=%d errno=%d", sent, err);
            break;
        }
        /* 收 echo */
        for (;;) {
            uint8_t rb[512];
            int r = recv(fd, rb, sizeof(rb), 0);
            if (r > 0) { got += r; continue; }
            if (r == 0) { ESP_LOGW(TAG, "nettest raw: 对端关闭 sent=%d got=%d", sent, got); break; }
            break;
        }
        if (w <= 0) {
            if (stall_at < 0) {
                stall_at = sent;
                ESP_LOGW(TAG, "nettest raw: 发不动了 sent=%d got=%d，等 2 秒看回包", sent, got);
            }
            fd_set rf, wf;
            FD_ZERO(&rf); FD_ZERO(&wf);
            FD_SET(fd, &rf); FD_SET(fd, &wf);
            struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
            int sr = select(fd + 1, &rf, &wf, NULL, &tv);
            if (sr == 0) {
                ESP_LOGW(TAG, "nettest raw: select 2s 无事件，放弃 sent=%d got=%d", sent, got);
                break;
            }
        }
    }
    char rb[64];
    while (recv(fd, rb, sizeof(rb), 0) > 0) { got += 1; }
    ESP_LOGW(TAG, "nettest raw 结束：sent=%d/%d got=%d stall_at=%d err=%d",
             sent, total, got, stall_at, err);
    s_nt_rc = (sent == total) ? 0 : -14;
    close(fd);
}

static void nettest_task(void *arg)
{
    (void)arg;
    const char *url = s_nt_url;
    int total = s_nt_bytes, chunk = s_nt_chunk, tmo = s_nt_tmo;
    s_nt_rc = -99; s_nt_sent = 0; s_nt_status = -1;
    ESP_LOGW(TAG, "nettest 开始 url=%s n=%d chunk=%d tmo=%d", url, total, chunk, tmo);

    if (strncmp(url, "tcp://", 6) == 0) {
        nettest_raw(url);
        ESP_LOGW(TAG, "nettest 结束 rc=%d sent=%d", s_nt_rc, s_nt_sent);
        vTaskDelete(NULL);
        return;
    }

    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = tmo,
        .buffer_size = 4096,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .keep_alive_enable = false,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) {
        s_nt_rc = -1;
        ESP_LOGW(TAG, "nettest init 失败");
        goto done;
    }
    esp_http_client_set_header(c, "Content-Type", "application/octet-stream");
    esp_err_t oe = esp_http_client_open(c, total);
    if (oe != ESP_OK) {
        s_nt_rc = -2;
        ESP_LOGW(TAG, "nettest open 失败 %d", (int)oe);
        goto cleanup;
    }
    {
        uint8_t *buf = malloc(chunk);
        if (!buf) { s_nt_rc = -3; goto cleanup; }
        memset(buf, 0x55, chunk);
        int sent = 0;
        while (sent < total) {
            int step = (total - sent > chunk) ? chunk : (total - sent);
            int w = esp_http_client_write(c, (const char *)buf, step);
            if (w <= 0) { s_nt_rc = -4; break; }
            sent += w;
            s_nt_sent = sent;
        }
        free(buf);
        if (sent != total) {
            goto cleanup;
        }
    }
    if (esp_http_client_fetch_headers(c) < 0) {
        s_nt_rc = -5;
        goto cleanup;
    }
    s_nt_status = esp_http_client_get_status_code(c);
    {
        char rb[64];
        (void)esp_http_client_read(c, rb, sizeof(rb));
    }
    s_nt_rc = 0;
cleanup:
    esp_http_client_close(c);
    esp_http_client_cleanup(c);
done:
    ESP_LOGW(TAG, "nettest 结束 rc=%d sent=%d status=%d", s_nt_rc, s_nt_sent, s_nt_status);
    vTaskDelete(NULL);
}

static esp_err_t api_nettest_get(httpd_req_t *req)
{
    char qs[320] = {0};
    char v[160] = {0};
    if (httpd_req_get_url_query_str(req, qs, sizeof(qs)) == ESP_OK) {
        if (httpd_query_key_value(qs, "r", v, sizeof(v)) == ESP_OK && v[0] == '1') {
            static char buf[256];
            int rssi = 0;
            wifi_ap_record_t ap;
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;
            snprintf(buf, sizeof(buf),
                     "{\"rc\":%d,\"sent\":%d,\"status\":%d,\"heap\":%u,\"hblk\":%u,\"rssi\":%d}",
                     s_nt_rc, s_nt_sent, s_nt_status,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                     rssi);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            httpd_resp_sendstr(req, buf);
            return ESP_OK;
        }
        if (httpd_query_key_value(qs, "u", v, sizeof(v)) == ESP_OK && v[0]) {
            strncpy(s_nt_url, v, sizeof(s_nt_url) - 1);
            s_nt_url[sizeof(s_nt_url) - 1] = 0;
        }
        if (httpd_query_key_value(qs, "n", v, sizeof(v)) == ESP_OK) s_nt_bytes = atoi(v);
        if (httpd_query_key_value(qs, "c", v, sizeof(v)) == ESP_OK && atoi(v) > 0) s_nt_chunk = atoi(v);
        if (httpd_query_key_value(qs, "t", v, sizeof(v)) == ESP_OK && atoi(v) > 0) s_nt_tmo = atoi(v);
        if (httpd_query_key_value(qs, "d", v, sizeof(v)) == ESP_OK) s_nt_delay = atoi(v);
    }
    if (s_nt_rc == -99) {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"started\":0,\"busy\":1}");
        return ESP_OK;
    }
    if (xTaskCreate(nettest_task, "nettest", 8192, NULL, 4, NULL) != pdPASS) {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_sendstr(req, "{\"started\":0,\"oom\":1}");
        return ESP_OK;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"started\":1}");
    return ESP_OK;
}

static httpd_uri_t uri_index = {
    .uri = "/", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_index_html = {
    .uri = "/index.html", .method = HTTP_GET, .handler = index_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_control = {
    .uri = "/control", .method = HTTP_GET, .handler = control_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_control_html = {
    .uri = "/control.html", .method = HTTP_GET, .handler = control_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_config = {
    .uri = "/config", .method = HTTP_GET, .handler = config_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_config_html = {
    .uri = "/config.html", .method = HTTP_GET, .handler = config_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_css = {
    .uri = "/style.css", .method = HTTP_GET, .handler = css_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_js = {
    .uri = "/mag.js", .method = HTTP_GET, .handler = js_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_favicon = {
    .uri = "/favicon.ico", .method = HTTP_GET, .handler = favicon_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_chat = {
    .uri = "/chat", .method = HTTP_GET, .handler = chat_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_chat_html = {
    .uri = "/chat.html", .method = HTTP_GET, .handler = chat_handler, .user_ctx = NULL,
};
static httpd_uri_t uri_api_chat = {
    .uri = "/api/chat", .method = HTTP_GET, .handler = api_chat_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_say = {
    .uri = "/api/say", .method = HTTP_GET, .handler = api_say_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_asrtest = {
    .uri = "/api/asrtest", .method = HTTP_GET, .handler = api_asrtest_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_nettest = {
    .uri = "/api/nettest", .method = HTTP_GET, .handler = api_nettest_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_audio = {
    .uri = "/api/audio", .method = HTTP_GET, .handler = api_audio_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_ai = {
    .uri = "/api/ai", .method = HTTP_GET, .handler = api_ai_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_net = {
    .uri = "/api/net", .method = HTTP_GET, .handler = api_net_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_tlstest = {
    .uri = "/api/tlstest", .method = HTTP_GET, .handler = api_tlstest_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_cfg = {
    .uri = "/api/config", .method = HTTP_POST, .handler = api_config_post, .user_ctx = NULL,
};
static httpd_uri_t uri_api_status = {
    .uri = "/api/status", .method = HTTP_GET, .handler = api_status_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_volume = {
    .uri = "/api/volume", .method = HTTP_GET, .handler = api_volume_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_bootwav_get = {
    .uri = "/api/bootwav", .method = HTTP_GET, .handler = api_bootwav_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_bootwav_post = {
    .uri = "/api/bootwav", .method = HTTP_POST, .handler = api_bootwav_post, .user_ctx = NULL,
};
static httpd_uri_t uri_api_bootplay = {
    .uri = "/api/bootplay", .method = HTTP_GET, .handler = api_bootplay_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_useai = {
    .uri = "/api/useai", .method = HTTP_GET, .handler = api_useai_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_guard = {
    .uri = "/api/guard", .method = HTTP_GET, .handler = api_guard_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_guard_reset = {
    .uri = "/api/guard/reset", .method = HTTP_POST, .handler = api_guard_reset_post, .user_ctx = NULL,
};
static httpd_uri_t uri_api_guard_img = {
    .uri = "/api/guard/img", .method = HTTP_GET, .handler = api_guard_img_get, .user_ctx = NULL,
};
static httpd_uri_t uri_api_guard_thr = {
    .uri = "/api/guard/thr", .method = HTTP_POST, .handler = api_guard_thr_post, .user_ctx = NULL,
};
static httpd_uri_t uri_ws = {
    .uri = WS_URI, .method = HTTP_GET, .handler = ws_handler, .user_ctx = NULL,
    .is_websocket = true, .handle_ws_control_frames = true,
};

/* ---- 对话记录：内存环形 30 条，供 /chat 页展示（掉电即丢，不写 flash） ---- */
#define CHAT_MAX       30
#define CHAT_TEXT_MAX  200
typedef struct {
    char     text[CHAT_TEXT_MAX];
    char     cmd[20];
    uint8_t  ok;
    uint8_t  who;           /* 0=我说的 1=AI 答的 */
    uint32_t up_s;          /* 设备开机后第几秒 */
} chat_rec_t;

static chat_rec_t s_chat[CHAT_MAX];
static int s_chat_cnt;

static void chat_add_ex(const char *text, const char *cmd, int ok, int who)
{
    if (s_chat_lock) xSemaphoreTake(s_chat_lock, portMAX_DELAY);
    chat_rec_t *r = &s_chat[s_chat_cnt % CHAT_MAX];
    strncpy(r->text, text ? text : "", CHAT_TEXT_MAX - 1);
    r->text[CHAT_TEXT_MAX - 1] = 0;
    strncpy(r->cmd, cmd ? cmd : "", sizeof(r->cmd) - 1);
    r->cmd[sizeof(r->cmd) - 1] = 0;
    r->ok = (uint8_t)(ok ? 1 : 0);
    r->who = (uint8_t)(who ? 1 : 0);
    r->up_s = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS / 1000);
    s_chat_cnt++;
    if (s_chat_lock) xSemaphoreGive(s_chat_lock);
}

static void chat_add(const char *text, const char *cmd, int ok)
{
    chat_add_ex(text, cmd, ok, 0);
}

/* 返回最近 30 条，按时间正序。页面未连 WS 时也能靠它显示历史。 */
static esp_err_t api_chat_get(httpd_req_t *req)
{
    char buf[CHAT_TEXT_MAX * 2 + 128];
    int cnt = s_chat_cnt;
    int n = (cnt < CHAT_MAX) ? cnt : CHAT_MAX;

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    snprintf(buf, sizeof(buf), "{\"total\":%d,\"items\":[", cnt);
    httpd_resp_sendstr_chunk(req, buf);

    for (int k = 0; k < n; k++) {
        chat_rec_t r;
        if (s_chat_lock) xSemaphoreTake(s_chat_lock, portMAX_DELAY);
        r = s_chat[(cnt - n + k) % CHAT_MAX];
        if (s_chat_lock) xSemaphoreGive(s_chat_lock);

        char esc[CHAT_TEXT_MAX * 2];
        json_escape(r.text, esc, sizeof(esc));
        snprintf(buf, sizeof(buf),
                 "%s{\"t\":%u,\"text\":\"%s\",\"cmd\":\"%s\",\"ok\":%u,\"who\":%u}",
                 k ? "," : "", (unsigned)r.up_s, esc, r.cmd, (unsigned)r.ok,
                 (unsigned)r.who);
        httpd_resp_sendstr_chunk(req, buf);
    }

    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

/* ---- 网页取热像画面的接口已移除：热像只在本地屏显示，网页只看状态 ---- */

/* ---- 兜底：旧地址重定向，其余给一页带链接和本机 IP 的 404 ---- */
static esp_err_t fallback_handler(httpd_req_t *req)
{
    static const struct { const char *from, *to; } redir[] = {
        { "/index.htm",   "/" },
        { "/home",        "/" },
        { "/main",        "/" },
        { "/ctl",         "/control" },
        { "/cfg",         "/config" },
        { "/settings",    "/config" },
        { "/status",      "/api/status" },
        { "/ws/",         "/ws" },
    };

    for (size_t i = 0; i < sizeof(redir) / sizeof(redir[0]); i++) {
        if (strcmp(req->uri, redir[i].from) == 0) {
            httpd_resp_set_status(req, "302 Found");
            httpd_resp_set_hdr(req, "Location", redir[i].to);
            return httpd_resp_send(req, NULL, 0);
        }
    }

    /* 手机 / 笔记本的系统「联网探测」地址：一律 302 回主页。
     * 连上 MAG160-Setup 热点时，系统探针被这样答复就会自动弹出配置页，
     * 不用自己手敲 192.168.4.1。 */
    static const char *probe[] = {
        "/generate_204", "/gen_204", "/hotspot-detect.html",
        "/connecttest.txt", "/redirect", "/ncsi.txt",
        "/canonical.html", "/success.txt", "/captiveportal",
    };
    for (size_t i = 0; i < sizeof(probe) / sizeof(probe[0]); i++) {
        if (strcmp(req->uri, probe[i]) == 0) {
            httpd_resp_set_status(req, "302 Found");
            httpd_resp_set_hdr(req, "Location", "/");
            return httpd_resp_send(req, NULL, 0);
        }
    }

    /* 其余未知路径：直接回主页（200）。
     * 原来这里给的是 404 页面 —— 手机上很容易撞上（书签存了 /index.html、
     * 浏览器自动补路径、系统探针等），用户看到的就是「网站打不开」。
     * 设备只有 3 个页面，未知路径回主页比报错有用得多。 */
    ESP_LOGI(TAG, "未知路径 %s -> 回主页", req->uri);
    return index_handler(req);
}

static httpd_uri_t uri_fallback = {
    .uri = "/*", .method = HTTP_GET, .handler = fallback_handler, .user_ctx = NULL,
};

/* 新连接 accept 后立刻开 TCP_NODELAY。
 * 不开的话：httpd 的 chunked 响应每块会分 3 次 send（块长/数据/CRLF），
 * Nagle 算法等对端延迟 ACK（Windows 默认 ~200ms），一块 512B 就要等半秒，
 * 18KB 的 config 页要拖十几秒，浏览器看起来就是「一直转圈 / 白页」。 */
static esp_err_t web_open_cb(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    int one = 1;
    setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    return ESP_OK;
}

static void start_http(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.open_fn = web_open_cb;
    cfg.server_port = HTTP_PORT;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.stack_size = 6144;
    cfg.task_priority = 7;           /* 默认 5，低于热像转发任务(6)：网页发送会被饿死只剩响应头 */
    cfg.lru_purge_enable = false;    /* 禁止为了新连接掐掉正在传的 socket（否则网页只加载一半变白页） */
    /* 上限里含 3 个 httpd 内部保留 socket：原来 7 实际只够 4 个客户端，
     * 浏览器一页并发 6 个连接（html/css/js/status/图片/ws）就会把正在下发的页面挤掉 */
    cfg.max_open_sockets = 12;     /* 含 3 个内部保留 → 9 个客户端并发（LWIP_MAX_SOCKETS 已提到 20） */
    cfg.max_uri_handlers  = 40;    /* 默认 8；注册满了会静默失败，兜底路由最先被丢，宁大勿小 */
    cfg.recv_wait_timeout = 8;
    cfg.send_wait_timeout = 8;

    esp_err_t err = httpd_start(&s_httpd, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start: %s", esp_err_to_name(err));
        return;
    }

    /* 每条都检查返回值，注册不上直接打名字，免得又踩“静默失败” */
    const httpd_uri_t *uris[] = {
        &uri_index, &uri_index_html, &uri_control, &uri_control_html,
        &uri_config, &uri_config_html, &uri_css, &uri_js,
        &uri_favicon, &uri_api_cfg, &uri_api_status, &uri_ws,
    &uri_chat, &uri_chat_html, &uri_api_chat, &uri_api_say, &uri_api_asrtest, &uri_api_nettest, &uri_api_audio, &uri_api_ai, &uri_api_net,
    &uri_api_tlstest, &uri_api_volume,
        &uri_api_bootwav_get, &uri_api_bootwav_post, &uri_api_bootplay,
        &uri_api_useai,
        &uri_api_guard, &uri_api_guard_reset, &uri_api_guard_img, &uri_api_guard_thr,
        &uri_fallback,          /* 兜底必须放最后 */
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        err = httpd_register_uri_handler(s_httpd, uris[i]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "注册失败 %s : %s", uris[i]->uri, esp_err_to_name(err));
        }
    }
    ESP_LOGI(TAG, "网页服务已启动: 端口 %d（/ /control /config /ws）", HTTP_PORT);
}

/* ---------------------------------------------------------------------------
 * WiFi 事件
 * ------------------------------------------------------------------------- */
static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_sta_connected = false;
        strcpy(s_ip_str, "0.0.0.0");
        ESP_LOGW(TAG, "WiFi 断开，3 秒后重试（热点 " AP_SSID " 仍可用）");
        xSemaphoreTake(s_ws_lock, portMAX_DELAY);
        for (int i = 0; i < WS_MAX_CLIENTS; i++) s_ws_fd[i] = -1;
        xSemaphoreGive(s_ws_lock);
        vTaskDelay(pdMS_TO_TICKS(3000));
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(TAG, "有设备连入配置热点，可打开 http://192.168.4.1/");
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&e->ip_info.ip));
        s_sta_connected = true;
        ESP_LOGI(TAG, "WiFi 已连接, IP=" IPSTR "  打开 http://" IPSTR "/",
                 IP2STR(&e->ip_info.ip), IP2STR(&e->ip_info.ip));

        /* 联网后立刻对时：TLS 要验证服务器证书，系统时间不对（1970 年）会直接
         * 握手失败，表现为「明明能上网、HTTPS 就是连不上」。 */
        if (!s_sntp_started) {
            s_sntp_started = true;
            esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
            esp_sntp_setservername(0, "ntp.aliyun.com");
            esp_sntp_setservername(1, "cn.pool.ntp.org");
            esp_sntp_init();
            ESP_LOGI(TAG, "SNTP 对时已启动（ntp.aliyun.com）");
        }

        /* 开机路径：先拿 DHCP 地址，确认和配置的静态 IP 同网段后才切过去。
         * 静态 IP 填错网段时这样只会「不生效」，不会把设备直接变成不可达。 */
        if (s_static_ip[0] && !s_static_applied) {
            if (same_subnet24(s_ip_str, s_static_ip)) {
                s_static_applied = true;
                wifi_apply_ip();
                strncpy(s_ip_str, s_static_ip, sizeof(s_ip_str) - 1);
                s_ip_str[sizeof(s_ip_str) - 1] = 0;
                ESP_LOGI(TAG, "已切到静态 IP %s（热点 " AP_SSID " 仍可用）", s_static_ip);
            } else {
                s_static_applied = true;      /* 不再重试，静默保留 DHCP */
                ESP_LOGW(TAG, "静态 IP %s 与当前网段 %s 不一致，继续用 DHCP",
                         s_static_ip, s_ip_str);
            }
        }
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
        .max_files = 6,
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
    s_chat_lock = xSemaphoreCreateMutex();
    for (int i = 0; i < WS_MAX_CLIENTS; i++) s_ws_fd[i] = -1;

    s_wsq = (char *)heap_caps_malloc((size_t)WSQ_SLOTS * WSQ_LEN, MALLOC_CAP_SPIRAM);
    if (s_wsq == NULL) {
        s_wsq = (char *)malloc((size_t)WSQ_SLOTS * WSQ_LEN);
    }
    s_wsq_lock = xSemaphoreCreateMutex();
    s_wsq_sem  = xSemaphoreCreateCounting(WSQ_SLOTS, 0);
    ESP_LOGI(TAG, "ws 发送队列: %s，%u 字节",
             s_wsq ? "OK" : "分配失败（ws 推送不可用）",
             (unsigned)(WSQ_SLOTS * WSQ_LEN));
    if (s_wsq) {
        xTaskCreatePinnedToCore(ws_tx_task, "ws_tx", 4096, NULL, 3, NULL, 0);
    }

    ESP_ERROR_CHECK(mount_spiffs());

    s_has_config = cfg_load();
    ESP_LOGI(TAG, "配置: ssid=%s, apikey=%s, aihost=%s",
             s_has_config ? s_ssid : "(未配置)",
             s_apikey[0] ? "已设置" : "未设置", s_aihost);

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
        wifi_config_t sta = {0};
        strncpy((char *)sta.sta.ssid, s_ssid, sizeof(sta.sta.ssid) - 1);
        strncpy((char *)sta.sta.password, s_pass, sizeof(sta.sta.password) - 1);
        sta.sta.threshold.authmode = s_pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
        /* 静态 IP 必须在 wifi_start 之后、拿到 IP 之前写进 netif；
         * 这里放 wifi_start 后面（下面一行），见 wifi_apply_ip() 注释 */
        ESP_LOGI(TAG, "尝试连接 WiFi: %s（热点 " AP_SSID " 同时可用）", s_ssid);
    } else {
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
        ESP_LOGI(TAG, "未配置 WiFi。请连接热点 \"%s\"（密码 %s）后打开 http://192.168.4.1/",
                 AP_SSID, AP_PASS);
    }
    ESP_ERROR_CHECK(esp_wifi_start());

    /* 关掉 WiFi 省电（modem sleep）。默认的 MIN_MODEM 会让长时间 TLS 传输
     * 中途被射频休眠打断：实测 ASR 上送/LLM 请求偶尔 CONNECT 失败，
     * TTS 长音频收到一半就读出错。AI 语音这条链必须常亮。 */
    esp_wifi_set_ps(WIFI_PS_NONE);

    /* 静态 IP 不在这里直接套用：先让 DHCP 连上，拿到真实网段后再确认
     * （见 IP_EVENT_STA_GOT_IP 里的 same_subnet24 判断）。
     * 这样静态 IP 填错网段只会「不生效」，不会把设备变成连不上的状态。 */

#if WEB_USE_MDNS
    /* 手机接回家里的 WiFi 后，路由器给的 IP 每台设备都不同、还可能变；
     * 用 mDNS 固定域名，手机浏览器直接开 http://mag160.local/ 就行。 */
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set("mag160");
        mdns_instance_name_set("MAG160 热像检验台");
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
        ESP_LOGI(TAG, "mDNS 就绪：http://mag160.local/");
    } else {
        ESP_LOGW(TAG, "mDNS 启动失败，请用 IP 或热点地址访问");
    }
#endif

    start_http();
    return ESP_OK;
}

/* ---------------------------------------------------------------------------
 * 对外小接口
 * ------------------------------------------------------------------------- */
bool web_monitor_wifi_connected(void)
{
    return s_sta_connected;
}

bool web_monitor_ai_configured(void)
{
    return s_apikey[0] != 0;
}

const char *web_monitor_api_key(void)
{
    return s_apikey;
}

const char *web_monitor_ai_host(void)
{
    return s_aihost[0] ? s_aihost : AI_HOST_DEFAULT;
}

/* AI 开关（网页 /api/useai，默认开） */
bool web_monitor_use_ai(void)
{
    return s_use_ai;
}

/* 助手称呼（默认「老傻子」）：网页可改，存 NVS；语音唤醒和 LLM 自我介绍都用它 */
const char *web_monitor_assistant_name(void)
{
    return s_name[0] ? s_name : NAME_DEFAULT;
}

/* 简易转义：只处理 " 与 \ ，中文 UTF-8 直接透传 */
static size_t json_escape(const char *in, char *out, size_t cap)
{
    size_t j = 0;
    for (size_t i = 0; in[i] && j + 2 < cap; i++) {
        if (in[i] == '"' || in[i] == '\\') out[j++] = '\\';
        out[j++] = in[i];
    }
    out[j] = 0;
    return j;
}

void web_monitor_push_voice(const char *text, const char *cmd, int ok)
{
    chat_add(text, cmd, ok);

    char esc[CHAT_TEXT_MAX * 2];
    json_escape(text ? text : "", esc, sizeof(esc));
    char buf[CHAT_TEXT_MAX * 2 + 80];
    snprintf(buf, sizeof(buf),
             "{\"evt\":\"voice\",\"text\":\"%s\",\"cmd\":\"%s\",\"ok\":%d}",
             esc, cmd ? cmd : "", ok ? 1 : 0);
    ws_send_text(buf);
}

/* 一轮 AI 对话：用户那句 + AI 那句一起记，网页按 who 分左右气泡显示 */
void web_monitor_push_ai(const char *user_text, const char *reply,
                         const char *cmd, int ok)
{
    chat_add_ex(user_text, "", 1, 0);
    chat_add_ex(reply, cmd, ok, 1);
    ESP_LOGI(TAG, "对话已记录：共 %d 条（who=%d）", s_chat_cnt, 1);

    char eu[CHAT_TEXT_MAX * 2];
    char er[CHAT_TEXT_MAX * 2];
    json_escape(user_text ? user_text : "", eu, sizeof(eu));
    json_escape(reply ? reply : "", er, sizeof(er));

    char buf[CHAT_TEXT_MAX * 4 + 96];
    snprintf(buf, sizeof(buf),
             "{\"evt\":\"ai\",\"user\":\"%s\",\"reply\":\"%s\",\"cmd\":\"%s\",\"ok\":%d}",
             eu, er, cmd ? cmd : "", ok ? 1 : 0);
    ws_send_text(buf);
}

/* ---------------------------------------------------------------------------
 * 帧推送
 * ------------------------------------------------------------------------- */
void web_monitor_push_frame(const uint8_t *idx, uint8_t dir,
                            uint16_t w, uint16_t h,
                            int32_t tmax, int32_t tmin,
                            uint32_t fpa, float fps)
{
    (void)idx;                 /* 不再保存整帧图，只记状态摘要 */
    s_last_tmax = tmax; s_last_tmin = tmin; s_last_fpa = fpa;
    s_last_fps = fps; s_last_dir = dir; s_last_w = w; s_last_h = h;
    s_frames++;
    s_fr_w = w; s_fr_h = h; s_fr_dir = dir;
    s_last_frame_us = esp_timer_get_time();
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
