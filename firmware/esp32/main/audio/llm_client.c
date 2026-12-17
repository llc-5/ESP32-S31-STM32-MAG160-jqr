/* DeepSeek 对话客户端（OpenAI 兼容 /chat/completions）
 *
 * 设计要点：
 *   1. 只保留最近 3 轮原文，环形覆盖，静态 RAM 约 1.5KB，不碰 PSRAM。
 *   2. 系统提示词把「可执行的硬件动作」写清楚，模型想动硬件就在回答里
 *      追加 <cmd>relay_on</cmd> 这类标记，由上层解析后走 STM32 命令链路。
 *      这样不需要 function-calling（省 flash、省 token、解析也简单）。
 *   3. 时间/温度这类实时数据由上层塞进用户文本，模型自己不猜。
 */
#include "llm_client.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "../web_monitor.h"

static const char *TAG = "llm";

#define LLM_MODEL        "deepseek-flash"
#define LLM_MAX_TOKENS   320
#define HIST_TURNS       3
#define HIST_LEN         256

/* 系统提示词模板：口语化、短、不带 Markdown，并且只认这几个命令标记。
 * 助手名字 %s 在运行时从网页配置里取（默认「老傻子」，可在配置页改称呼）。 */
#define SYS_PROMPT_FMT \
    "你叫「%s」，是装在一台热成像检验台机器人上的中文语音助手，别人问你是谁就答你叫%s。" \
    "说话自然、简短，回答控制在 60 字以内。" \
    "你的话会被直接朗读出来，所以绝对不要用 Markdown、列表符号、表情或括号注释。" \
    "你可以控制硬件，只有这些动作：relay_on(打开继电器) relay_off(关闭继电器) " \
    "motor_fwd(前进) motor_back(后退) motor_left(左转) motor_right(右转) motor_stop(停止)。" \
    "需要动硬件时，先在正文里用一句话说明你要做什么，再在整段回答的最后追加标记，格式严格为 " \
    "<cmd>动作名</cmd>，多个动作就写多个标记，不要加空格，也不要用其它格式。" \
    "不需要动硬件就不要出现任何标记。不确定的事就说不确定，不要编。"

static char s_hist[HIST_TURNS][2][HIST_LEN];
static int  s_hist_n;
static int  s_hist_head;

void llm_reset_history(void)
{
    s_hist_n = 0;
    s_hist_head = 0;
    memset(s_hist, 0, sizeof(s_hist));
    ESP_LOGI(TAG, "对话历史已清空");
}

int llm_history_turns(void)
{
    return s_hist_n;
}

static void hist_push(const char *u, const char *a)
{
    strncpy(s_hist[s_hist_head][0], u, HIST_LEN - 1);
    s_hist[s_hist_head][0][HIST_LEN - 1] = '\0';
    strncpy(s_hist[s_hist_head][1], a, HIST_LEN - 1);
    s_hist[s_hist_head][1][HIST_LEN - 1] = '\0';
    s_hist_head = (s_hist_head + 1) % HIST_TURNS;
    if (s_hist_n < HIST_TURNS) {
        s_hist_n++;
    }
}

static int write_all(esp_http_client_handle_t c, const char *data, size_t len)
{
    size_t done = 0;
    while (done < len) {
        int w = esp_http_client_write(c, data + done, (int)(len - done));
        if (w <= 0) {
            return -1;
        }
        done += (size_t)w;
    }
    return (int)done;
}

esp_err_t llm_chat(const char *key, const char *host,
                   const char *user_text, char *out_reply, size_t cap)
{
    if (user_text == NULL || out_reply == NULL || cap == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    out_reply[0] = '\0';
    if (key == NULL || key[0] == '\0') {
        return ESP_ERR_INVALID_STATE;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return ESP_ERR_NO_MEM;
    }
    cJSON_AddStringToObject(root, "model", LLM_MODEL);
    cJSON_AddBoolToObject(root, "stream", false);
    cJSON_AddNumberToObject(root, "max_tokens", LLM_MAX_TOKENS);

    cJSON *msgs = cJSON_AddArrayToObject(root, "messages");
    cJSON *sys = cJSON_CreateObject();
    cJSON_AddStringToObject(sys, "role", "system");
    {
        const char *nm = web_monitor_assistant_name();
        static char sys_prompt[1024];
        snprintf(sys_prompt, sizeof(sys_prompt), SYS_PROMPT_FMT, nm, nm);
        cJSON_AddStringToObject(sys, "content", sys_prompt);
    }
    cJSON_AddItemToArray(msgs, sys);

    for (int i = 0; i < s_hist_n; i++) {
        int idx = (s_hist_head - s_hist_n + i + HIST_TURNS * 2) % HIST_TURNS;
        for (int k = 0; k < 2; k++) {
            if (s_hist[idx][k][0] == '\0') {
                continue;
            }
            cJSON *m = cJSON_CreateObject();
            cJSON_AddStringToObject(m, "role", (k == 0) ? "user" : "assistant");
            cJSON_AddStringToObject(m, "content", s_hist[idx][k]);
            cJSON_AddItemToArray(msgs, m);
        }
    }

    cJSON *cur = cJSON_CreateObject();
    cJSON_AddStringToObject(cur, "role", "user");
    cJSON_AddStringToObject(cur, "content", user_text);
    cJSON_AddItemToArray(msgs, cur);

    char *body = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (body == NULL) {
        return ESP_ERR_NO_MEM;
    }

    char url[192];
    snprintf(url, sizeof(url), "https://%s/chat/completions",
             (host && host[0]) ? host : "api.deepseek.com");

    char auth[192];
    snprintf(auth, sizeof(auth), "Bearer %s", key);

    esp_http_client_config_t hc = {
        .url               = url,
        .method            = HTTP_METHOD_POST,
        .timeout_ms        = 45000,
        .buffer_size       = 4096,
        .buffer_size_tx    = 2048,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t c = esp_http_client_init(&hc);
    if (c == NULL) {
        free(body);
        return ESP_FAIL;
    }

    esp_err_t err = ESP_FAIL;
    char *resp = NULL;

    esp_http_client_set_header(c, "Authorization", auth);
    esp_http_client_set_header(c, "Content-Type", "application/json");

    size_t body_len = strlen(body);
    if (esp_http_client_open(c, (int)body_len) != ESP_OK) {
        ESP_LOGE(TAG, "连接 %s 失败（查联网/Key）", url);
        goto out;
    }
    if (write_all(c, body, body_len) < 0) {
        ESP_LOGE(TAG, "发送请求体失败");
        goto out;
    }
    free(body);
    body = NULL;

    if (esp_http_client_fetch_headers(c) < 0) {
        ESP_LOGE(TAG, "读响应头失败");
        goto out;
    }

    {
        int status = esp_http_client_get_status_code(c);
        if (status != 200) {
            resp = malloc(512);
            if (resp) {
                int n = esp_http_client_read(c, resp, 511);
                resp[n > 0 ? n : 0] = '\0';
                ESP_LOGE(TAG, "LLM HTTP %d：%.200s（401=Key 无效 402=余额不足 429=限流）",
                         status, resp);
            } else {
                ESP_LOGE(TAG, "LLM HTTP %d", status);
            }
            goto out;
        }
    }

    resp = malloc(4096);
    if (resp == NULL) {
        err = ESP_ERR_NO_MEM;
        goto out;
    }
    {
        int n = 0;
        while (n < 4095) {
            int r = esp_http_client_read(c, resp + n, 4095 - n);
            if (r <= 0) {
                break;
            }
            n += r;
        }
        resp[n] = '\0';
        if (n == 0) {
            ESP_LOGE(TAG, "LLM 响应为空");
            goto out;
        }
    }

    {
        cJSON *jr = cJSON_Parse(resp);
        if (jr == NULL) {
            ESP_LOGE(TAG, "LLM 响应不是合法 JSON：%.120s", resp);
            goto out;
        }
        cJSON *choices = cJSON_GetObjectItem(jr, "choices");
        cJSON *first = cJSON_IsArray(choices) ? cJSON_GetArrayItem(choices, 0) : NULL;
        cJSON *msg = first ? cJSON_GetObjectItem(first, "message") : NULL;
        cJSON *content = msg ? cJSON_GetObjectItem(msg, "content") : NULL;

        if (cJSON_IsString(content) && content->valuestring != NULL) {
            strncpy(out_reply, content->valuestring, cap - 1);
            out_reply[cap - 1] = '\0';
            hist_push(user_text, out_reply);
            err = ESP_OK;
        } else {
            ESP_LOGE(TAG, "响应里没有 choices[0].message.content");
        }
        cJSON_Delete(jr);
    }

out:
    if (body != NULL) {
        free(body);
    }
    if (resp != NULL) {
        free(resp);
    }
    esp_http_client_close(c);
    esp_http_client_cleanup(c);
    return err;
}