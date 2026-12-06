#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "netcfg_prov.h"
#include "netcfg.h"
#include "netcfg_cred.h"
#include "esp_wifi.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "NETCFG_PROV";

/* EMBED_TXTFILES 生成的符号（文件放在组件根目录） */
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

#define PROV_HTTP_PORT      80
#define RECV_BUF_SIZE       512

static httpd_handle_t s_server = NULL;
static char           s_ap_ssid[32] = {0};

/* ---------------- 工具 ---------------- */

/* 把 %XX 和 + 还原成原字符。就地修改，够用 */
static void url_decode(char *s)
{
    char *d = s;
    while (*s) {
        if (*s == '%' && s[1] && s[2]) {
            char hex[3] = { s[1], s[2], 0 };
            *d++ = (char)strtol(hex, NULL, 16);
            s += 3;
        } else if (*s == '+') {
            *d++ = ' ';
            s++;
        } else {
            *d++ = *s++;
        }
    }
    *d = '\0';
}

/* 从 "a=1&b=2" 里取 a 的值，写进 out。返回 false 表示没这个 key */
static bool form_get(const char *body, const char *key, char *out, size_t out_len)
{
    if (body == NULL || key == NULL || out == NULL) return false;

    size_t klen = strlen(key);
    const char *p = body;

    while (p && *p) {
        const char *eq = strchr(p, '=');
        if (eq == NULL) break;
        const char *amp = strchr(eq, '&');
        size_t nlen = (size_t)(eq - p);

        if (nlen == klen && strncmp(p, key, klen) == 0) {
            const char *val = eq + 1;
            size_t vlen = amp ? (size_t)(amp - val) : strlen(val);
            if (vlen >= out_len) vlen = out_len - 1;
            memcpy(out, val, vlen);
            out[vlen] = '\0';
            url_decode(out);
            return true;
        }
        p = amp ? amp + 1 : NULL;
    }
    return false;
}

/* 读 POST body。调用方负责 free */
static char *read_body(httpd_req_t *req)
{
    size_t total = req->content_len;
    if (total == 0 || total > RECV_BUF_SIZE) return NULL;

    char *buf = calloc(1, total + 1);
    if (buf == NULL) return NULL;

    size_t got = 0;
    while (got < total) {
        int r = httpd_req_recv(req, buf + got, total - got);
        if (r <= 0) {
            free(buf);
            return NULL;
        }
        got += (size_t)r;
    }
    buf[got] = '\0';
    return buf;
}

static esp_err_t send_json(httpd_req_t *req, const char *json)
{
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

/* ---------------- 路由：首页 ---------------- */

static esp_err_t handler_root(httpd_req_t *req)
{
    size_t len = (size_t)(index_html_end - index_html_start);
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, index_html_start, len);
}

/* ---------------- 路由：状态 ---------------- */

static esp_err_t handler_status(httpd_req_t *req)
{
    char ip[16] = "";
    char ssid[NETCFG_SSID_MAX] = "";
    NetCfg_GetIp(ip, sizeof(ip));
    NetCfg_GetSsid(ssid, sizeof(ssid));

    char json[320];
    snprintf(json, sizeof(json),
             "{\"prov\":%s,\"connected\":%s,\"ip\":\"%s\",\"ssid\":\"%s\","
             "\"ap_ssid\":\"%s\",\"ap_ip\":\"%s\",\"saved\":%d}",
             NetCfg_IsProvisioning() ? "true" : "false",
             NetCfg_IsConnected()    ? "true" : "false",
             ip, ssid, s_ap_ssid, NetCfg_GetApIp(),
             NetCfgCred_Count());
    return send_json(req, json);
}

/* ---------------- 路由：扫描 ---------------- */

static esp_err_t handler_scan(httpd_req_t *req)
{
    wifi_scan_config_t cfg = {
        .ssid = NULL, .bssid = NULL, .channel = 0, .show_hidden = false,
    };

    /* 阻塞扫，约 1~3 秒。配网页点一下等一下能接受 */
    if (esp_wifi_scan_start(&cfg, true) != ESP_OK) {
        return send_json(req, "{\"error\":\"scan_failed\"}");
    }

    uint16_t n = 0;
    esp_wifi_scan_get_ap_num(&n);
    if (n > 24) n = 24;

    wifi_ap_record_t *aps = calloc(n ? n : 1, sizeof(wifi_ap_record_t));
    if (aps == NULL) return send_json(req, "{\"error\":\"oom\"}");
    if (n > 0) esp_wifi_scan_get_ap_records(&n, aps);

    /* 最坏情况：24 个 × 每条约 90 字节 + 外壳，留 3KB */
    char *json = calloc(1, 3072);
    if (json == NULL) { free(aps); return send_json(req, "{\"error\":\"oom\"}"); }

    size_t off = 0;
    off += snprintf(json + off, 3072 - off, "{\"count\":%u,\"nets\":[", n);
    for (int i = 0; i < n; i++) {
        /* SSID 里可能有引号/反斜杠，简单过滤一下 */
        char safe[64];
        size_t k = 0;
        for (const char *p = (const char *)aps[i].ssid; *p && k < sizeof(safe) - 1; p++) {
            if (*p == '"' || *p == '\\') continue;
            safe[k++] = *p;
        }
        safe[k] = '\0';

        off += snprintf(json + off, 3072 - off,
                        "%s{\"ssid\":\"%s\",\"rssi\":%d,\"ch\":%u,\"saved\":%s}",
                        i ? "," : "", safe, aps[i].rssi, aps[i].primary,
                        NetCfgCred_Find(safe) >= 0 ? "true" : "false");
        if (off >= 3000) break;
    }
    off += snprintf(json + off, 3072 - off, "]}");

    free(aps);
    esp_err_t r = send_json(req, json);
    free(json);
    return r;
}

/* ---------------- 路由：已保存列表 ---------------- */

static esp_err_t handler_creds(httpd_req_t *req)
{
    int n = NetCfgCred_Count();
    char *json = calloc(1, 64 + n * 80);
    if (json == NULL) return send_json(req, "{\"error\":\"oom\"}");

    size_t off = snprintf(json, 64 + n * 80, "{\"count\":%d,\"creds\":[", n);
    for (int i = 0; i < n; i++) {
        netcfg_cred_t c;
        if (NetCfgCred_Get(i, &c) != ESP_OK) continue;
        off += snprintf(json + off, 64 + n * 80 - off,
                        "%s{\"ssid\":\"%s\",\"rssi\":%d}",
                        i ? "," : "", c.ssid, c.rssi);
    }
    snprintf(json + off, 64 + n * 80 - off, "]}");

    esp_err_t r = send_json(req, json);
    free(json);
    return r;
}

/* ---------------- 路由：保存并试连 ---------------- */

static esp_err_t handler_save(httpd_req_t *req)
{
    char *body = read_body(req);
    if (body == NULL) return send_json(req, "{\"ok\":false,\"err\":\"no_body\"}");

    char ssid[NETCFG_SSID_MAX] = "";
    char pwd[NETCFG_PWD_MAX]   = "";

    bool has_ssid = form_get(body, "ssid", ssid, sizeof(ssid));
    form_get(body, "pwd", pwd, sizeof(pwd));
    free(body);

    if (!has_ssid || ssid[0] == '\0') {
        return send_json(req, "{\"ok\":false,\"err\":\"no_ssid\"}");
    }

    ESP_LOGI(TAG, "save request: ssid='%s' pwd_len=%d", ssid, (int)strlen(pwd));

    /* 先入列表（不覆盖其他条目），再试连 */
    if (NetCfgCred_Add(ssid, pwd) != ESP_OK) {
        return send_json(req, "{\"ok\":false,\"err\":\"nvs_write\"}");
    }

    NetCfg_ConnectTo(ssid, pwd);

    /* 等 15 秒看能不能拿到 IP */
    esp_err_t err = NetCfg_WaitIp(15000);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "connect to '%s' failed within 15s", ssid);
        return send_json(req, "{\"ok\":false,\"err\":\"connect_timeout\"}");
    }

    char ip[16] = "";
    NetCfg_GetIp(ip, sizeof(ip));
    ESP_LOGI(TAG, "provisioned OK, ip=%s", ip);

    char json[160];
    snprintf(json, sizeof(json),
             "{\"ok\":true,\"ip\":\"%s\",\"reboot\":true}", ip);
    send_json(req, json);

    /* 配网成功：退出配网模式 + 重启，让整机以纯 STA 干净启动 */
    vTaskDelay(pdMS_TO_TICKS(1500));
    NetCfg_StopProv();
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

/* ---------------- 路由：删除一条 ---------------- */

static esp_err_t handler_del(httpd_req_t *req)
{
    char *body = read_body(req);
    if (body == NULL) return send_json(req, "{\"ok\":false,\"err\":\"no_body\"}");

    char ssid[NETCFG_SSID_MAX] = "";
    bool has = form_get(body, "ssid", ssid, sizeof(ssid));
    free(body);

    if (!has || ssid[0] == '\0') {
        return send_json(req, "{\"ok\":false,\"err\":\"no_ssid\"}");
    }

    esp_err_t err = NetCfgCred_Del(ssid);
    ESP_LOGI(TAG, "delete '%s' -> %s", ssid, esp_err_to_name(err));

    char json[96];
    snprintf(json, sizeof(json), "{\"ok\":%s,\"left\":%d}",
             err == ESP_OK ? "true" : "false", NetCfgCred_Count());
    return send_json(req, json);
}

/* ---------------- 路由：全部忘记 ---------------- */

static esp_err_t handler_clear(httpd_req_t *req)
{
    esp_err_t err = NetCfgCred_Clear();
    ESP_LOGI(TAG, "clear all -> %s", esp_err_to_name(err));
    return send_json(req, err == ESP_OK ? "{\"ok\":true}" : "{\"ok\":false}");
}

/* ---------------- 路由：重启 ---------------- */

static esp_err_t handler_reboot(httpd_req_t *req)
{
    send_json(req, "{\"ok\":true,\"reboot\":true}");
    vTaskDelay(pdMS_TO_TICKS(800));
    esp_restart();
    return ESP_OK;
}

/* ---------------- 启动 / 停止 ---------------- */

esp_err_t NetCfgProv_Start(void)
{
    if (s_server != NULL) return ESP_OK;

    /* 先把热点起起来，拿 SSID 显示在网页上 */
    esp_err_t err = NetCfg_StartProv();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "start prov (AP) failed: %s", esp_err_to_name(err));
        return err;
    }
    snprintf(s_ap_ssid, sizeof(s_ap_ssid), "%s", NetCfg_GetApSsid());

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port      = PROV_HTTP_PORT;
    cfg.max_uri_handlers = 12;
    cfg.lru_purge_enable = true;
    cfg.stack_size       = 8192;   /* 扫描 + JSON 拼装，默认 4KB 不够稳 */

    err = httpd_start(&s_server, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        s_server = NULL;
        return err;
    }

    httpd_uri_t u_root    = { .uri = "/",           .method = HTTP_GET,  .handler = handler_root };
    httpd_uri_t u_status  = { .uri = "/api/status", .method = HTTP_GET,  .handler = handler_status };
    httpd_uri_t u_scan    = { .uri = "/api/scan",   .method = HTTP_GET,  .handler = handler_scan };
    httpd_uri_t u_creds   = { .uri = "/api/creds",  .method = HTTP_GET,  .handler = handler_creds };
    httpd_uri_t u_save    = { .uri = "/api/save",   .method = HTTP_POST, .handler = handler_save };
    httpd_uri_t u_del     = { .uri = "/api/del",    .method = HTTP_POST, .handler = handler_del };
    httpd_uri_t u_clear   = { .uri = "/api/clear",  .method = HTTP_POST, .handler = handler_clear };
    httpd_uri_t u_reboot  = { .uri = "/api/reboot", .method = HTTP_POST, .handler = handler_reboot };

    httpd_register_uri_handler(s_server, &u_root);
    httpd_register_uri_handler(s_server, &u_status);
    httpd_register_uri_handler(s_server, &u_scan);
    httpd_register_uri_handler(s_server, &u_creds);
    httpd_register_uri_handler(s_server, &u_save);
    httpd_register_uri_handler(s_server, &u_del);
    httpd_register_uri_handler(s_server, &u_clear);
    httpd_register_uri_handler(s_server, &u_reboot);

    ESP_LOGI(TAG, "provisioning server up: http://%s", NetCfg_GetApIp());
    return ESP_OK;
}

esp_err_t NetCfgProv_Stop(void)
{
    if (s_server == NULL) return ESP_OK;
    esp_err_t err = httpd_stop(s_server);
    s_server = NULL;
    ESP_LOGI(TAG, "provisioning server stopped");
    return err;
}

bool NetCfgProv_IsRunning(void)
{
    return s_server != NULL;
}
