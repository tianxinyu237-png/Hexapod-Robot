#include <string.h>
#include <stdlib.h>
#include "netcfg.h"
#include "netcfg_cred.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "lwip/inet.h"

static const char *TAG = "NETCFG";

#define BIT_GOT_IP      (1 << 0)
#define BIT_FAILED      (1 << 1)

/* 退避重连：1s → 2s → 4s → 8s → 16s → 30s 封顶 */
#define RETRY_BASE_MS   1000
#define RETRY_MAX_MS    30000
#define RETRY_MAX_SHIFT 5

static EventGroupHandle_t  s_evt      = NULL;
static esp_netif_t        *s_sta_netif = NULL;
static esp_netif_t        *s_ap_netif  = NULL;
static esp_timer_handle_t  s_retry_timer = NULL;
static netcfg_event_cb_t   s_cb       = NULL;

static volatile bool     s_connected  = false;
static volatile bool     s_prov_mode  = false;
static volatile uint8_t  s_retry_cnt  = 0;
static char              s_ip_str[16]  = {0};
static char              s_ssid[NETCFG_SSID_MAX] = {0};
static char              s_ap_ip[16]   = "192.168.4.1";
static char              s_ap_ssid[32] = {0};

static void emit(netcfg_event_t evt)
{
    if (s_cb) s_cb(evt, NULL);
}

static const char *authmode_name(wifi_auth_mode_t m)
{
    switch (m) {
    case WIFI_AUTH_OPEN:            return "OPEN";
    case WIFI_AUTH_WEP:             return "WEP";
    case WIFI_AUTH_WPA_PSK:         return "WPA";
    case WIFI_AUTH_WPA2_PSK:        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2";
    case WIFI_AUTH_WPA3_PSK:        return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3";
    default:                        return "?";
    }
}

/* ---------------- 退避重连 ---------------- */

static void retry_timer_cb(void *arg)
{
    ESP_LOGI(TAG, "retry #%u -> esp_wifi_connect()", s_retry_cnt);
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_connect failed: %s", esp_err_to_name(err));
    }
}

static void schedule_retry(void)
{
    if (s_prov_mode) {
        /* 配网模式下不自动重连，否则会和热点抢 radio */
        return;
    }
    uint32_t shift = s_retry_cnt < RETRY_MAX_SHIFT ? s_retry_cnt : RETRY_MAX_SHIFT;
    uint32_t delay = RETRY_BASE_MS << shift;
    if (delay > RETRY_MAX_MS) delay = RETRY_MAX_MS;
    if (s_retry_cnt < 255) s_retry_cnt++;

    esp_timer_stop(s_retry_timer);   /* 已在跑会返回错误，忽略 */
    esp_err_t err = esp_timer_start_once(s_retry_timer, (uint64_t)delay * 1000ULL);
    ESP_LOGI(TAG, "disconnected, retry in %u ms", (unsigned)delay);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "start retry timer failed: %s", esp_err_to_name(err));
    }
}

/* ---------------- 事件处理 ---------------- */

static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_STA_START:
            ESP_LOGI(TAG, "STA started");
            break;

        case WIFI_EVENT_STA_CONNECTED: {
            wifi_event_sta_connected_t *e = (wifi_event_sta_connected_t *)data;
            ESP_LOGI(TAG, "associated with '%s' (ch %u)", e->ssid, e->channel);
            break;
        }

        case WIFI_EVENT_STA_DISCONNECTED: {
            wifi_event_sta_disconnected_t *e = (wifi_event_sta_disconnected_t *)data;
            s_connected = false;
            s_ip_str[0] = '\0';
            xEventGroupClearBits(s_evt, BIT_GOT_IP);
            ESP_LOGW(TAG, "disconnected from '%s' reason=%u",
                     e->ssid, e->reason);
            emit(NETCFG_EVT_DISCONNECTED);
            /* ★ 这里绝对不能 esp_wifi_stop()。老代码就是停在这里，
               一旦掉线 WiFi 彻底停死，永远回不来。改成退避重连。 */
            schedule_retry();
            break;
        }

        case WIFI_EVENT_AP_START:
            ESP_LOGI(TAG, "SoftAP started");
            break;

        case WIFI_EVENT_AP_STACONNECTED: {
            wifi_event_ap_staconnected_t *e = (wifi_event_ap_staconnected_t *)data;
            ESP_LOGI(TAG, "client joined AP: " MACSTR, MAC2STR(e->mac));
            break;
        }

        case WIFI_EVENT_AP_STADISCONNECTED: {
            wifi_event_ap_stadisconnected_t *e = (wifi_event_ap_stadisconnected_t *)data;
            ESP_LOGI(TAG, "client left AP: " MACSTR, MAC2STR(e->mac));
            break;
        }

        case WIFI_EVENT_SCAN_DONE:
            ESP_LOGD(TAG, "scan done");
            break;

        default:
            break;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        s_connected = true;
        s_retry_cnt = 0;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "GOT IP: %s", s_ip_str);
        xEventGroupSetBits(s_evt, BIT_GOT_IP);

        /* 记录这次连的 SSID，并把凭据提到列表头 */
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            snprintf(s_ssid, sizeof(s_ssid), "%s", (const char *)ap.ssid);
            NetCfgCred_Touch(s_ssid, ap.rssi);
        }
        emit(NETCFG_EVT_CONNECTED);
    }
}

/* ---------------- 初始化 ---------------- */

esp_err_t NetCfg_Init(void)
{
    if (s_evt != NULL) return ESP_OK;

    s_evt = xEventGroupCreate();
    if (s_evt == NULL) return ESP_ERR_NO_MEM;

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    const esp_timer_create_args_t targs = {
        .callback = &retry_timer_cb,
        .name     = "netcfg_retry",
    };
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_retry_timer));

    ESP_LOGI(TAG, "init done");
    return ESP_OK;
}

/* ---------------- 扫描 + 挑最强 ---------------- */

esp_err_t NetCfg_ConnectBest(void)
{
    int n_cred = NetCfgCred_Count();
    if (n_cred <= 0) {
        ESP_LOGW(TAG, "no saved credentials");
        return ESP_ERR_NOT_FOUND;
    }

    /* 扫描必须 STA 模式。配网模式是 APSTA，也能扫。 */
    wifi_scan_config_t scan_cfg = {
        .ssid        = NULL,
        .bssid       = NULL,
        .channel     = 0,
        .show_hidden = false,
    };
    esp_err_t err = esp_wifi_scan_start(&scan_cfg, true);   /* 阻塞式，约 1~3 秒 */
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "scan start failed: %s", esp_err_to_name(err));
        return err;
    }

    uint16_t ap_num = 0;
    esp_wifi_scan_get_ap_num(&ap_num);
    if (ap_num == 0) {
        ESP_LOGW(TAG, "scan found 0 AP");
        return ESP_ERR_NOT_FOUND;
    }
    /* AP 数量可能很多，限制在 32 个，省内存 */
    if (ap_num > 32) ap_num = 32;

    wifi_ap_record_t *aps = calloc(ap_num, sizeof(wifi_ap_record_t));
    if (aps == NULL) return ESP_ERR_NO_MEM;

    err = esp_wifi_scan_get_ap_records(&ap_num, aps);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "get records failed: %s", esp_err_to_name(err));
        free(aps);
        return err;
    }

    ESP_LOGI(TAG, "scan found %u AP:", ap_num);
    for (int i = 0; i < ap_num; i++) {
        ESP_LOGI(TAG, "  %-24s rssi=%4d ch=%2u %s",
                 aps[i].ssid, aps[i].rssi, aps[i].primary, authmode_name(aps[i].authmode));
    }

    /* 在「已保存 ∩ 当前可见」里挑 RSSI 最强的 */
    int   best_i     = -1;
    int   best_ap    = -1;
    int8_t best_rssi = -128;

    for (int i = 0; i < n_cred; i++) {
        netcfg_cred_t c;
        if (NetCfgCred_Get(i, &c) != ESP_OK) continue;
        for (int j = 0; j < ap_num; j++) {
            if (strncmp((const char *)aps[j].ssid, c.ssid, NETCFG_SSID_MAX) != 0) continue;
            if (aps[j].rssi > best_rssi) {
                best_rssi = aps[j].rssi;
                best_i    = i;
                best_ap   = j;
            }
        }
    }

    if (best_i < 0) {
        ESP_LOGW(TAG, "none of the %d saved network(s) is in range", n_cred);
        free(aps);
        return ESP_ERR_NOT_FOUND;
    }

    netcfg_cred_t best;
    NetCfgCred_Get(best_i, &best);
    ESP_LOGI(TAG, "picking '%s' (rssi=%d, saved #%d)", best.ssid, best_rssi, best_i);
    free(aps);

    return NetCfg_ConnectTo(best.ssid, best.pwd);
}

esp_err_t NetCfg_ConnectTo(const char *ssid, const char *pwd)
{
    if (ssid == NULL || ssid[0] == '\0') return ESP_ERR_INVALID_ARG;

    wifi_config_t wc = {0};
    strncpy((char *)wc.sta.ssid, ssid, sizeof(wc.sta.ssid) - 1);
    if (pwd && pwd[0]) {
        strncpy((char *)wc.sta.password, pwd, sizeof(wc.sta.password) - 1);
        wc.sta.threshold.authmode = WIFI_AUTH_WPA_PSK;
    } else {
        wc.sta.threshold.authmode = WIFI_AUTH_OPEN;
    }
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_config failed: %s", esp_err_to_name(err));
        return err;
    }

    xEventGroupClearBits(s_evt, BIT_GOT_IP);
    s_retry_cnt = 0;

    esp_wifi_disconnect();          /* 清掉上一次的连接，忽略错误 */
    err = esp_wifi_connect();
    ESP_LOGI(TAG, "connecting to '%s' -> %s", ssid, esp_err_to_name(err));
    return err;
}

/* ---------------- 等待 / 查询 ---------------- */

esp_err_t NetCfg_WaitIp(uint32_t timeout_ms)
{
    if (s_evt == NULL) return ESP_ERR_INVALID_STATE;
    EventBits_t bits = xEventGroupWaitBits(
        s_evt, BIT_GOT_IP, pdFALSE, pdFALSE,
        timeout_ms == 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms));
    return (bits & BIT_GOT_IP) ? ESP_OK : ESP_ERR_TIMEOUT;
}

bool NetCfg_IsConnected(void)
{
    return s_connected;
}

esp_err_t NetCfg_GetIp(char *buf, size_t len)
{
    if (!s_connected || buf == NULL) return ESP_ERR_INVALID_STATE;
    strncpy(buf, s_ip_str, len - 1);
    buf[len - 1] = '\0';
    return ESP_OK;
}

esp_err_t NetCfg_GetSsid(char *buf, size_t len)
{
    if (buf == NULL) return ESP_ERR_INVALID_ARG;
    strncpy(buf, s_ssid, len - 1);
    buf[len - 1] = '\0';
    return s_ssid[0] ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t NetCfg_Disconnect(void)
{
    s_connected = false;
    return esp_wifi_disconnect();
}

/* ---------------- 配网模式 ---------------- */

esp_err_t NetCfg_StartProv(void)
{
    if (s_prov_mode) return ESP_OK;

    if (s_ap_netif == NULL) {
        s_ap_netif = esp_netif_create_default_wifi_ap();
        if (s_ap_netif == NULL) return ESP_FAIL;

        esp_netif_ip_info_t ip = {0};
        IP4_ADDR(&ip.ip, 192, 168, 4, 1);
        IP4_ADDR(&ip.gw, 192, 168, 4, 1);
        IP4_ADDR(&ip.netmask, 255, 255, 255, 0);
        esp_netif_dhcps_stop(s_ap_netif);
        esp_netif_set_ip_info(s_ap_netif, &ip);
        esp_netif_dhcps_start(s_ap_netif);
    }

    /* APSTA：既能起热点，又能扫描附近的 WiFi 给用户选 */
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set APSTA failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 热点名带 MAC 后两字节，多台设备同场景也不会重名 */
    uint8_t mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_AP, mac);
    char ap_ssid[32];
    snprintf(ap_ssid, sizeof(ap_ssid), "%s%02X%02X",
             NETCFG_AP_SSID_PREFIX, mac[4], mac[5]);
    snprintf(s_ap_ssid, sizeof(s_ap_ssid), "%s", ap_ssid);

    wifi_config_t ap_cfg = {0};
    strncpy((char *)ap_cfg.ap.ssid, ap_ssid, sizeof(ap_cfg.ap.ssid) - 1);
    ap_cfg.ap.ssid_len       = strlen(ap_ssid);
    strncpy((char *)ap_cfg.ap.password, NETCFG_AP_PWD, sizeof(ap_cfg.ap.password) - 1);
    ap_cfg.ap.channel        = 6;
    ap_cfg.ap.max_connection = 2;
    ap_cfg.ap.authmode       = WIFI_AUTH_WPA2_PSK;

    err = esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "AP set_config failed: %s", esp_err_to_name(err));
        return err;
    }

    s_prov_mode = true;
    ESP_LOGI(TAG, "=======================================");
    ESP_LOGI(TAG, "  PROVISIONING MODE");
    ESP_LOGI(TAG, "  SSID : %s", ap_ssid);
    ESP_LOGI(TAG, "  PASS : %s", NETCFG_AP_PWD);
    ESP_LOGI(TAG, "  URL  : http://%s", s_ap_ip);
    ESP_LOGI(TAG, "=======================================");
    emit(NETCFG_EVT_PROV_MODE);
    return ESP_OK;
}

esp_err_t NetCfg_StopProv(void)
{
    if (!s_prov_mode) return ESP_OK;
    s_prov_mode = false;
    esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
    ESP_LOGI(TAG, "provisioning mode off");
    return err;
}

bool NetCfg_IsProvisioning(void)
{
    return s_prov_mode;
}

const char *NetCfg_GetApIp(void)
{
    return s_ap_ip;
}

const char *NetCfg_GetApSsid(void)
{
    return s_ap_ssid;
}

void NetCfg_SetEventCb(netcfg_event_cb_t cb)
{
    s_cb = cb;
}
