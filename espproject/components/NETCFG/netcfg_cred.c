#include <string.h>
#include <time.h>
#include "netcfg_cred.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"

static const char *TAG = "NETCFG_CRED";

#define NVS_NAMESPACE   "hexapod_cfg"
#define NVS_KEY_LIST    "wifi_list"
#define LIST_MAGIC      0xA5
#define LIST_VERSION    1

/* 落盘格式：一个结构体一把写，省得 NVS 里散成 20 个 key 不好维护 */
typedef struct {
    uint8_t        magic;
    uint8_t        version;
    uint8_t        count;
    uint8_t        reserved;
    netcfg_cred_t  items[NETCFG_MAX_CRED];
} netcfg_list_blob_t;

static netcfg_list_blob_t s_list;
static bool s_loaded = false;

static esp_err_t save_locked(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    s_list.magic   = LIST_MAGIC;
    s_list.version = LIST_VERSION;

    err = nvs_set_blob(h, NVS_KEY_LIST, &s_list, sizeof(s_list));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs write failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t NetCfgCred_Load(void)
{
    memset(&s_list, 0, sizeof(s_list));
    s_list.magic   = LIST_MAGIC;
    s_list.version = LIST_VERSION;
    s_list.count   = 0;
    s_loaded = true;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "no saved credentials yet");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
        return err;
    }

    size_t len = sizeof(s_list);
    err = nvs_get_blob(h, NVS_KEY_LIST, &s_list, &len);
    nvs_close(h);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGI(TAG, "no saved credentials yet");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_get_blob failed: %s", esp_err_to_name(err));
        memset(&s_list, 0, sizeof(s_list));
        s_list.magic = LIST_MAGIC;
        return err;
    }

    /* 格式不对就当空列表，继续能跑，不让一条坏数据把整机卡在配网 */
    if (s_list.magic != LIST_MAGIC || s_list.version != LIST_VERSION ||
        s_list.count > NETCFG_MAX_CRED) {
        ESP_LOGW(TAG, "stored list invalid (magic=%02X ver=%u count=%u), resetting",
                 s_list.magic, s_list.version, s_list.count);
        memset(&s_list, 0, sizeof(s_list));
        s_list.magic   = LIST_MAGIC;
        s_list.version = LIST_VERSION;
        s_list.count   = 0;
        return ESP_OK;
    }

    ESP_LOGI(TAG, "loaded %u saved network(s)", s_list.count);
    for (int i = 0; i < s_list.count; i++) {
        ESP_LOGI(TAG, "  [%d] %s (rssi=%d)", i, s_list.items[i].ssid, s_list.items[i].rssi);
    }
    return ESP_OK;
}

int NetCfgCred_Count(void)
{
    return s_loaded ? (int)s_list.count : 0;
}

esp_err_t NetCfgCred_Get(int idx, netcfg_cred_t *out)
{
    if (!s_loaded || out == NULL || idx < 0 || idx >= (int)s_list.count) {
        return ESP_ERR_INVALID_ARG;
    }
    *out = s_list.items[idx];
    return ESP_OK;
}

int NetCfgCred_Find(const char *ssid)
{
    if (!s_loaded || ssid == NULL) return -1;
    for (int i = 0; i < (int)s_list.count; i++) {
        if (strncmp(s_list.items[i].ssid, ssid, NETCFG_SSID_MAX) == 0) {
            return i;
        }
    }
    return -1;
}

/* 把 idx 这条挪到列表头，后面的整体后移一位 */
static void move_to_front(int idx)
{
    if (idx <= 0) return;
    netcfg_cred_t tmp = s_list.items[idx];
    for (int i = idx; i > 0; i--) {
        s_list.items[i] = s_list.items[i - 1];
    }
    s_list.items[0] = tmp;
}

esp_err_t NetCfgCred_Add(const char *ssid, const char *pwd)
{
    if (!s_loaded || ssid == NULL || ssid[0] == '\0') return ESP_ERR_INVALID_ARG;

    /* 先按 SSID 找，找到就更新密码 */
    int idx = NetCfgCred_Find(ssid);
    if (idx >= 0) {
        strncpy(s_list.items[idx].pwd, pwd ? pwd : "", NETCFG_PWD_MAX - 1);
        s_list.items[idx].pwd[NETCFG_PWD_MAX - 1] = '\0';
        move_to_front(idx);
        ESP_LOGI(TAG, "updated '%s'", ssid);
        return save_locked();
    }

    /* 列表满了：淘汰 last_used 最小的那条 */
    if (s_list.count >= NETCFG_MAX_CRED) {
        int victim = 0;
        for (int i = 1; i < (int)s_list.count; i++) {
            if (s_list.items[i].last_used < s_list.items[victim].last_used) {
                victim = i;
            }
        }
        ESP_LOGW(TAG, "list full, evicting '%s'", s_list.items[victim].ssid);
        for (int i = victim; i < (int)s_list.count - 1; i++) {
            s_list.items[i] = s_list.items[i + 1];
        }
        s_list.count--;
    }

    /* 整体后移一位，新的插到最前 */
    for (int i = s_list.count; i > 0; i--) {
        s_list.items[i] = s_list.items[i - 1];
    }
    memset(&s_list.items[0], 0, sizeof(netcfg_cred_t));
    strncpy(s_list.items[0].ssid, ssid, NETCFG_SSID_MAX - 1);
    strncpy(s_list.items[0].pwd, pwd ? pwd : "", NETCFG_PWD_MAX - 1);
    s_list.count++;

    ESP_LOGI(TAG, "added '%s' (total %u)", ssid, s_list.count);
    return save_locked();
}

esp_err_t NetCfgCred_Del(const char *ssid)
{
    if (!s_loaded || ssid == NULL) return ESP_ERR_INVALID_ARG;

    int idx = NetCfgCred_Find(ssid);
    if (idx < 0) return ESP_ERR_NOT_FOUND;

    for (int i = idx; i < (int)s_list.count - 1; i++) {
        s_list.items[i] = s_list.items[i + 1];
    }
    s_list.count--;
    memset(&s_list.items[s_list.count], 0, sizeof(netcfg_cred_t));

    ESP_LOGI(TAG, "deleted '%s' (left %u)", ssid, s_list.count);
    return save_locked();
}

esp_err_t NetCfgCred_Clear(void)
{
    if (!s_loaded) return ESP_ERR_INVALID_STATE;

    memset(&s_list, 0, sizeof(s_list));
    s_list.magic   = LIST_MAGIC;
    s_list.version = LIST_VERSION;
    s_list.count   = 0;

    ESP_LOGI(TAG, "cleared all credentials");
    return save_locked();
}

esp_err_t NetCfgCred_Touch(const char *ssid, int8_t rssi)
{
    if (!s_loaded || ssid == NULL) return ESP_ERR_INVALID_ARG;

    int idx = NetCfgCred_Find(ssid);
    if (idx < 0) return ESP_ERR_NOT_FOUND;

    s_list.items[idx].rssi      = rssi;
    s_list.items[idx].last_used = (uint32_t)time(NULL);
    move_to_front(idx);
    return save_locked();
}
