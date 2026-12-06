#ifndef NETCFG_H_
#define NETCFG_H_

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "netcfg_cred.h"

#ifdef __cplusplus
extern "C" {
#endif

/* SoftAP 配网热点的名字前缀，后面接 MAC 后两字节，例：HEXAPOD-A3F1 */
#define NETCFG_AP_SSID_PREFIX   "HEXAPOD-"
#define NETCFG_AP_PWD           "hexapod123"   /* 配网热点密码，可改 */

typedef enum {
    NETCFG_EVT_CONNECTED = 0,   /* STA 已连上并拿到 IP */
    NETCFG_EVT_DISCONNECTED,    /* STA 掉线，正在退避重连 */
    NETCFG_EVT_PROV_MODE,       /* 没有可用凭据 / 连不上，已进配网模式 */
    NETCFG_EVT_PROV_DONE,       /* 配网成功，即将重启 */
} netcfg_event_t;

typedef void (*netcfg_event_cb_t)(netcfg_event_t evt, void *arg);

/** 初始化 netif / event loop / WiFi 驱动。开机调一次，不发起连接。 */
esp_err_t NetCfg_Init(void);

/**
 * 连接逻辑（M1 的核心）：
 *   1. 扫一遍周围 AP
 *   2. 在「已保存 ∩ 当前可见」里挑 RSSI 最强的
 *   3. 连它
 *   没有已保存的、或者一个都扫不到，返回 ESP_ERR_NOT_FOUND（由上层决定要不要起热点）。
 */
esp_err_t NetCfg_ConnectBest(void);

/** 直接用指定的 SSID/PWD 连（配网页保存后立刻试连用），凭据由调用方先 NetCfgCred_Add */
esp_err_t NetCfg_ConnectTo(const char *ssid, const char *pwd);

/** 阻塞等拿到 IP，超时返回 ESP_ERR_TIMEOUT。给 app_main 替代 vTaskDelay(3000) */
esp_err_t NetCfg_WaitIp(uint32_t timeout_ms);

bool      NetCfg_IsConnected(void);
/** 把当前 IP 写进 buf（点分十进制）。未连接返回 ESP_ERR_INVALID_STATE */
esp_err_t NetCfg_GetIp(char *buf, size_t len);
/** 当前连接 SSID，未连接返回空串 */
esp_err_t NetCfg_GetSsid(char *buf, size_t len);

/** 起 SoftAP 配网模式（APSTA，热点 + 还能扫描） */
esp_err_t NetCfg_StartProv(void);
/** 退出配网模式，回到纯 STA */
esp_err_t NetCfg_StopProv(void);
bool      NetCfg_IsProvisioning(void);
/** 配网热点的 IP（通常是 192.168.4.1） */
const char *NetCfg_GetApIp(void);
/** 配网热点 SSID，例 HEXAPOD-A3F1。未进配网模式返回空串 */
const char *NetCfg_GetApSsid(void);

/** 注册事件回调（可选）。回调在 WiFi/event 任务上下文，别做耗时操作 */
void NetCfg_SetEventCb(netcfg_event_cb_t cb);

/** 主动断开（测试用） */
esp_err_t NetCfg_Disconnect(void);

#ifdef __cplusplus
}
#endif

#endif /* NETCFG_H_ */
