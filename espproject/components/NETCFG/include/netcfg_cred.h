#ifndef NETCFG_CRED_H_
#define NETCFG_CRED_H_

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 最多记住几个 WiFi。市场商品一般 5~8，这里取 5：占 NVS 约 520 字节 */
#define NETCFG_MAX_CRED   5

#define NETCFG_SSID_MAX   33   /* 32 字节 + '\0' */
#define NETCFG_PWD_MAX    65   /* 64 字节 + '\0' */

/**
 * 一条 WiFi 凭据。
 * rssi / last_used 只在连接成功后更新，用于「挑信号最强的」和「记满时淘汰最久没用的」。
 */
typedef struct {
    char     ssid[NETCFG_SSID_MAX];
    char     pwd[NETCFG_PWD_MAX];
    int8_t   rssi;         /* 上次连上时的信号强度（dBm，负数）。0 表示未知 */
    uint32_t last_used;    /* 上次连上的 Unix 时间戳。0 表示从未连过 */
} netcfg_cred_t;

/**
 * 从 NVS 读列表到内存。开机时调一次。
 * NVS 里没有数据 / magic 不匹配 / 长度不对，都当作空列表处理，不报错。
 */
esp_err_t NetCfgCred_Load(void);

/** 当前列表里几条 */
int NetCfgCred_Count(void);

/** 按下标取一条（0 = 最优先）。idx 越界返回 ESP_ERR_INVALID_ARG */
esp_err_t NetCfgCred_Get(int idx, netcfg_cred_t *out);

/** 按 SSID 查下标，找不到返回 -1 */
int NetCfgCred_Find(const char *ssid);

/**
 * 新增或更新一条。
 * - 已存在同 SSID → 更新密码，并移到列表头（最近用的优先）
 * - 不存在且列表未满 → 追加到列表头
 * - 不存在且列表已满 → 丢掉 last_used 最小（最久没用）的那条
 * 成功后立即写 NVS。
 */
esp_err_t NetCfgCred_Add(const char *ssid, const char *pwd);

/** 按 SSID 删除一条，成功后写 NVS。删不存在的返回 ESP_ERR_NOT_FOUND */
esp_err_t NetCfgCred_Del(const char *ssid);

/** 清空整个列表（配网页的「全部忘记」），并写 NVS */
esp_err_t NetCfgCred_Clear(void);

/**
 * 连接成功后调用：把这条移到列表头，记录 RSSI 和时间。
 * 这样下次开机它就排第一。
 */
esp_err_t NetCfgCred_Touch(const char *ssid, int8_t rssi);

#ifdef __cplusplus
}
#endif

#endif /* NETCFG_CRED_H_ */
