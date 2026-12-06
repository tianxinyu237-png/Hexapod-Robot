#ifndef NETCFG_PROV_H_
#define NETCFG_PROV_H_

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 启动 SoftAP 配网服务：
 *   1. NetCfg_StartProv() 起 APSTA + 热点
 *   2. 在 80 端口起 httpd，提供配网页和 REST API
 * 重复调用是安全的（已在跑直接返回 OK）。
 */
esp_err_t NetCfgProv_Start(void);

/** 停掉 httpd（热点由 NetCfg_StopProv 负责） */
esp_err_t NetCfgProv_Stop(void);

bool NetCfgProv_IsRunning(void);

#ifdef __cplusplus
}
#endif

#endif /* NETCFG_PROV_H_ */
