#ifndef NETDISCOVER_H_
#define NETDISCOVER_H_

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 设备发现应答器。
 *
 * 为什么需要：WiFi 的 DHCP 每次上电可能给不同 IP（实测 .153 → .72 → .152），
 *   上位机写死 IP 必然失效。这里让 ESP32 监听一个 UDP 端口，
 *   收到探测包就把自己的 IP 回过去，上位机广播问一句就知道车在哪。
 *
 * 协议（明文，局域网内，无需加密）：
 *   查询包： "HEXAPOD?"          共 8 字节
 *   应答包： "HEXAPOD!<ip>\n"    文本，例 "HEXAPOD!192.168.137.152\n"
 *   另有 "HEXAPOD!V<ver>\n" 之类的扩展字段，放在 ip 后面的分号里
 */
#define NETDISCOVER_PORT      8899
#define NETDISCOVER_QUERY     "HEXAPOD?"

/** 起应答任务（自己建 task，不阻塞） */
esp_err_t NetDiscover_Start(void);

/** 停掉 */
esp_err_t NetDiscover_Stop(void);

bool NetDiscover_IsRunning(void);

#ifdef __cplusplus
}
#endif

#endif /* NETDISCOVER_H_ */
