#ifndef UART_BRIDGE_H
#define UART_BRIDGE_H

#include "esp_err.h"

/* ============================================================================
 * 无线控制桥：UDP 8888 → UART1 → STM32
 *
 * 链路：
 *   PC 手柄桥 --WiFi/UDP--> ESP32:8888 --UART1--> STM32 USART1 (PA10/PA9)
 *
 * 端口沿用 PC 侧 pc_pad_bridge.py 的默认值 8888，
 * 这样 启动遥控.bat 输入 ESP32 的 IP 就能用，一行都不用改。
 *
 * 角色定位：ESP32 只是「管子」，不做协议解析。
 * 收到的字节原样转发，解析全部留给 STM32 的 Pad_FeedByte()。
 * 理由：解析逻辑只能有一份，两边各解析一遍会出现三方扯皮。
 * ==========================================================================*/

/* UART1 引脚（与 STM32 交叉接线）
 *   GPIO41 (TX)  →  STM32 PA10 (RX)
 *   GPIO42 (RX)  ←  STM32 PA9  (TX)
 *   GND          ──  GND                （必须共地）
 *
 * ★ 摄像头占用 GPIO 4~18，41/42 空闲，不冲突。
 *   查证：components/CAMERA/CAMERA.c 第 23~41 行。 */
#define BRIDGE_UART_NUM     1
#define BRIDGE_UART_TX      41
#define BRIDGE_UART_RX      42
#define BRIDGE_UART_BAUD    115200

/* UDP 监听端口。和 pc_pad_bridge.py 的 --port 默认值一致 */
#define BRIDGE_UDP_PORT     8888

/* 上电调用一次：初始化 UART1 驱动并配好引脚 */
esp_err_t uart_bridge_init(void);

/* WiFi 连上之后调：创建 UDP 收包转发任务 */
void uart_bridge_start(void);

#endif /* UART_BRIDGE_H */
