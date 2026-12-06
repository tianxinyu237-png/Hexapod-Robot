#ifndef WIFISTA_H_
#define WIFISTA_H_

#define WIFI_SSID "bt"
#define WIFI_PWD "00000000"

#define TCP_SERVER_IP   "192.168.137.1"  // 替换为你的TCP服务器IP
#define TCP_SERVER_PORT 8888             // 替换为你的TCP服务器端口
#define RX_BUF_SIZE     1024

#define SEND_INTERVAL_MS  3000   // 发送间隔，单位毫秒（这里3秒一次）
#define SEND_MSG          "Hello from ESP32-S3"  // 定时发送的字符串

void wifista_init();

#endif
