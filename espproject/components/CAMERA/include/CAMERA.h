#ifndef CAMERA_H_
#define CAMERA_H_

#include "esp_camera.h"

#define UDP_SERVER_IP "192.168.137.1" // 接收端IP，根据你的电脑/手机热点修改
#define UDP_SERVER_PORT 7777       // 接收端口

void camera_udp_send_task(void *pvParameters);

esp_err_t camera_init(void);

#endif