#include <stdio.h>
#include "WIFISTA.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>

// 事件触发函数，参数：传入的参数、事件组名称、事件组具体编号、相应事件所携带的数据
// 例如，当获取IP地址事件触发时，会赋值给第二个参数。事件编号会传入到第三个参数。
void tcp_client_task(void *pvParameters)
{
    char rx_buffer[RX_BUF_SIZE];
    char send_buffer[128];
    TickType_t last_send_time = xTaskGetTickCount();

    // 1. 创建socket
    int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE("tcp_client", "Failed to create socket: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI("tcp_client", "Socket created");

    // 2. 配置服务器地址
    struct sockaddr_in dest_addr;
    dest_addr.sin_addr.s_addr = inet_addr(TCP_SERVER_IP);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(TCP_SERVER_PORT);

    // 3. 连接服务器
    int err = connect(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
    if (err != 0) {
        ESP_LOGE("tcp_client", "Socket connect failed: errno %d", errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI("tcp_client", "TCP connected to %s:%d", TCP_SERVER_IP, TCP_SERVER_PORT);

    // 4. 收发循环
    while (1) {
        // —— 定时发送 ——
        if (xTaskGetTickCount() - last_send_time >= pdMS_TO_TICKS(SEND_INTERVAL_MS)) {
            sprintf(send_buffer, "%s", SEND_MSG);
            int sent = send(sock, send_buffer, strlen(send_buffer), 0);
            if (sent < 0) {
                ESP_LOGE("tcp_client", "Send failed: errno %d", errno);
                break;
            }
            ESP_LOGI("tcp_client", "Sent: %s", send_buffer);
            last_send_time = xTaskGetTickCount();
        }

        // —— 非阻塞接收 ——
        // 设置recv为非阻塞，检查是否有服务器数据到来
        fd_set read_fds;
        struct timeval timeout;
        FD_ZERO(&read_fds);
        FD_SET(sock, &read_fds);
        timeout.tv_sec = 0;
        timeout.tv_usec = 100000;  // 100ms超时，避免阻塞太久影响发送节奏

        int ready = select(sock + 1, &read_fds, NULL, NULL, &timeout);
        if (ready > 0 && FD_ISSET(sock, &read_fds)) {
            int len = recv(sock, rx_buffer, sizeof(rx_buffer) - 1, 0);
            if (len < 0) {
                ESP_LOGE("tcp_client", "Recv failed: errno %d", errno);
                break;
            } else if (len == 0) {
                ESP_LOGW("tcp_client", "Server closed connection");
                break;
            } else {
                rx_buffer[len] = '\0';
                ESP_LOGI("tcp_client", "Received: %s", rx_buffer);
            }
        }
    }

    // 5. 断开清理
    if (sock != -1) {
        shutdown(sock, 0);
        close(sock);
    }
    ESP_LOGE("tcp_client", "TCP connection closed");
    vTaskDelete(NULL);
}

void wifista_event_handler(void* event_handler_arg,esp_event_base_t event_base,int32_t event_id,void* event_data)
{
    if(event_base == WIFI_EVENT)
    {
        if(event_id == WIFI_EVENT_STA_START)
        {
            // STA启动成功时，进行联网操作
            ESP_LOGI("main", "9 esp_wifi_connect");
            esp_wifi_connect();
        }
        else if(event_id == WIFI_EVENT_STA_CONNECTED)
        {
            ESP_LOGI("main", "10 WIFI connected");
            //oled_print(1, 0, "WIFI connected");  
        }
        else if(event_id == WIFI_EVENT_STA_DISCONNECTED)
        {
            ESP_LOGE("main", "1 WIFI disconnected");
            //oled_print(2, 0, "WIFI disconnected");  
            esp_wifi_stop();
        }
    }
    else if(event_base == IP_EVENT)
    {
        if(event_id == IP_EVENT_STA_GOT_IP)
        {
            ESP_LOGI("main", "11 GOT IP");
            esp_netif_ip_info_t* ip_info = (esp_netif_ip_info_t*)event_data;
            char ip_str[32];
            sprintf
            (
                ip_str, 
                "ip:%d.%d.%d.%d",
                esp_ip4_addr1_16(&ip_info->ip),
                esp_ip4_addr2_16(&ip_info->ip),
                esp_ip4_addr3_16(&ip_info->ip),
                esp_ip4_addr4_16(&ip_info->ip)
            );
            //oled_print(3, 0, ip_str);
        }
    }

}

void wifista_init()
{
    esp_log_level_set("wifi", ESP_LOG_DEBUG);
    esp_log_level_set("net80211", ESP_LOG_DEBUG);
    // 1 初始化NVS 放在主函数中去执行
    // 2 初始化WIFI LWIP协议栈
    ESP_LOGI("main", "1 esp_netif_init");
    esp_netif_init();

    // 3 创建循环事件组
    ESP_LOGI("main", "2 esp_event_loop_create_default");
    esp_event_loop_create_default();

    // 4 现阶段只需要知道WIFI事件组和IP事件组即可
    ESP_LOGI("main", "3 esp_event_handler_register");
    esp_event_handler_register
    (
        WIFI_EVENT,             // 注册wifi事件
        ESP_EVENT_ANY_ID,       // 监听WIFI事件组的所有事件
        &wifista_event_handler, // 触发函数函数地址 
        NULL                    // 给事件函数传参
    );

    esp_event_handler_register
    (
        IP_EVENT,             // 注册IP事件
        IP_EVENT_STA_GOT_IP,       // 获取到IP地址事件
        &wifista_event_handler, // 触发函数函数地址 
        NULL                    // 给事件函数传参
    );

    // 5 创建LWIP协议栈与STA模块的连接通道
    ESP_LOGI("main", "4 esp_netif_create_default_wifi_sta");
    esp_netif_create_default_wifi_sta();

    // 6 初始化WIFI模块相关的底层硬件
    ESP_LOGI("main", "5 esp_wifi_init");
    wifi_init_config_t icfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&icfg);

    // 7 将WIFI设置为STA模式
    ESP_LOGI("main", "6 esp_wifi_set_mode");
    esp_wifi_set_mode(WIFI_MODE_STA);

    // 配置天线：选择板载天线（ESP32-S3-CAM通常使用板载天线）
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);

    // 8 配置STA模式的具体参数，需要在头文件配置WIFI名称和密码的宏定义
    ESP_LOGI("main", "7 esp_wifi_set_config");
    wifi_config_t cfg = 
    {
        .sta = 
        {
            .ssid = WIFI_SSID,
            .password = WIFI_PWD,
        }
    };
    esp_wifi_set_config(WIFI_IF_STA, &cfg);

    // 9 启动WIFI模块
    ESP_LOGI("main", "8 esp_wifi_start");
    esp_wifi_start();

    // 10 启动WIFI连接。WIFI启动后，循环事件组监听到注册的事件后，触发事件函数，
    // 例如，STA启动成功是，就可以在事件函数中调用esp_wifi_connect函数进行联网操作
    // 发生到获取IP地址事件时，将IP地址显示在OLED屏幕上

}
