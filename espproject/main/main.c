#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "CAMERA.h" 
#include "uart_bridge.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "netcfg.h"
#include "netcfg_cred.h"
#include "netcfg_prov.h"
#include "netdiscover.h"

/* 拿到 IP 后最多等多久。配网模式下根本不走这段 */
#define CONNECT_TIMEOUT_MS   20000

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) 
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* ---------- 2. 读凭据（NVS 里的多 WiFi 列表） ---------- */
    NetCfgCred_Load();
    ESP_ERROR_CHECK(NetCfg_Init());
    ESP_LOGI("MAIN", "已保存 %d 个网络", NetCfgCred_Count());

    /* ---------- 3. 扫描 → 挑信号最强的已保存网络 → 连 ---------- */
    bool wifi_ok = false;

    if (NetCfgCred_Count() > 0)
    {
        ESP_LOGI("MAIN", "尝试连接已保存的网络…");
        if (NetCfg_ConnectBest() == ESP_OK)
        {
            if (NetCfg_WaitIp(CONNECT_TIMEOUT_MS) == ESP_OK)
            {
                wifi_ok = true;
            }
            else
            {
                ESP_LOGW("MAIN", "等了 %d ms 没拿到 IP", CONNECT_TIMEOUT_MS);
            }
        }
    }
    else
    {
        ESP_LOGW("MAIN", "NVS 里没有任何 WiFi 凭据");
    }

    /* ---------- 4. 连不上 → 起 SoftAP 配网，然后停在这里 ---------- */
    if (!wifi_ok)
    {
        ESP_LOGW("MAIN", "进入配网模式 —— 连下面的热点，浏览器打开配网页");
        if (NetCfgProv_Start() != ESP_OK)
        {
            ESP_LOGE("MAIN", "配网服务启动失败，10 秒后重启重试");
            vTaskDelay(pdMS_TO_TICKS(10000));
            esp_restart();
        }

        /* 配网成功时 handler_save() 会 esp_restart()；
           重启后凭据已在 NVS 里，走上面第 3 步就能连上。
           每 10 秒打一次状态，方便从串口看是不是卡住了。 */
        while (1)
        {
            vTaskDelay(pdMS_TO_TICKS(10000));
            ESP_LOGI("MAIN", "[配网中] 热点=%s 地址=http://%s 已保存=%d",
                     NetCfg_GetApSsid(), NetCfg_GetApIp(), NetCfgCred_Count());
        }
    }

    /* ---------- 5. 连上了 → 正常跑业务 ---------- */
    {
        char ip[16] = {0};
        char ssid[33] = {0};
        NetCfg_GetIp(ip, sizeof(ip));
        NetCfg_GetSsid(ssid, sizeof(ssid));
        ESP_LOGI("MAIN", "WiFi 已连接: %s  IP=%s", ssid, ip);
    }

    // 4. 无线控制桥：UART1 + UDP 8888
    //    ★ 放在 camera_init 之前 —— 摄像头挂了也不该影响控制链路
    //    ★ 关掉 WiFi 省电：默认 WIFI_PS_MIN_MODEM 下 radio 周期性休眠，
    //      非 ICMP 的小包在休眠窗口内会被丢掉 —— 实测表现为 ping 通、
    //      UDP 一个包都收不到。控制链路要 50Hz 稳定收发，必须 PS_NONE。
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_LOGI("MAIN", "WiFi power save disabled (PS_NONE)");

    // 4.5 设备发现应答器：UDP 8899，上位机广播 "HEXAPOD?" 就回自己的 IP
    //     DHCP 每次上电给的 IP 不一样（实测 .153 → .72 → .152），上位机没法写死
    NetDiscover_Start();

    ESP_LOGI("MAIN", "Initializing UART bridge...");
    if (uart_bridge_init() != ESP_OK)
    {
        ESP_LOGE("MAIN", "UART bridge init failed (control link down)");
    }
    else
    {
        uart_bridge_start();
    }

    // 5. 初始化摄像头
    ESP_LOGI("MAIN", "Initializing Camera...");
    esp_err_t err = camera_init();
    if (err != ESP_OK) 
    {
        ESP_LOGE("MAIN", "Camera Init Failed");
        return;
    }

    // 6. 启动 UDP 发送任务
    // 此时 WiFi 已连，Camera 已好，开始推流
    xTaskCreate(camera_udp_send_task, "udp_video", 8 * 1024, NULL, 5, NULL);

    while(1)
    {
        /* 原代码少写了 pdMS_TO_TICKS：2500 tick 在 100Hz 下是 25 秒 */
        vTaskDelay(pdMS_TO_TICKS(2500));
    }
}