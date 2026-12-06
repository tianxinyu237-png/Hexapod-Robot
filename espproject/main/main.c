#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "WIFISTA.h"
#include "CAMERA.h" 
#include "uart_bridge.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) 
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    wifista_init();

    //oled_init();
    // 清屏
    // oled_clear();

    //led_init();
    //exti_init();

    ESP_LOGI("MAIN", "Waiting for WiFi connection...");
    vTaskDelay(pdMS_TO_TICKS(3000)); // 简单粗暴等3秒，实际请用事件组同步
    //oled_print(0, 0, "WIFI connectting...");

    // 4. 无线控制桥：UART1 + UDP 8888
    //    ★ 放在 camera_init 之前 —— 摄像头挂了也不该影响控制链路
    //    ★ 关掉 WiFi 省电：默认 WIFI_PS_MIN_MODEM 下 radio 周期性休眠，
    //      非 ICMP 的小包在休眠窗口内会被丢掉 —— 实测表现为 ping 通、
    //      UDP 一个包都收不到。控制链路要 50Hz 稳定收发，必须 PS_NONE。
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_LOGI("MAIN", "WiFi power save disabled (PS_NONE)");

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
        vTaskDelay(2500);
    }
}