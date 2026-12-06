#include <stdio.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "CAMERA.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

// 添加 TAG 定义
static const char *TAG = "CAMERA_UDP";

#define CAM_PIN_PWDN    -1      // Power down is not used
#define CAM_PIN_RESET   -1      // Software reset will be performed

// Control Pins
#define CAM_PIN_XCLK    GPIO_NUM_15
#define CAM_PIN_SIOD    GPIO_NUM_4    // SCCB Data (CAM_SIOD)
#define CAM_PIN_SIOC    GPIO_NUM_5    // SCCB Clock (CAM_SIOC)

// Sync Pins
#define CAM_PIN_VSYNC   GPIO_NUM_6
#define CAM_PIN_HREF    GPIO_NUM_7
#define CAM_PIN_PCLK    GPIO_NUM_13   // Pin labeled CAM_PCLK

// Data Pins (8-bit mode)
// Mapping based on schematic labels CAM Y2 - Y9
#define CAM_PIN_D0      GPIO_NUM_11   // CAM Y2
#define CAM_PIN_D1      GPIO_NUM_9    // CAM Y3
#define CAM_PIN_D2      GPIO_NUM_8    // CAM Y4
#define CAM_PIN_D3      GPIO_NUM_10   // CAM Y5
#define CAM_PIN_D4      GPIO_NUM_12   // CAM Y6
#define CAM_PIN_D5      GPIO_NUM_18   // CAM Y7
#define CAM_PIN_D6      GPIO_NUM_17   // CAM Y8
#define CAM_PIN_D7      GPIO_NUM_16   // CAM Y9

static camera_config_t camera_config = {
    .pin_pwdn  = CAM_PIN_PWDN,
    .pin_reset = CAM_PIN_RESET,
    .pin_xclk = CAM_PIN_XCLK,
    .pin_sccb_sda = CAM_PIN_SIOD,
    .pin_sccb_scl = CAM_PIN_SIOC,

    .pin_d7 = CAM_PIN_D7,
    .pin_d6 = CAM_PIN_D6,
    .pin_d5 = CAM_PIN_D5,
    .pin_d4 = CAM_PIN_D4,
    .pin_d3 = CAM_PIN_D3,
    .pin_d2 = CAM_PIN_D2,
    .pin_d1 = CAM_PIN_D1,
    .pin_d0 = CAM_PIN_D0,
    .pin_vsync = CAM_PIN_VSYNC,
    .pin_href = CAM_PIN_HREF,
    .pin_pclk = CAM_PIN_PCLK,

    .xclk_freq_hz = 20000000,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,//YUV422,GRAYSCALE,RGB565,JPEG
    .frame_size = FRAMESIZE_VGA,//QQVGA-UXGA, For ESP32, do not use sizes above QVGA when not JPEG. The performance of the ESP32-S series has improved a lot, but JPEG mode always gives better frame rates.

    .jpeg_quality = 12, //0-63, for OV series camera sensors, lower number means higher quality
    .fb_count = 2, //When jpeg mode is used, if fb_count more than one, the driver will work in continuous mode.
    .fb_location = CAMERA_FB_IN_PSRAM, // 无 PSRAM, 帧缓冲放内部 RAM
    .grab_mode = CAMERA_GRAB_LATEST//CAMERA_GRAB_LATEST. Sets when buffers should be filled
};

esp_err_t camera_init(void)
{
    // PWDN 引脚未使用（CAM_PIN_PWDN = -1），用预处理指令去掉这段代码，
    // 避免 1ULL << -1 触发 "left shift count is negative" 警告
#if CAM_PIN_PWDN != -1
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << CAM_PIN_PWDN),
        .pull_down_en = 0,
        .pull_up_en = 0,
    };
    gpio_config(&io_conf);
    gpio_set_level(CAM_PIN_PWDN, 0);
#endif

    //initialize the camera
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) 
    {
        ESP_LOGE(TAG, "Camera Init Failed");
        return err;
    }

    // 打完这行日志，内存到底剩多少一眼就清楚：
    // psram_free=0 说明这块板根本没 PSRAM（帧缓冲会挤在内部 RAM 里）
    ESP_LOGI(TAG, "heap free=%u largest=%u | psram free=%u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    return ESP_OK;
}

esp_err_t camera_capture(){
    //acquire a frame
    camera_fb_t * fb = esp_camera_fb_get();
    if (!fb) 
    {
        ESP_LOGE(TAG, "Camera Capture Failed");
        return ESP_FAIL;
    }
    //replace this with your own function
    //process_image(fb->width, fb->height, fb->format, fb->buf, fb->len);
  
    //return the frame buffer back to the driver for reuse
    esp_camera_fb_return(fb);
    return ESP_OK;
}

// 单包发送：lwIP 的 pbuf 池(RAM 里的发送缓冲)被瞬间打满时会返回 ENOMEM(errno 12)，
// 这是"喘口气就能好"的软错误，退避重试即可；其它 errno 才是真出问题。
static int udp_send_packet(int sock, const struct sockaddr_in *dst, const uint8_t *data, size_t len)
{
    static int64_t  last_warn_us = 0;
    static uint32_t suppressed   = 0;

    for (int retry = 0; retry < 40; retry++) {
        int sent = sendto(sock, data, len, 0, (const struct sockaddr *)dst, sizeof(*dst));
        if (sent >= 0) return 0;
        if (errno == ENOMEM) {
            vTaskDelay(pdMS_TO_TICKS(2));   // 让 WiFi 把 TX 队列吐出去再重试
            continue;
        }
        // EHOSTUNREACH / ENETUNREACH / ENETDOWN：WiFi 断了，主机不可达。
        // 这不是 bug，是断网期间的正常现象 —— 静默丢这一帧，日志限流到 5 秒一条。
        // 不限流的话 15fps × 多包会把串口彻底淹掉，看不到真正有用的信息。
        if (errno == EHOSTUNREACH || errno == ENETUNREACH || errno == ENETDOWN) {
            int64_t now = esp_timer_get_time();
            if (now - last_warn_us > 5000000) {
                ESP_LOGW(TAG, "网络不可达（WiFi 断了？）期间已丢 %u 包，恢复后自动继续", (unsigned)suppressed);
                last_warn_us = now;
                suppressed   = 0;
            } else {
                suppressed++;
            }
            return -1;
        }
        ESP_LOGE(TAG, "sendto failed: errno %d", errno);
        return -1;
    }
    return -2;   // 一直 ENOMEM：这一帧丢掉，别把整个任务搞死
}

// 【新增】UDP 发送任务实现
void camera_udp_send_task(void *pvParameters) 
{
    struct sockaddr_in dest_addr;
    dest_addr.sin_addr.s_addr = inet_addr(UDP_SERVER_IP);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(UDP_SERVER_PORT);

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) 
    {
        ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "Socket created, sending to %s:%d", UDP_SERVER_IP, UDP_SERVER_PORT);

    // 设置超时时间，防止 sendto 永久阻塞
    struct timeval timeout;
    timeout.tv_sec = 2;
    timeout.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    int sndbuf = 32 * 1024; setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    uint16_t frame_id = 0;   // 帧号, 每帧+1, 接收端据此精确切分帧边界
    uint32_t frame_count = 0, drop_count = 0;

    while (1) {
        // 1. 获取一帧图像
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) 
        {
            ESP_LOGE(TAG, "Camera capture failed");
            vTaskDelay(100 / portTICK_PERIOD_MS);
            continue;
        }

        // 2. 分包发送逻辑 (协议: 帧号[2B] + 总包数[2B] + 当前包号[2B] + 数据)
        uint8_t *buf = fb->buf;
        size_t len = fb->len;
        size_t chunk_size = 1400; // UDP 安全载荷大小
        int dropped_frame = 0;

        // 计算总包数
        uint16_t total_packets = (len + chunk_size - 1) / chunk_size;
        frame_id++;   // 每帧递增, 接收端靠它区分相邻两帧

        for (uint16_t i = 0; i < total_packets; i++) {
            // 构建包头: 帧号(2B) + 总包数(2B) + 当前包号(2B), 大端序
            uint8_t header[6];
            header[0] = (frame_id >> 8) & 0xFF;
            header[1] = frame_id & 0xFF;
            header[2] = (total_packets >> 8) & 0xFF;
            header[3] = total_packets & 0xFF;
            header[4] = (i >> 8) & 0xFF;
            header[5] = i & 0xFF;

            // 计算当前包的数据长度
            size_t current_chunk_len = chunk_size;
            if ((i + 1) * chunk_size > len) 
                current_chunk_len = len - i * chunk_size;

            // 发送：先发头，再发数据（或者用 scatter-gather，这里简单分两次发）
            // 更好的方式是用一个临时缓冲区拼起来，或者使用 writev (ESP-IDF支持有限)
            // 这里为了省内存，我们直接发两次，接收端需配合处理，
            // 或者分配一个临时大缓冲区 memcpy 进去。
            
            // 方案 A (推荐): 临时缓冲拼接
            uint8_t send_buf[6 + 1400];
            memcpy(send_buf, header, 6);
            memcpy(send_buf + 6, buf + i * chunk_size, current_chunk_len);

            int err = udp_send_packet(sock, &dest_addr, send_buf, 6 + current_chunk_len);
            if (err != 0) {
                dropped_frame = 1;
                break;
            }
            // 每发 8 包让出一次 CPU，给 WiFi/lwIP 回收 pbuf 的机会
            if ((i & 7) == 7) vTaskDelay(pdMS_TO_TICKS(1));
        }

        // 3. 释放图像内存
        esp_camera_fb_return(fb);

        frame_count++;
        if (dropped_frame) drop_count++;
        if ((frame_count % 50) == 0) {
            ESP_LOGI(TAG, "frames=%lu dropped=%lu heap=%u",
                     (unsigned long)frame_count, (unsigned long)drop_count,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        }

        // 控制帧率，例如 20FPS -> 50ms
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    
    if (sock != -1) close(sock);
    vTaskDelete(NULL);
}