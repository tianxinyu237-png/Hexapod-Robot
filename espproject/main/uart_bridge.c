#include "uart_bridge.h"

#include <string.h>
#include <errno.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_check.h"          /* ESP_RETURN_ON_ERROR 在这个头里 */
#include "lwip/sockets.h"
#include "lwip/inet.h"          /* inet_ntoa */

static const char *TAG = "BRIDGE";

/* ============================================================================
 * UART1 初始化
 * ==========================================================================*/
esp_err_t uart_bridge_init(void)
{
    const uart_config_t cfg = {
        .baud_rate  = BRIDGE_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    /* rx/tx 各 2KB 环形缓冲：一条 16 字节控制包 × 50Hz 才 800B/s，
     * 2KB 足够吸收 WiFi 抖动的突发。 */
    ESP_RETURN_ON_ERROR(uart_driver_install(BRIDGE_UART_NUM, 2048, 2048, 0, NULL, 0),
                        TAG, "uart driver install failed");
    ESP_RETURN_ON_ERROR(uart_param_config(BRIDGE_UART_NUM, &cfg),
                        TAG, "uart param config failed");
    ESP_RETURN_ON_ERROR(uart_set_pin(BRIDGE_UART_NUM,
                                     BRIDGE_UART_TX, BRIDGE_UART_RX,
                                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE),
                        TAG, "uart set pin failed");

    ESP_LOGI(TAG, "UART%d ready: TX=GPIO%d RX=GPIO%d %d bps",
             BRIDGE_UART_NUM, BRIDGE_UART_TX, BRIDGE_UART_RX, BRIDGE_UART_BAUD);
    return ESP_OK;
}

/* ============================================================================
 * UDP 收包转发任务
 *
 * 单向：PC → STM32。STM32 的回传目前没需求，不加双向往返，
 * 免得把 STM32 的调试打印也灌回 PC。
 *
 * 为什么用 UDP 不用 TCP：
 *   1. 端口 8888 是 PC 侧 pc_pad_bridge.py 的默认值，衔接零改动
 *   2. 控制包 50Hz、每包 16 字节，丢一两个靠 STM32 超时保护兜住
 *   3. 无连接 —— PC 脚本重启、断网重连都不用 ESP32 这边重新 accept
 * ==========================================================================*/
static void udp_bridge_task(void *arg)
{
    (void)arg;
    uint8_t buf[128];

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        ESP_LOGE(TAG, "socket() failed: errno=%d", errno);
        vTaskDelete(NULL);
        return;
    }

    /* SO_REUSEADDR：ESP32 软重启后端口能立刻复用 */
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(BRIDGE_UDP_PORT);

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind failed: errno=%d", errno);
        close(fd);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "UDP listening on port %d", BRIDGE_UDP_PORT);

    /* 首次收到包时才打日志，避免每 20ms 刷一行把串口日志淹了 */
    bool logged = false;

    while (1)
    {
        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);

        int n = recvfrom(fd, buf, sizeof(buf), 0,
                         (struct sockaddr *)&peer, &peer_len);
        if (n <= 0) {
            ESP_LOGW(TAG, "recvfrom error: errno=%d", errno);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!logged) {
            ESP_LOGI(TAG, "first packet from %s (%d bytes)",
                     inet_ntoa(peer.sin_addr), n);
            logged = true;
        }

        /* 回显：收到几个就回几个字节给发件人。
         * 用途 —— 远端（PC）用同一个 socket 发完立刻 recv，
         * 收到 "PONG n" 就证明"去程也通"。
         * 之前只验证了 ESP32→PC（摄像头推流正常），
         * PC→ESP32 一直是 ping 通、UDP 全丢，靠这个回显一次定案。
         * 不影响转发逻辑，只是多一个响应包（每包 7 字节）。 */
        char echo[16];
        int elen = snprintf(echo, sizeof(echo), "PONG %d", n);
        sendto(fd, echo, elen, 0, (struct sockaddr *)&peer, peer_len);

        /* 原样转发。UDP 一包就是一个完整数据报，不存在粘包；
         * 但 PC 侧发的可能不是整帧（调试台手动发单字节），
         * 所以 STM32 那边的 'H''X' 状态机仍然是唯一权威。 */
        uart_write_bytes(BRIDGE_UART_NUM, (const char *)buf, n);
    }
}

void uart_bridge_start(void)
{
    /* 4KB 栈：任务里只有几个局部变量 + 128B buf，4KB 富余。
     * 优先级 6 略高于摄像头的 5 —— 控制指令比视频帧重要，
     * 丢一帧画面无所谓，丢一个控制包机器人会顿一下。 */
    xTaskCreate(udp_bridge_task, "udp_bridge", 4 * 1024, NULL, 6, NULL);
}
