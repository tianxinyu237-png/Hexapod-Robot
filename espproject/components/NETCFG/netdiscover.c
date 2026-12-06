#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include "netdiscover.h"
#include "netcfg.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "NETDISCOVER";

#define TASK_STACK   4096
#define TASK_PRIO    3
#define RECV_TIMEOUT_S  2

static volatile bool s_running = false;
static int           s_sock    = -1;
static TaskHandle_t  s_task    = NULL;

static void discover_task(void *arg)
{
    char rx[128];
    struct sockaddr_in from;
    socklen_t from_len;

    ESP_LOGI(TAG, "listening on UDP %d", NETDISCOVER_PORT);

    while (s_running)
    {
        from_len = sizeof(from);
        memset(&from, 0, sizeof(from));

        int n = recvfrom(s_sock, rx, sizeof(rx) - 1, 0,
                         (struct sockaddr *)&from, &from_len);
        if (n < 0)
        {
            /* 超时是正常的：这个 socket 设了 SO_RCVTIMEO，超时返回 EAGAIN/EWOULDBLOCK，
               用来定期检查 s_running，不然任务没法退出 */
            continue;
        }
        rx[n] = '\0';

        /* 只认自己的探测包，别把控制通道的 16 字节二进制包当查询 */
        if (n < 8 || strncmp(rx, NETDISCOVER_QUERY, 8) != 0)
        {
            continue;
        }

        /* 没连上 WiFi 时回一个空 IP 没意义，直接不理 */
        char ip[16] = {0};
        if (NetCfg_GetIp(ip, sizeof(ip)) != ESP_OK)
        {
            continue;
        }

        char tx[64];
        int tx_len = snprintf(tx, sizeof(tx), "HEXAPOD!%s\n", ip);
        sendto(s_sock, tx, tx_len, 0, (struct sockaddr *)&from, from_len);

        char from_ip[16] = {0};
        inet_ntoa_r(from.sin_addr, from_ip, sizeof(from_ip));
        ESP_LOGI(TAG, "discover from %s -> replied %s", from_ip, ip);
    }

    ESP_LOGI(TAG, "task exit");
    s_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t NetDiscover_Start(void)
{
    if (s_running) return ESP_OK;

    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (s_sock < 0)
    {
        ESP_LOGE(TAG, "socket create failed: errno %d", errno);
        return ESP_FAIL;
    }

    /* 收超时，用来在循环里检查 s_running */
    struct timeval tv = { .tv_sec = RECV_TIMEOUT_S, .tv_usec = 0 };
    setsockopt(s_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_port        = htons(NETDISCOVER_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(s_sock, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        ESP_LOGE(TAG, "bind failed: errno %d", errno);
        close(s_sock);
        s_sock = -1;
        return ESP_FAIL;
    }

    s_running = true;
    if (xTaskCreate(discover_task, "netdiscover", TASK_STACK, NULL,
                    TASK_PRIO, &s_task) != pdPASS)
    {
        s_running = false;
        close(s_sock);
        s_sock = -1;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "started");
    return ESP_OK;
}

esp_err_t NetDiscover_Stop(void)
{
    if (!s_running) return ESP_OK;
    s_running = false;
    /* 任务会在下一个 recvfrom 超时后自己退出 */
    if (s_sock >= 0)
    {
        close(s_sock);
        s_sock = -1;
    }
    return ESP_OK;
}

bool NetDiscover_IsRunning(void)
{
    return s_running;
}
