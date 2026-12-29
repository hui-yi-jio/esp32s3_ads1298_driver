#include <stdio.h>
#include "wifi.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "nvs_flash.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

static int s_udp;
static int s_udp_rx = -1;
static struct sockaddr_in s_dst;
static float s_imu[6];
static bool s_imu_valid;
static SemaphoreHandle_t s_imu_mutex;

#define UDP_RX_PORT 10455       
#define EXPECTED_SRC_IP "192.168.4.10"
#define FLOAT_COUNT 6
#define EXPECTED_BYTES (sizeof(float) * FLOAT_COUNT)
void wifi_init()
{
    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    wcfg.dynamic_tx_buf_num = 128; 
    wifi_config_t ap = {
        .ap = {
            .ssid = "ads1298",
            .password = "aaaaaaaa",
            .ssid_len = 0,
            .channel = 9,   
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .beacon_interval = 100,
            .dtim_period = 1,
        },
    };

    nvs_flash_init();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_ap();
    esp_wifi_init(&wcfg);
    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    esp_wifi_start();

    /* UDP */
    s_udp = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    s_dst.sin_family = AF_INET;
    s_dst.sin_port = htons(10454);
    /* 单播到接收端 PC；500Hz 下广播会受 802.11b 1Mbps 基本速率和 TX 缓冲限制 */
    s_dst.sin_addr.s_addr = inet_addr("192.168.4.2");

    s_imu_mutex = xSemaphoreCreateMutex();
    s_udp_rx = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in rx_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(UDP_RX_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    bind(s_udp_rx, (struct sockaddr *)&rx_addr, sizeof(rx_addr));
}

void wifi_udp_send(const void *data, size_t len)
{
    if (s_udp >= 0 && data != NULL && len > 0) {
        sendto(s_udp, data, len, 0, (struct sockaddr *)&s_dst, sizeof(s_dst));
    }
}
bool wifi_imu_get(float out[FLOAT_COUNT])
{
    if (s_imu_mutex == NULL) return false;
    if (xSemaphoreTake(s_imu_mutex, pdMS_TO_TICKS(10)) != pdTRUE) return false;
    bool ok = s_imu_valid;
    if (ok) memcpy(out, s_imu, sizeof(s_imu));
    xSemaphoreGive(s_imu_mutex);
    return ok;
}

void udp_rx_task(void *arg)
{
    uint8_t buf[EXPECTED_BYTES + 64];
    struct sockaddr_in src_addr;
    socklen_t addr_len;
    in_addr_t expected_ip = inet_addr(EXPECTED_SRC_IP);

    while (1) {
        addr_len = sizeof(src_addr);
        int len = recvfrom(s_udp_rx, buf, sizeof(buf), 0,
                           (struct sockaddr *)&src_addr, &addr_len);
        if (len < (int)EXPECTED_BYTES) continue;
        if (src_addr.sin_addr.s_addr != expected_ip) continue;
        float values[FLOAT_COUNT];
        memcpy(values, buf, sizeof(values));
        if (xSemaphoreTake(s_imu_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            memcpy(s_imu, values, sizeof(s_imu));
            s_imu_valid = true;
            xSemaphoreGive(s_imu_mutex);
        }
    }
}
