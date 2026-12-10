// esp-vicon: a plain WiFi <-> UART MAVLink bridge.
//   laptop (Vicon pose as MAVLink) --UDP 8888--> ESP32 --UART--> PX4
//   PX4 MAVLink --UART--> ESP32 --UDP--> HOST_IP:14550 (QGroundControl)
// The ESP32 never parses MAVLink: laptop/vicon_bridge.py builds the messages.

#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

#define PX4_UART    UART_NUM_1
#define UDP_IN_PORT 8888   // vicon_bridge.py and QGC send here
#define QGC_PORT    14550  // QGC listens here
#define BUF_LEN     1024

static const char *TAG = "esp-vicon";
static EventGroupHandle_t s_wifi_events;

static uint32_t ip_or_abort(const char *what, const char *s)
{
    uint32_t a = esp_ip4addr_aton(s);
    if (a == IPADDR_NONE) {
        ESP_LOGE(TAG, "Bad %s IP in menuconfig: '%s'", what, s);
        abort();
    }
    return a;
}

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi lost, reconnecting...");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_wifi_events, BIT0);
    }
}

static void wifi_connect(void)
{
    s_wifi_events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();

    // Static IP so the laptop always knows where the drone is.
    esp_err_t err = esp_netif_dhcpc_stop(netif);
    if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) {
        ESP_ERROR_CHECK(err);
    }
    esp_netif_ip_info_t ip = {
        .ip.addr      = ip_or_abort("drone", CONFIG_DRONE_IP),
        .gw.addr      = ip_or_abort("gateway", CONFIG_WIFI_GATEWAY),
        .netmask.addr = ip_or_abort("netmask", CONFIG_WIFI_NETMASK),
    };
    ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &ip));

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, on_wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi_event, NULL));

    wifi_config_t wc = {0};
    strncpy((char *)wc.sta.ssid, CONFIG_WIFI_SSID, sizeof(wc.sta.ssid));
    strncpy((char *)wc.sta.password, CONFIG_WIFI_PASSWORD, sizeof(wc.sta.password));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));  // no modem sleep: lower, steadier pose latency
    esp_wifi_connect();

    ESP_LOGI(TAG, "Connecting to '%s'...", CONFIG_WIFI_SSID);
    xEventGroupWaitBits(s_wifi_events, BIT0, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "WiFi up. Drone IP %s", CONFIG_DRONE_IP);
}

static void uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate  = CONFIG_PX4_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(PX4_UART, 4096, 2048, 0, NULL, ESP_INTR_FLAG_IRAM));
    ESP_ERROR_CHECK(uart_param_config(PX4_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(PX4_UART, CONFIG_PX4_TX_PIN, CONFIG_PX4_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "PX4 UART: TX=GPIO%d RX=GPIO%d @ %d baud",
             CONFIG_PX4_TX_PIN, CONFIG_PX4_RX_PIN, CONFIG_PX4_BAUD);
}

static int udp_open(void)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in me = {
        .sin_family      = AF_INET,
        .sin_port        = htons(UDP_IN_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (s < 0 || bind(s, (struct sockaddr *)&me, sizeof(me)) < 0) {
        ESP_LOGE(TAG, "Cannot open UDP port %d", UDP_IN_PORT);
        abort();
    }
    return s;
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();  // WiFi keeps its calibration in NVS
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    uart_init();
    wifi_connect();
    int sock = udp_open();
    struct sockaddr_in qgc = {
        .sin_family      = AF_INET,
        .sin_port        = htons(QGC_PORT),
        .sin_addr.s_addr = ip_or_abort("laptop", CONFIG_HOST_IP),
    };
    ESP_LOGI(TAG, "Bridge up: UDP :%d -> PX4, PX4 -> %s:%d", UDP_IN_PORT, CONFIG_HOST_IP, QGC_PORT);

    static uint8_t buf[BUF_LEN];
    uint32_t to_px4 = 0, from_px4 = 0;
    TickType_t last_log = xTaskGetTickCount();

    for (;;) {
        // Laptop -> PX4. Each datagram holds whole MAVLink frames, so frames never interleave.
        int n;
        while ((n = recv(sock, buf, sizeof(buf), MSG_DONTWAIT)) > 0) {
            uart_write_bytes(PX4_UART, buf, n);
            to_px4 += n;
        }

        // PX4 -> QGC. QGC re-assembles frames split across datagrams.
        size_t avail = 0;
        uart_get_buffered_data_len(PX4_UART, &avail);
        if (avail > 0) {
            n = uart_read_bytes(PX4_UART, buf, avail < sizeof(buf) ? avail : sizeof(buf), 0);
            if (n > 0) {
                sendto(sock, buf, n, 0, (struct sockaddr *)&qgc, sizeof(qgc));
                from_px4 += n;
            }
        }

        // "laptop->PX4 0 B" means the laptop isn't reaching us; "PX4->QGC 0 B" means a wiring/baud problem.
        if (xTaskGetTickCount() - last_log >= pdMS_TO_TICKS(5000)) {
            ESP_LOGI(TAG, "last 5 s: laptop->PX4 %lu B, PX4->QGC %lu B",
                     (unsigned long)to_px4, (unsigned long)from_px4);
            to_px4 = from_px4 = 0;
            last_log = xTaskGetTickCount();
        }

        vTaskDelay(1);  // 1 ms tick (sdkconfig.defaults): adds at most 1 ms latency
    }
}
