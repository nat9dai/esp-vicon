// esp-vicon: feed OptiTrack Motive poses to PX4 over WiFi, and bridge QGroundControl.
//   Motive VRPN server --TCP 3883--> ESP32 --VISION_POSITION_ESTIMATE, UART--> PX4
//   laptop MAVLink (QGC) --UDP 8888--> ESP32 --UART--> PX4
//   PX4 MAVLink --UART--> ESP32 --UDP--> HOST_IP:14550 (QGroundControl) and :14540 (laptop/circle.py)
// The ESP32 also sends its own status to QGC as STATUSTEXT, so problems show without USB.

#include <stdio.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"
#include "mocap.h"

#define PX4_UART      UART_NUM_1
#define UDP_IN_PORT   8888   // QGC and other laptop MAVLink send here
#define QGC_PORT      14550  // QGC listens here
#define SCRIPT_PORT   14540  // laptop scripts listen here, so they run next to QGC
#define BUF_LEN       1024
#define MAV_SYSID     1
#define MAV_COMPID    197    // MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY

static const char *TAG = "esp-vicon";
static EventGroupHandle_t s_wifi_events;

// Newest pose from the VRPN task, for the main loop.
static portMUX_TYPE s_pose_lock = portMUX_INITIALIZER_UNLOCKED;
static struct {
    double pos[3], q[4];  // Motive Z-up world: m, (x, y, z, w)
    uint32_t seq;         // +1 per fresh report of our body
    uint32_t stale;       // +1 per frozen report (not forwarded)
} s_pose;
static volatile bool s_vrpn_up;  // TCP connected and cookies swapped
static vrpn_state_t s_vrpn;      // read by the main loop only for logs; names only ever grow

static uint32_t ip_or_abort(const char *what, const char *s)
{
    uint32_t a = esp_ip4addr_aton(s);
    if (a == IPADDR_NONE) {
        ESP_LOGE(TAG, "Bad %s IP in the config: '%s'", what, s);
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

    // Static IP so the laptop and Motive always know where the drone is.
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
    ESP_ERROR_CHECK(uart_driver_install(PX4_UART, 8192, 2048, 0, NULL, ESP_INTR_FLAG_IRAM));  // 8 KB = 27 ms at 3 Mbaud
    ESP_ERROR_CHECK(uart_param_config(PX4_UART, &cfg));
    // Empty the 128-byte FIFO at half full: at 3 Mbaud the default (120) leaves 27 us before bytes
    // are lost, less than a WiFi interrupt can take.
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(PX4_UART, 64));
    ESP_ERROR_CHECK(uart_set_pin(PX4_UART, CONFIG_PX4_TX_PIN, CONFIG_PX4_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "PX4 UART: TX=GPIO%d RX=GPIO%d @ %d baud",
             CONFIG_PX4_TX_PIN, CONFIG_PX4_RX_PIN, CONFIG_PX4_BAUD);
}

static int udp_open(int port)
{
    int s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in me = {
        .sin_family      = AF_INET,
        .sin_port        = htons(port),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (s < 0 || bind(s, (struct sockaddr *)&me, sizeof(me)) < 0) {
        ESP_LOGE(TAG, "Cannot open UDP port %d", port);
        abort();
    }
    return s;
}

static bool read_full(int s, uint8_t *buf, size_t n)
{
    while (n > 0) {
        int r = recv(s, buf, n, 0);
        if (r <= 0) {
            return false;
        }
        buf += r;
        n -= r;
    }
    return true;
}

// Keep one TCP connection to Motive's VRPN server and publish each fresh report of our body.
static void vrpn_task(void *arg)
{
    const struct sockaddr_in motive = {
        .sin_family      = AF_INET,
        .sin_port        = htons(VRPN_PORT),
        .sin_addr.s_addr = ip_or_abort("Motive", CONFIG_MOCAP_IP),
    };
    static uint8_t msg[512];
    for (;;) {
        int s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        // Motive goes quiet while nothing is tracked, so probe instead of timing out reads:
        // a dead link is dropped after ~5 s of unanswered keepalives.
        int one = 1, idle = 2, intvl = 1, cnt = 3;
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        setsockopt(s, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
        setsockopt(s, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
        setsockopt(s, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
        setsockopt(s, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
        uint8_t cookie[VRPN_COOKIE_LEN];
        vrpn_cookie(cookie);
        if (connect(s, (const struct sockaddr *)&motive, sizeof(motive)) == 0 &&
            send(s, cookie, sizeof(cookie), 0) == sizeof(cookie) &&
            read_full(s, cookie, sizeof(cookie)) && vrpn_cookie_ok(cookie)) {
            ESP_LOGI(TAG, "VRPN: connected to %s (%.16s)", CONFIG_MOCAP_IP, (const char *)cookie);
            vrpn_init(&s_vrpn, CONFIG_MOCAP_BODY);
            s_vrpn_up = true;
            while (read_full(s, msg, VRPN_HDR_LEN)) {
                size_t size = vrpn_msg_size(msg);
                if (size == 0) {
                    break;  // out of step with the stream: reconnect
                }
                if (size > sizeof(msg)) {  // not a tracker report: drop it
                    size_t left = size - VRPN_HDR_LEN;
                    while (left > 0 && read_full(s, msg, left < sizeof(msg) ? left : sizeof(msg))) {
                        left -= left < sizeof(msg) ? left : sizeof(msg);
                    }
                    continue;
                }
                if (!read_full(s, msg + VRPN_HDR_LEN, size - VRPN_HDR_LEN)) {
                    break;
                }
                double pos[3], q[4];
                mocap_result_t r = vrpn_feed(&s_vrpn, msg, size, pos, q);
                if (r == MOCAP_NONE) {
                    continue;
                }
                taskENTER_CRITICAL(&s_pose_lock);
                if (r == MOCAP_OK) {
                    memcpy(s_pose.pos, pos, sizeof(pos));
                    memcpy(s_pose.q, q, sizeof(q));
                    s_pose.seq++;
                } else {
                    s_pose.stale++;
                }
                taskEXIT_CRITICAL(&s_pose_lock);
            }
            ESP_LOGW(TAG, "VRPN: connection to %s lost", CONFIG_MOCAP_IP);
        }
        s_vrpn_up = false;
        close(s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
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
    int sock = udp_open(UDP_IN_PORT);
    struct sockaddr_in qgc = {
        .sin_family      = AF_INET,
        .sin_port        = htons(QGC_PORT),
        .sin_addr.s_addr = ip_or_abort("laptop", CONFIG_HOST_IP),
    };
    struct sockaddr_in script = qgc;
    script.sin_port = htons(SCRIPT_PORT);
    ESP_LOGI(TAG, "Bridge up: UDP :%d -> PX4, PX4 -> %s:%d and :%d", UDP_IN_PORT, CONFIG_HOST_IP, QGC_PORT, SCRIPT_PORT);

    xTaskCreate(vrpn_task, "vrpn", 4096, NULL, 5, NULL);  // above app_main, so reports are read at once
    ESP_LOGI(TAG, "Motive: reading VRPN from %s:%d for '%s', up to %d Hz to PX4",
             CONFIG_MOCAP_IP, VRPN_PORT, CONFIG_MOCAP_BODY, CONFIG_MOCAP_RATE_HZ);

    static uint8_t buf[BUF_LEN], mav[MAV_MAX_LEN];
    static char status[96], last_status[96];
    const int64_t period_us = 1000000 / CONFIG_MOCAP_RATE_HZ;
    int64_t next_pose_us = 0, last_status_us = 0;
    double mpos[3], mq[4];
    float pos[3] = {0}, att[3] = {0};
    uint8_t seq_px4 = 0, seq_qgc = 0;  // one sequence per receiver, or each counts the other's as lost
    uint32_t to_px4 = 0, from_px4 = 0, sent = 0, seen_seq = 0, log_seq = 0, log_stale = 0;
    TickType_t last_log = xTaskGetTickCount();

    for (;;) {
        // Laptop -> PX4. Each datagram holds whole MAVLink frames, so frames never interleave.
        int n;
        while ((n = recv(sock, buf, sizeof(buf), MSG_DONTWAIT)) > 0) {
            uart_write_bytes(PX4_UART, buf, n);
            to_px4 += n;
        }

        // Motive -> PX4: take the newest report, if there is a new one.
        int64_t now = esp_timer_get_time();
        bool fresh = false;
        uint32_t reports, stale;
        taskENTER_CRITICAL(&s_pose_lock);
        if (s_pose.seq != seen_seq) {
            fresh = true;
            seen_seq = s_pose.seq;
            memcpy(mpos, s_pose.pos, sizeof(mpos));
            memcpy(mq, s_pose.q, sizeof(mq));
        }
        reports = s_pose.seq - log_seq;
        stale = s_pose.stale - log_stale;
        taskEXIT_CRITICAL(&s_pose_lock);

        // Send on a fixed schedule; a little early is fine so input jitter doesn't halve the rate.
        if (fresh && now >= next_pose_us - period_us / 8) {
            enu_to_px4(mpos, mq, pos, att);
            // usec is in ESP32 boot time. PX4 stamps on arrival unless MAVLink timesync converged;
            // EKF2_EV_DELAY covers the lag.
            size_t m = mav_vision_pack(mav, seq_px4++, MAV_SYSID, MAV_COMPID, (uint64_t)now, pos, att);
            uart_write_bytes(PX4_UART, mav, m);
            sent++;
            next_pose_us += period_us;
            if (next_pose_us <= now) {
                next_pose_us = now + period_us;  // fell behind (gap in the stream): restart the schedule
            }
        }

        // PX4 -> QGC. QGC re-assembles frames split across datagrams.
        size_t avail = 0;
        uart_get_buffered_data_len(PX4_UART, &avail);
        if (avail > 0) {
            n = uart_read_bytes(PX4_UART, buf, avail < sizeof(buf) ? avail : sizeof(buf), 0);
            if (n > 0) {
                sendto(sock, buf, n, 0, (struct sockaddr *)&qgc, sizeof(qgc));
                sendto(sock, buf, n, 0, (struct sockaddr *)&script, sizeof(script));
                from_px4 += n;
            }
        }

        if (xTaskGetTickCount() - last_log >= pdMS_TO_TICKS(5000)) {
            ESP_LOGI(TAG, "last 5 s: laptop->PX4 %lu B, PX4->QGC %lu B",
                     (unsigned long)to_px4, (unsigned long)from_px4);
            uint8_t severity = 4;  // MAV_SEVERITY_WARNING
            if (!s_vrpn_up) {
                snprintf(status, sizeof(status), "Mocap: no VRPN from Motive %s", CONFIG_MOCAP_IP);
            } else if (s_vrpn.sender < 0) {
                snprintf(status, sizeof(status), "Mocap: no rigid body '%s'", CONFIG_MOCAP_BODY);
                ESP_LOGW(TAG, "Motive rigid bodies: %s", s_vrpn.names[0] ? s_vrpn.names : "(none yet)");
            } else if (reports == 0) {
                snprintf(status, sizeof(status), "Mocap: '%s' not tracked%s", CONFIG_MOCAP_BODY,
                         stale ? " (frozen)" : "");
            } else {
                snprintf(status, sizeof(status), "Mocap: tracking '%s'", CONFIG_MOCAP_BODY);
                severity = 6;  // MAV_SEVERITY_INFO
                ESP_LOGI(TAG, "Motive: %lu reports, %lu poses -> PX4, %lu frozen | x=%+.2f y=%+.2f z=%+.2f m yaw=%+.1f deg",
                         (unsigned long)reports, (unsigned long)sent, (unsigned long)stale,
                         pos[0], pos[1], pos[2], att[2] * 57.29578f);
            }
            if (severity == 4) {
                ESP_LOGW(TAG, "%s", status);
            }
            // Tell QGC when the status changes; repeat warnings every 30 s.
            if (strcmp(status, last_status) != 0 || (severity == 4 && now - last_status_us > 30000000)) {
                sendto(sock, mav, mav_statustext_pack(mav, seq_qgc++, MAV_SYSID, MAV_COMPID, severity, status),
                       0, (struct sockaddr *)&qgc, sizeof(qgc));
                strcpy(last_status, status);
                last_status_us = now;
            }
            to_px4 = from_px4 = sent = 0;
            log_seq += reports;
            log_stale += stale;
            last_log = xTaskGetTickCount();
        }

        vTaskDelay(1);  // 1 ms tick (sdkconfig.defaults): adds at most 1 ms latency
    }
}
