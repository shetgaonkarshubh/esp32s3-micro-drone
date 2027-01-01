#include "wifi_udp.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <errno.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "wifi_udp";

static portMUX_TYPE s_setpoint_mux = portMUX_INITIALIZER_UNLOCKED;
static int s_udp_sock = -1;
static struct sockaddr_in s_peer_addr;
static bool s_has_peer = false;
static void (*s_cmd_handler)(const char *cmd) = NULL;
static flight_setpoint_t s_setpoint = {
    .throttle = 0,
    .roll = 0,
    .pitch = 0,
    .yaw = 0,
    .armed = false,
    .failsafe = true,
    .last_rx_ms = 0,
    .rx_packets = 0,
};

static inline uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static uint16_t clamp_u16(int32_t v, uint16_t lo, uint16_t hi) {
    if (v < (int32_t)lo) return lo;
    if (v > (int32_t)hi) return hi;
    return (uint16_t)v;
}

static int16_t clamp_i16(int32_t v, int16_t lo, int16_t hi) {
    if (v < (int32_t)lo) return lo;
    if (v > (int32_t)hi) return hi;
    return (int16_t)v;
}

/**
 * Parse either:
 *  - Binary 12-byte packet: [0xAA, 0x55, thr_H, thr_L, roll_H, roll_L,
 *                            pitch_H, pitch_L, yaw_H, yaw_L, arm, xor_crc]
 *    where xor_crc = XOR of bytes[2..10]
 *  - ASCII CSV: "T,R,P,Y,A" (e.g. "200,0,0,0,1") for quick terminal testing
 */
static bool parse_udp_packet(const uint8_t *buf, int len,
                             uint16_t *thr, int16_t *roll,
                             int16_t *pitch, int16_t *yaw, bool *arm) {
    if (len == 12 && buf[0] == 0xAA && buf[1] == 0x55) {
        uint8_t crc = 0;
        for (int i = 2; i <= 10; i++) {
            crc ^= buf[i];
        }
        if (crc != buf[11]) {
            return false;
        }
        *thr   = clamp_u16((int32_t)((buf[2] << 8) | buf[3]), 0, 1000);
        *roll  = clamp_i16((int16_t)((buf[4] << 8) | buf[5]), -500, 500);
        *pitch = clamp_i16((int16_t)((buf[6] << 8) | buf[7]), -500, 500);
        *yaw   = clamp_i16((int16_t)((buf[8] << 8) | buf[9]), -500, 500);
        *arm   = (buf[10] != 0);
        return true;
    }

    if (len > 0 && len < 64) {
        char text[64];
        memcpy(text, buf, (size_t)len);
        text[len] = '\0';

        int t = 0, r = 0, p = 0, y = 0, a = 0;
        if (sscanf(text, "%d,%d,%d,%d,%d", &t, &r, &p, &y, &a) == 5) {
            *thr   = clamp_u16(t, 0, 1000);
            *roll  = clamp_i16(r, -500, 500);
            *pitch = clamp_i16(p, -500, 500);
            *yaw   = clamp_i16(y, -500, 500);
            *arm   = (a != 0);
            return true;
        }
    }

    return false;
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    (void)arg;
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *ev = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "Station connected: " MACSTR ", AID=%d", MAC2STR(ev->mac), ev->aid);
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *ev = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGW(TAG, "Station disconnected: " MACSTR ", AID=%d", MAC2STR(ev->mac), ev->aid);
    }
}

static void udp_rx_task(void *arg) {
    (void)arg;
    ESP_LOGI(TAG, "UDP RX task running on Core %d (port %d)",
             xPortGetCoreID(), DRONE_UDP_PORT);

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create UDP socket (errno=%d)", errno);
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(DRONE_UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "UDP bind failed (errno=%d)", errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }
    s_udp_sock = sock;

    uint8_t rx_buf[128];
    struct sockaddr_in src_addr;
    socklen_t socklen = sizeof(src_addr);

    while (1) {
        socklen = sizeof(src_addr);
        int len = recvfrom(sock, rx_buf, sizeof(rx_buf), 0,
                           (struct sockaddr *)&src_addr, &socklen);
        if (len < 0) {
            ESP_LOGW(TAG, "recvfrom error (errno=%d)", errno);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* Remember peer IP for UDP telemetry replies on DRONE_TELEM_PORT. */
        taskENTER_CRITICAL(&s_setpoint_mux);
        s_peer_addr = src_addr;
        s_peer_addr.sin_port = htons(DRONE_TELEM_PORT);
        s_has_peer = true;
        taskEXIT_CRITICAL(&s_setpoint_mux);

        if (len > 4 && len < 64 && strncmp((const char *)rx_buf, "CMD:", 4) == 0) {
            char cmd[64];
            size_t clen = (size_t)(len - 4);
            memcpy(cmd, rx_buf + 4, clen);
            cmd[clen] = '\0';
            while (clen > 0 && (cmd[clen - 1] == '\n' || cmd[clen - 1] == '\r' || cmd[clen - 1] == ' ')) {
                cmd[--clen] = '\0';
            }
            if (clen > 0 && s_cmd_handler != NULL) {
                s_cmd_handler(cmd);
            }
            continue;
        }

        if (len >= 5 && len < 16 && strncmp((const char *)rx_buf, "HELLO", 5) == 0) {
            continue;
        }

        uint16_t thr = 0;
        int16_t roll = 0, pitch = 0, yaw = 0;
        bool arm = false;

        if (parse_udp_packet(rx_buf, len, &thr, &roll, &pitch, &yaw, &arm)) {
            uint32_t t_ms = now_ms();
            taskENTER_CRITICAL(&s_setpoint_mux);
            s_setpoint.throttle = arm ? thr : 0;
            s_setpoint.roll = roll;
            s_setpoint.pitch = pitch;
            s_setpoint.yaw = yaw;
            s_setpoint.armed = arm;
            s_setpoint.failsafe = false;
            s_setpoint.last_rx_ms = t_ms;
            s_setpoint.rx_packets++;
            taskEXIT_CRITICAL(&s_setpoint_mux);
        }
    }
}

esp_err_t wifi_udp_start(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid = DRONE_AP_SSID,
            .ssid_len = strlen(DRONE_AP_SSID),
            .channel = DRONE_AP_CHANNEL,
            .password = DRONE_AP_PASS,
            .max_connection = DRONE_AP_MAX_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = {
                .required = false,
            },
        },
    };

    // APSTA allows both SoftAP control and optional SCAN from CLI
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Critical: disable Wi-Fi power-save to avoid 20-100+ ms UDP latency spikes
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_LOGI(TAG, "SoftAP started: SSID='%s' PASS='%s' IP=192.168.4.1 (PS=NONE)",
             DRONE_AP_SSID, DRONE_AP_PASS);

    xTaskCreatePinnedToCore(udp_rx_task, "udp_rx", 4096, NULL, 5, NULL, 0);
    return ESP_OK;
}

void wifi_udp_get_setpoint(flight_setpoint_t *out) {
    uint32_t t_ms = now_ms();

    taskENTER_CRITICAL(&s_setpoint_mux);
    *out = s_setpoint;
    taskEXIT_CRITICAL(&s_setpoint_mux);

    // Link-loss failsafe: disarm & zero throttle if UDP packets stop
    if (out->rx_packets == 0 || (t_ms - out->last_rx_ms) > UDP_FAILSAFE_MS) {
        out->armed = false;
        out->throttle = 0;
        out->failsafe = true;
    }
}

void wifi_udp_scan_networks(void) {
    printf("\n[SCAN] Scanning 2.4 GHz Wi-Fi networks...\n");
    wifi_scan_config_t scan_cfg = {0};
    esp_err_t err = esp_wifi_scan_start(&scan_cfg, true);
    if (err != ESP_OK) {
        printf("[SCAN] Failed: %s\n", esp_err_to_name(err));
        return;
    }

    uint16_t count = 0;
    esp_wifi_scan_get_ap_num(&count);
    if (count == 0) {
        printf("[SCAN] No networks found.\n");
        return;
    }

    uint16_t max_ap = (count > 16) ? 16 : count;
    wifi_ap_record_t *list = calloc(max_ap, sizeof(wifi_ap_record_t));
    if (!list) return;

    esp_wifi_scan_get_ap_records(&max_ap, list);
    printf("[SCAN] Found %u network(s) (showing %u):\n", count, max_ap);
    for (uint16_t i = 0; i < max_ap; i++) {
        printf("  %2u: %-32s | %4d dBm | ch %2u | %s\n",
               i + 1,
               (const char *)list[i].ssid,
               list[i].rssi,
               list[i].primary,!
               (list[i].authmode == WIFI_AUTH_OPEN) ? "OPEN" : "SECURED");
    }
    free(list);
}

void wifi_udp_print_status(void) {
    uint8_t mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_AP, mac);

    flight_setpoint_t sp;
    wifi_udp_get_setpoint(&sp);

    printf("[STATUS] SoftAP SSID='%s' IP=192.168.4.1 MAC=" MACSTR "\n",
           DRONE_AP_SSID, MAC2STR(mac));
    printf("         UDP Port=%d | RX Pkts=%lu | Armed=%d | Failsafe=%d | "
           "Thr=%u R=%d P=%d Y=%d\n",
           DRONE_UDP_PORT,
           (unsigned long)sp.rx_packets,
           sp.armed ? 1 : 0,
           sp.failsafe ? 1 : 0,
           sp.throttle, sp.roll, sp.pitch, sp.yaw);
}

void wifi_udp_set_cmd_handler(void (*handler)(const char *cmd)) {
    s_cmd_handler = handler;
}

void wifi_udp_send_telemetry(const char *line) {
    if (s_udp_sock < 0 || line == NULL) {
        return;
    }
    struct sockaddr_in dst;
    bool has_peer;
    taskENTER_CRITICAL(&s_setpoint_mux);
    has_peer = s_has_peer;
    dst = s_peer_addr;
    taskEXIT_CRITICAL(&s_setpoint_mux);
    if (!has_peer) {
        return;
    }
    (void)sendto(s_udp_sock, line, strlen(line), MSG_DONTWAIT,
                 (struct sockaddr *)&dst, sizeof(dst));
}
