#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DRONE_AP_SSID      "ESP32S3-Drone-AP"
#define DRONE_AP_PASS      "drone1234"
#define DRONE_AP_CHANNEL   1
#define DRONE_AP_MAX_CONN  2
#define DRONE_UDP_PORT     4210
#define DRONE_TELEM_PORT   4211
#define UDP_FAILSAFE_MS    400

typedef struct {
    uint16_t throttle;   // 0..1000
    int16_t  roll;       // -500..500 (mapped to target angle)
    int16_t  pitch;      // -500..500
    int16_t  yaw;        // -500..500 (mapped to target rate)
    bool     armed;      // false = motors forced to 0
    bool     failsafe;   // true if UDP link timed out (> UDP_FAILSAFE_MS)
    uint32_t last_rx_ms; // timestamp of last valid UDP packet
    uint32_t rx_packets; // total valid UDP packets received
} flight_setpoint_t;

/**
 * @brief Start Wi-Fi SoftAP (with modem sleep disabled) and launch the
 *        Core 0 UDP receiver task on port 4210.
 */
esp_err_t wifi_udp_start(void);

/**
 * @brief Thread-safe copy of the latest pilot setpoints (for Core 1).
 *        Automatically enforces failsafe (armed=false, throttle=0) if
 *        no UDP packet arrived within UDP_FAILSAFE_MS.
 */
void wifi_udp_get_setpoint(flight_setpoint_t *out);

/**
 * @brief Scan nearby 2.4 GHz Wi-Fi networks and print results to stdout.
 */
void wifi_udp_scan_networks(void);

/**
 * @brief Print current SoftAP IP, MAC, and UDP link status to stdout.
 */
void wifi_udp_print_status(void);

/**
 * @brief Register callback for ASCII commands sent over UDP as "CMD:<command>".
 */
void wifi_udp_set_cmd_handler(void (*handler)(const char *cmd));

/**
 * @brief Send a telemetry line over UDP port 4211 to the latest peer IP.
 */
void wifi_udp_send_telemetry(const char *line);

#ifdef __cplusplus
}
#endif
