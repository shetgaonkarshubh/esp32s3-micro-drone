#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "fpga_protocol.h"
#include "wifi_udp.h"

static const char *TAG = "motor27_wifi";

#define FPGA_UART            UART_NUM_1
#define FPGA_TX_PIN          16
#define FPGA_RX_PIN          18
#define LOOP_PERIOD_MS       20
#define ARM_TIMEOUT_US       300000
#define TELEMETRY_TIMEOUT_US 100000
#define MAX_BENCH_DUTY       409 // 40% of 1023 max 10-bit PWM for bench safety

typedef enum {
    M28_IDLE = 0,
    M28_ARMING,
    M28_RUNNING,
} m28_state_t;

void run_motor27_wifi(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    const uart_config_t cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(FPGA_UART, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(FPGA_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(FPGA_UART, FPGA_TX_PIN, FPGA_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_ERROR_CHECK(wifi_udp_start());

    ESP_LOGI(TAG, "Motor 27 (M1 / FPGA pin 27) Wi-Fi ON/OFF bench mode ready.");
    ESP_LOGI(TAG, "Connect to SoftAP '%s' (pass '%s') -> UDP 192.168.4.1:%d",
             DRONE_AP_SSID, DRONE_AP_PASS, DRONE_UDP_PORT);

    fpga_parser_t parser = {0};
    fpga_telemetry_t telemetry = {0};
    int64_t last_rx = 0;
    int64_t arm_deadline = 0;
    m28_state_t state = M28_IDLE;
    uint32_t ticks = 0;

    TickType_t next_wake = xTaskGetTickCount();

    for (;;) {
        uint8_t buffer[64];
        int count = uart_read_bytes(FPGA_UART, buffer, sizeof(buffer), 0);
        for (int i = 0; i < count; ++i) {
            fpga_telemetry_t frame;
            if (fpga_parse_byte(&parser, buffer[i], &frame) &&
                (!last_rx || frame.sequence != telemetry.sequence)) {
                telemetry = frame;
                last_rx = esp_timer_get_time();
            }
        }

        const int64_t now = esp_timer_get_time();
        const bool healthy = last_rx != 0 &&
                             (now - last_rx) <= TELEMETRY_TIMEOUT_US &&
                             !(telemetry.status & (STATUS_WATCHDOG | STATUS_FAILSAFE | STATUS_KILL));
        const uint8_t arm_state = telemetry.status & STATUS_ARM_MASK;

        flight_setpoint_t sp;
        wifi_udp_get_setpoint(&sp);
        const bool want_on = sp.rx_packets > 0 && !sp.failsafe && sp.armed && sp.throttle > 0;

        if (!healthy || !want_on) {
            if (state != M28_IDLE) {
                ESP_LOGI(TAG, "Motor 27 OFF (healthy=%d want_on=%d)", healthy, want_on);
            }
            state = M28_IDLE;
        } else {
            if (state == M28_IDLE) {
                if (arm_state == STATUS_ARMED) {
                    state = M28_RUNNING;
                } else if (arm_state == STATUS_DISARMED) {
                    state = M28_ARMING;
                    arm_deadline = now + ARM_TIMEOUT_US;
                    ESP_LOGI(TAG, "Requesting FPGA arm for Motor 27...");
                }
            } else if (state == M28_ARMING) {
                if (arm_state == STATUS_ARMED) {
                    state = M28_RUNNING;
                    ESP_LOGI(TAG, "FPGA armed -> Motor 27 ON");
                } else if (now >= arm_deadline) {
                    ESP_LOGW(TAG, "FPGA arm timeout");
                    state = M28_IDLE;
                }
            } else if (state == M28_RUNNING) {
                if (arm_state != STATUS_ARMED) {
                    ESP_LOGW(TAG, "FPGA left armed state -> Motor 27 OFF");
                    state = M28_IDLE;
                }
            }
        }

        uint16_t duty[4] = {0, 0, 0, 0};
        if (state == M28_RUNNING) {
            uint16_t d = sp.throttle;
            if (d > MAX_BENCH_DUTY) {
                d = MAX_BENCH_DUTY;
            }
            duty[0] = d; // M1 = FPGA pin 27 only
        }

        uint8_t cmd[COMMAND_SIZE];
        fpga_make_command(cmd, (state != M28_IDLE) ? COMMAND_ARM : 0, duty);
        if (uart_write_bytes(FPGA_UART, cmd, sizeof(cmd)) != sizeof(cmd)) {
            state = M28_IDLE;
        }

        if ((++ticks % 50) == 0) {
            ESP_LOGI(TAG, "state=%d want_on=%d M27_duty=%u pkts=%lu fpga=0x%02X healthy=%d",
                     (int)state, want_on, (unsigned)duty[0],
                     (unsigned long)sp.rx_packets, (unsigned)telemetry.status, healthy);
        }

        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(LOOP_PERIOD_MS));
    }
}
