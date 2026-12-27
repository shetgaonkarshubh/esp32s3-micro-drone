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

static const char *TAG = "motors_wifi";

#define FPGA_UART            UART_NUM_1
#define FPGA_TX_PIN          16
#define FPGA_RX_PIN          18
#define LOOP_PERIOD_MS       20
#define ARM_TIMEOUT_US       300000
#define TELEMETRY_TIMEOUT_US 100000
#define MAX_BENCH_DUTY       409 // 40% of 1023 max 10-bit PWM for bench safety

typedef enum {
    MOTORS_IDLE = 0,
    MOTORS_ARMING,
    MOTORS_RUNNING,
} motors_state_t;

void run_motors_wifi(void)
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

    ESP_LOGI(TAG, "Motors Wi-Fi ON/OFF bench mode ready (FPGA pins 27, 28, 29, 30).");
    ESP_LOGI(TAG, "Connect to SoftAP '%s' (pass '%s') -> UDP 192.168.4.1:%d",
             DRONE_AP_SSID, DRONE_AP_PASS, DRONE_UDP_PORT);

    fpga_parser_t parser = {0};
    fpga_telemetry_t telemetry = {0};
    int64_t last_rx = 0;
    int64_t arm_deadline = 0;
    motors_state_t state = MOTORS_IDLE;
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

        // sp.roll carries the 4-bit motor mask: bit0=27(M1), bit1=28(M2), bit2=29(M3), bit3=30(M4)
        const uint8_t mask = (sp.roll > 0 && sp.roll <= 15) ? (uint8_t)sp.roll : 0;
        const bool want_on = sp.rx_packets > 0 && !sp.failsafe && sp.armed &&
                             sp.throttle > 0 && mask != 0;

        if (!healthy || !want_on) {
            if (state != MOTORS_IDLE) {
                ESP_LOGI(TAG, "All motors OFF (healthy=%d want_on=%d)", healthy, want_on);
            }
            state = MOTORS_IDLE;
        } else {
            if (state == MOTORS_IDLE) {
                if (arm_state == STATUS_ARMED) {
                    state = MOTORS_RUNNING;
                } else if (arm_state == STATUS_DISARMED) {
                    state = MOTORS_ARMING;
                    arm_deadline = now + ARM_TIMEOUT_US;
                    ESP_LOGI(TAG, "Requesting FPGA arm (mask=0x%X)...", mask);
                }
            } else if (state == MOTORS_ARMING) {
                if (arm_state == STATUS_ARMED) {
                    state = MOTORS_RUNNING;
                    ESP_LOGI(TAG, "FPGA armed -> Motors ON (mask=0x%X)", mask);
                } else if (now >= arm_deadline) {
                    ESP_LOGW(TAG, "FPGA arm timeout");
                    state = MOTORS_IDLE;
                }
            } else if (state == MOTORS_RUNNING) {
                if (arm_state != STATUS_ARMED) {
                    ESP_LOGW(TAG, "FPGA left armed state -> All motors OFF");
                    state = MOTORS_IDLE;
                }
            }
        }

        uint16_t duty[4] = {0, 0, 0, 0};
        if (state == MOTORS_RUNNING) {
            uint16_t d = sp.throttle;
            if (d > MAX_BENCH_DUTY) {
                d = MAX_BENCH_DUTY;
            }
            for (unsigned i = 0; i < 4; ++i) {
                if (mask & (1U << i)) {
                    duty[i] = d;
                }
            }
        }

        uint8_t flags = (state != MOTORS_IDLE) ? COMMAND_ARM : 0;
        if (state == MOTORS_IDLE && last_rx != 0 && (now - last_rx) <= TELEMETRY_TIMEOUT_US &&
            arm_state == STATUS_FAILSAFE_STATE && !(telemetry.status & STATUS_KILL)) {
            flags = COMMAND_CLEAR_FAULT;
        }
        uint8_t cmd[COMMAND_SIZE];
        fpga_make_command(cmd, flags, duty);
        if (uart_write_bytes(FPGA_UART, cmd, sizeof(cmd)) != sizeof(cmd)) {
            state = MOTORS_IDLE;
        }

        if ((++ticks % 50) == 0) {
            ESP_LOGI(TAG, "state=%d mask=0x%X M=%u,%u,%u,%u pkts=%lu fpga=0x%02X healthy=%d",
                     (int)state, mask,
                     (unsigned)duty[0], (unsigned)duty[1],
                     (unsigned)duty[2], (unsigned)duty[3],
                     (unsigned long)sp.rx_packets, (unsigned)telemetry.status, healthy);
        }

        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(LOOP_PERIOD_MS));
    }
}
