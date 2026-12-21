#include <stdio.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "wifi_udp.h"

static const char *TAG = "drone_comms";

#define FLIGHT_LOOP_HZ        500
#define FLIGHT_LOOP_PERIOD_US (1000000 / FLIGHT_LOOP_HZ) // 2000 us (2 ms)

static TaskHandle_t s_flight_task_handle = NULL;

static void flight_timer_cb(void *arg) {
    (void)arg;
    if (s_flight_task_handle != NULL) {
        xTaskNotifyGive(s_flight_task_handle);
    }
}

/**
 * Core 1: Deterministic 500 Hz flight control loop skeleton.
 * Reads thread-safe setpoints from Core 0 (with 400 ms link-loss failsafe).
 */
static void flight_control_task(void *arg) {
    (void)arg;
    ESP_LOGI(TAG, "Flight loop task running on Core %d at %d Hz",
             xPortGetCoreID(), FLIGHT_LOOP_HZ);

    flight_setpoint_t sp;
    uint32_t tick = 0;

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        wifi_udp_get_setpoint(&sp);

        // Step 4 will plug in: IMU read -> AHRS -> Cascaded PID -> FPGA UART TX
        // Print UDP setpoint changes / status at 1 Hz when armed or receiving
        if ((tick % FLIGHT_LOOP_HZ) == 0 && sp.rx_packets > 0) {
            ESP_LOGI(TAG, "[Core %d] Armed=%d Failsafe=%d Thr=%u R=%d P=%d Y=%d (pkts=%lu)",
                     xPortGetCoreID(),
                     sp.armed ? 1 : 0,
                     sp.failsafe ? 1 : 0,
                     sp.throttle, sp.roll, sp.pitch, sp.yaw,
                     (unsigned long)sp.rx_packets);
        }
        tick++;
    }
}

static void print_board_info(void) {
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    uint32_t flash_bytes = 0;
    esp_flash_get_size(NULL, &flash_bytes);

    printf("=== ESP32-S3-N16R8 Dual-Core Verification (ESP-IDF) ===\n");
    printf("Chip: ESP32-S3 (cores=%d, rev=%d)\n", chip.cores, chip.revision);
    printf("Flash: %lu MB\n", (unsigned long)(flash_bytes / (1024 * 1024)));
    printf("PSRAM: %u bytes total\n", (unsigned)esp_psram_get_size());
    printf("Commands: PING, INFO, STATUS, SCAN, HELP, or any text to echo.\n");
    printf("==========================================\n");
}

static void handle_cli_line(const char *line) {
    if (strcasecmp(line, "PING") == 0) {
        printf("PONG\n");
    } else if (strcasecmp(line, "INFO") == 0) {
        print_board_info();
    } else if (strcasecmp(line, "STATUS") == 0) {
        wifi_udp_print_status();
    } else if (strcasecmp(line, "SCAN") == 0) {
        wifi_udp_scan_networks();
    } else if (strcasecmp(line, "HELP") == 0) {
        printf("Commands: PING | INFO | STATUS | SCAN | HELP\n");
        printf("UDP Control (port %d): send ASCII \"T,R,P,Y,A\" (e.g. \"200,0,0,0,1\")\n",
               DRONE_UDP_PORT);
    } else {
        printf("RX_ACK: %s\n", line);
    }
}

/**
 * Core 0: Serial CLI task (keeps verify_serial.py compatibility).
 */
static void serial_cli_task(void *arg) {
    (void)arg;
    const uart_config_t uart_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);
    uart_param_config(UART_NUM_0, &uart_cfg);

    print_board_info();

    char line[128];
    size_t idx = 0;
    uint8_t ch = 0;

    while (1) {
        int n = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(50));
        if (n <= 0) continue;

        if (ch == '\r') continue;
        if (ch == '\n') {
            line[idx] = '\0';
            if (idx > 0) {
                handle_cli_line(line);
            }
            idx = 0;
        } else if (idx < sizeof(line) - 1) {
            line[idx++] = (char)ch;
        }
    }
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Core 0: Wi-Fi SoftAP + UDP port 4210 + Serial CLI
    ESP_ERROR_CHECK(wifi_udp_start());
    xTaskCreatePinnedToCore(serial_cli_task, "serial_cli", 4096, NULL, 2, NULL, 0);

    // Core 1: Deterministic 500 Hz flight control task woken by esp_timer
    xTaskCreatePinnedToCore(
        flight_control_task, "flight_ctrl", 4096, NULL, 10, &s_flight_task_handle, 1);

    esp_timer_handle_t timer = NULL;
    const esp_timer_create_args_t timer_args = {
        .callback = &flight_timer_cb,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "flight_tick",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, FLIGHT_LOOP_PERIOD_US));
}
