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
#include "flight_control.h"
#include "mpu6050.h"

static const char *TAG = "drone_comms";

#define FLIGHT_LOOP_HZ        500
#define FLIGHT_LOOP_PERIOD_US (1000000 / FLIGHT_LOOP_HZ) // 2000 us (2 ms)

#define FPGA_UART UART_NUM_1
#define FPGA_TX_PIN 16
#define FPGA_RX_PIN 18
#define FPGA_TELEMETRY_TIMEOUT_US 100000
#define IMU_LPF_CUTOFF_HZ 35.0f

static TaskHandle_t s_flight_task_handle = NULL;
static mpu6050_dev_t s_imu;
static bool s_imu_ready;

static void flight_timer_cb(void *arg)
{
    (void)arg;
    if (s_flight_task_handle != NULL) {
        xTaskNotifyGive(s_flight_task_handle);
    }
}

static void fpga_uart_init(void)
{
    const uart_config_t config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(FPGA_UART, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(FPGA_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(FPGA_UART, FPGA_TX_PIN, FPGA_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static bool fpga_send(const flight_control_output_t *output)
{
    uint8_t command[COMMAND_SIZE];
    fpga_make_command(command, output->flags, output->motor);
    // No software TX queue: stale motor commands must never accumulate.
    // At 115200 baud a 12-byte frame takes about 1.04 ms on the wire.
    if (uart_wait_tx_done(FPGA_UART, 0) != ESP_OK) {
        return false;
    }
    return uart_tx_chars(FPGA_UART, (const char *)command, sizeof(command)) ==
           (int)sizeof(command);
}

static void fpga_read_telemetry(fpga_parser_t *parser,
                                fpga_telemetry_t *latest,
                                int64_t *last_rx_us)
{
    uint8_t buffer[64];
    // Drain the most recent telemetry without blocking the 500 Hz flight loop.
    for (unsigned batch = 0; batch < 16; ++batch) {
        const int count = uart_read_bytes(FPGA_UART, buffer, sizeof(buffer), 0);
        if (count <= 0) {
            break;
        }
        for (int i = 0; i < count; ++i) {
            fpga_telemetry_t frame;
            if (fpga_parse_byte(parser, buffer[i], &frame) &&
                (*last_rx_us == 0 || frame.sequence != latest->sequence)) {
                *latest = frame;
                *last_rx_us = esp_timer_get_time();
            }
        }
    }
}

static void flight_control_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Flight control on Core %d at %d Hz; UART1 GPIO16/18",
             xPortGetCoreID(), FLIGHT_LOOP_HZ);
    flight_controller_t controller;
    flight_controller_init(&controller);
    fpga_parser_t parser = {0};
    fpga_telemetry_t telemetry = {0};
    int64_t last_telemetry_us = 0;
    int64_t previous_sample_us = esp_timer_get_time();
    uint32_t ticks = 0;

    while (1) {
        const uint32_t notifications = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        flight_setpoint_t sp;
        wifi_udp_get_setpoint(&sp);
        mpu6050_data_t sample = {0};
        const bool imu_ok = s_imu_ready && mpu6050_read(&s_imu, &sample) == ESP_OK;
        fpga_read_telemetry(&parser, &telemetry, &last_telemetry_us);
        const int64_t now = esp_timer_get_time();
        const float dt = (float)(now - previous_sample_us) * 1e-6f;
        previous_sample_us = now;

        const flight_control_input_t input = {
            .accel_g = {sample.ax_filt_g, sample.ay_filt_g, sample.az_filt_g},
            .gyro_dps = {sample.gx_filt_dps, sample.gy_filt_dps, sample.gz_filt_dps},
            .dt_s = dt,
            .imu_ok = imu_ok && notifications == 1,
            .pilot_link_ok = sp.rx_packets > 0 && !sp.failsafe &&
                (uint32_t)(now / 1000ULL - sp.last_rx_ms) <= UDP_FAILSAFE_MS,
            .pilot_arm = sp.armed,
            .throttle = sp.throttle,
            .roll = sp.roll,
            .pitch = sp.pitch,
            .yaw = sp.yaw,
            .telemetry_fresh = last_telemetry_us != 0 &&
                               now - last_telemetry_us <= FPGA_TELEMETRY_TIMEOUT_US,
            .fpga_status = telemetry.status,
        };

        flight_control_output_t output;
        flight_controller_step(&controller, &input, &output);
        if (!fpga_send(&output)) {
            // Do not retry a potentially stale armed command; the next iteration
            // sends disarmed zero duties and the FPGA watchdog remains independent.
            flight_controller_disarm(&controller);
        }
        if ((++ticks % FLIGHT_LOOP_HZ) == 0) {
            ESP_LOGI(TAG, "IMU=%d pilot=%d telemetry=%d state=%d roll=%.1f pitch=%.1f "
                     "M=%u,%u,%u,%u FPGA=0x%02X CRC=%u",
                     input.imu_ok, input.pilot_link_ok, input.telemetry_fresh,
                     (int)controller.arm_state, controller.roll_deg, controller.pitch_deg,
                     (unsigned)output.motor[0], (unsigned)output.motor[1],
                     (unsigned)output.motor[2], (unsigned)output.motor[3],
                     (unsigned)telemetry.status, parser.crc_errors);
        }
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
    fpga_uart_init();
    const flight_control_output_t disarmed = {0};
    (void)fpga_send(&disarmed);
    esp_err_t imu_result = mpu6050_init(&s_imu, FLIGHT_LOOP_HZ, IMU_LPF_CUTOFF_HZ);
    if (imu_result == ESP_OK) {
        imu_result = mpu6050_calibrate_gyro(&s_imu, 500, 2);
    }
    s_imu_ready = imu_result == ESP_OK;
    if (!s_imu_ready) {
        ESP_LOGE(TAG, "IMU initialization/calibration failed (%s); outputs will remain disarmed",
                 esp_err_to_name(imu_result));
    }
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(serial_cli_task, "serial_cli", 4096, NULL, 2, NULL, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    // Core 1: Deterministic 500 Hz flight control task woken by esp_timer
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(
        flight_control_task, "flight_ctrl", 4096, NULL, 10, &s_flight_task_handle, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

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
