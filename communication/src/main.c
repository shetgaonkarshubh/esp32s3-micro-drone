#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef DIRECT_ESP32_PWM
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#endif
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

#ifdef DIRECT_ESP32_PWM
#define MOTOR_PWM_FREQ_HZ 25000
static const int s_motor_pins[4] = {7, 5, 15, 4}; // FL=GPIO7(M4), FR=GPIO5(M2), RR=GPIO15(M3), RL=GPIO4(M1)
static volatile int64_t s_direct_test_until_us = 0;
static volatile uint32_t s_direct_test_duty = 0;
static volatile int s_direct_test_ch = -1; // -1 = all, -2 = seq, 0..3 = single
static volatile bool s_zero_level_req = false;
static volatile bool s_pid_override_on = false;
static volatile uint16_t s_pid_override_thr = 0; // 0..1000
static float s_roll_trim_deg = 0.0f;
static float s_pitch_trim_deg = 0.0f;

static void motor_pwm_init(void)
{
    const ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));
    for (int ch = 0; ch < 4; ++ch) {
        const ledc_channel_config_t ch_cfg = {
            .gpio_num = s_motor_pins[ch],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)ch,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }
}

static void motor_pwm_write(const flight_control_output_t *output)
{
    const bool armed = (output->flags & COMMAND_ARM) != 0;
    for (int ch = 0; ch < 4; ++ch) {
        uint32_t duty = armed ? output->motor[ch] : 0;
        if (duty > 1023) {
            duty = 1023;
        }
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch);
    }
}

static void motor_pwm_all_duty(uint32_t duty)
{
    if (duty > 1023) {
        duty = 1023;
    }
    for (int ch = 0; ch < 4; ++ch) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch);
    }
}

static void motor_pwm_single_duty(int active_ch, uint32_t duty)
{
    if (duty > 1023) {
        duty = 1023;
    }
    for (int ch = 0; ch < 4; ++ch) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, ch == active_ch ? duty : 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch);
    }
}
#else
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
#endif

static void flight_control_task(void *arg)
{
    (void)arg;
#ifdef DIRECT_ESP32_PWM
    ESP_LOGI(TAG, "Flight control on Core %d at %d Hz; direct LEDC PWM GPIO 4,5,15,7",
             xPortGetCoreID(), FLIGHT_LOOP_HZ);
    bool direct_armed = false;
#else
    ESP_LOGI(TAG, "Flight control on Core %d at %d Hz; UART1 GPIO16/18",
             xPortGetCoreID(), FLIGHT_LOOP_HZ);
    fpga_parser_t parser = {0};
    fpga_telemetry_t telemetry = {0};
    int64_t last_telemetry_us = 0;
#endif
    flight_controller_t controller;
    flight_controller_init(&controller);
    int64_t previous_sample_us = esp_timer_get_time();
    uint32_t ticks = 0;

    while (1) {
        const uint32_t notifications = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        flight_setpoint_t sp;
        wifi_udp_get_setpoint(&sp);
        mpu6050_data_t sample = {0};
        const bool imu_ok = s_imu_ready && mpu6050_read(&s_imu, &sample) == ESP_OK;
#ifndef DIRECT_ESP32_PWM
        fpga_read_telemetry(&parser, &telemetry, &last_telemetry_us);
#endif
        const int64_t now = esp_timer_get_time();
        const float dt = (float)(now - previous_sample_us) * 1e-6f;
        previous_sample_us = now;

        const bool real_pilot_ok = sp.rx_packets > 0 && !sp.failsafe &&
            (uint32_t)(now / 1000ULL - sp.last_rx_ms) <= UDP_FAILSAFE_MS;
#ifdef DIRECT_ESP32_PWM
        const bool pid_web_on = s_pid_override_on && !real_pilot_ok;
        const bool pid_web_arm = pid_web_on && (controller.arm_state != FLIGHT_WAIT_DISARM);
        const uint16_t pid_web_thr = (pid_web_on && controller.arm_state == FLIGHT_ARMED)
                                         ? s_pid_override_thr : 0;
        const int16_t trim_roll_cmd = (int16_t)lroundf((s_roll_trim_deg / 30.0f) * 500.0f);
        const int16_t trim_pitch_cmd = (int16_t)lroundf((s_pitch_trim_deg / 30.0f) * 500.0f);
#endif

        // MPU6050 is currently right-side up (+1g on Z when level).
        const flight_control_input_t input = {
            .accel_g = {sample.ax_filt_g, sample.ay_filt_g, sample.az_filt_g},
            .gyro_dps = {sample.gx_filt_dps, sample.gy_filt_dps, sample.gz_filt_dps},
            .dt_s = dt,
            .imu_ok = imu_ok && notifications == 1,
#ifdef DIRECT_ESP32_PWM
            .pilot_link_ok = real_pilot_ok || pid_web_on,
            .pilot_arm = real_pilot_ok ? sp.armed : pid_web_arm,
            .throttle = real_pilot_ok ? sp.throttle : pid_web_thr,
            .roll = real_pilot_ok ? sp.roll : trim_roll_cmd,
            .pitch = real_pilot_ok ? sp.pitch : trim_pitch_cmd,
            .yaw = real_pilot_ok ? sp.yaw : 0,
#else
            .pilot_link_ok = real_pilot_ok,
            .pilot_arm = sp.armed,
            .throttle = sp.throttle,
            .roll = sp.roll,
            .pitch = sp.pitch,
            .yaw = sp.yaw,
#endif
#ifdef DIRECT_ESP32_PWM
            .telemetry_fresh = true,
            .fpga_status = direct_armed ? STATUS_ARMED : STATUS_DISARMED,
#else
            .telemetry_fresh = last_telemetry_us != 0 &&
                               now - last_telemetry_us <= FPGA_TELEMETRY_TIMEOUT_US,
            .fpga_status = telemetry.status,
#endif
        };

        flight_control_output_t output;
        flight_controller_step(&controller, &input, &output);
#ifdef DIRECT_ESP32_PWM
        static bool was_testing = false;
        static int last_seq_ch = -1;
        if (s_direct_test_until_us != 0 && now < s_direct_test_until_us) {
            direct_armed = false;
            flight_controller_disarm(&controller);
            if (s_direct_test_ch == -2) {
                int64_t elapsed = 8000000LL - (s_direct_test_until_us - now);
                int ch = (int)(elapsed / 2000000LL);
                if (ch < 0) ch = 0;
                if (ch > 3) ch = 3;
                if (!was_testing || ch != last_seq_ch) {
                    was_testing = true;
                    last_seq_ch = ch;
                    motor_pwm_single_duty(ch, s_direct_test_duty);
                    ESP_LOGI(TAG, "SEQ20: M%d (GPIO%d) at %lu/1023",
                             ch + 1, s_motor_pins[ch], (unsigned long)s_direct_test_duty);
                }
            } else if (!was_testing) {
                was_testing = true;
                if (s_direct_test_ch >= 0 && s_direct_test_ch < 4) {
                    motor_pwm_single_duty(s_direct_test_ch, s_direct_test_duty);
                    ESP_LOGI(TAG, "Single test: M%d (GPIO%d) at %lu/1023",
                             s_direct_test_ch + 1, s_motor_pins[s_direct_test_ch],
                             (unsigned long)s_direct_test_duty);
                } else {
                    motor_pwm_all_duty(s_direct_test_duty);
                    ESP_LOGI(TAG, "LEDC duty active: %lu,%lu,%lu,%lu",
                             (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0),
                             (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1),
                             (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2),
                             (unsigned long)ledc_get_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3));
                }
            }
            continue;
        }
        if (was_testing) {
            was_testing = false;
            last_seq_ch = -1;
            s_direct_test_ch = -1;
            motor_pwm_all_duty(0);
            ESP_LOGI(TAG, "Motor test complete: all motors zero");
        }
        s_direct_test_until_us = 0;
        direct_armed = (output.flags & COMMAND_ARM) != 0;
        motor_pwm_write(&output);
#else
        if (!fpga_send(&output)) {
            // Do not retry a potentially stale armed command; the next iteration
            // sends disarmed zero duties and the FPGA watchdog remains independent.
            flight_controller_disarm(&controller);
        }
#endif
        if ((++ticks % 25) == 0) {
#ifdef DIRECT_ESP32_PWM
            if (s_zero_level_req) {
                s_zero_level_req = false;
                s_roll_trim_deg = controller.roll_deg;
                s_pitch_trim_deg = controller.pitch_deg;
            }
            const float disp_roll = controller.roll_deg - s_roll_trim_deg;
            const float disp_pitch = controller.pitch_deg - s_pitch_trim_deg;
            char telem[192];
            snprintf(telem, sizeof(telem),
                     "IMU=%d pilot=%d state=%d roll=%.1f pitch=%.1f yaw=%.1f M=%u,%u,%u,%u a=%.2f,%.2f,%.2f g=%.1f,%.1f,%.1f\n",
                     input.imu_ok, input.pilot_link_ok, (int)controller.arm_state,
                     disp_roll, disp_pitch, controller.yaw_deg,
                     (unsigned)output.motor[0], (unsigned)output.motor[1],
                     (unsigned)output.motor[2], (unsigned)output.motor[3],
                     sample.ax_filt_g, sample.ay_filt_g, sample.az_filt_g,
                     sample.gx_filt_dps, sample.gy_filt_dps, sample.gz_filt_dps);
            ESP_LOGI(TAG, "%s", telem);
            wifi_udp_send_telemetry(telem);
#else
            ESP_LOGI(TAG, "IMU=%d pilot=%d telemetry=%d state=%d roll=%.1f pitch=%.1f "
                     "M=%u,%u,%u,%u FPGA=0x%02X CRC=%u",
                     input.imu_ok, input.pilot_link_ok, input.telemetry_fresh,
                     (int)controller.arm_state, controller.roll_deg, controller.pitch_deg,
                     (unsigned)output.motor[0], (unsigned)output.motor[1],
                     (unsigned)output.motor[2], (unsigned)output.motor[3],
                     (unsigned)telemetry.status, parser.crc_errors);
#endif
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
#ifdef DIRECT_ESP32_PWM
    } else if (strncasecmp(line, "ALL", 3) == 0 &&
               (line[3] == '\0' || isspace((unsigned char)line[3]))) {
        const char *rest = line + 3;
        while (isspace((unsigned char)*rest)) {
            rest++;
        }
        unsigned int pct = 20;
        float duration_s = 2.0f;
        bool valid = true;
        if (*rest != '\0') {
            char *endptr = NULL;
            long parsed = strtol(rest, &endptr, 10);
            if (endptr == rest || parsed < 0 || parsed > 100) {
                valid = false;
            } else {
                pct = (unsigned int)parsed;
                if (*endptr == '%') {
                    endptr++;
                }
                while (isspace((unsigned char)*endptr)) {
                    endptr++;
                }
                if (*endptr != '\0') {
                    char *sec_end = NULL;
                    float parsed_s = strtof(endptr, &sec_end);
                    if (sec_end == endptr || parsed_s <= 0.0f || parsed_s > 30.0f) {
                        valid = false;
                    } else {
                        if (*sec_end == 's' || *sec_end == 'S') {
                            sec_end++;
                        }
                        while (isspace((unsigned char)*sec_end)) {
                            sec_end++;
                        }
                        if (*sec_end != '\0') {
                            valid = false;
                        }
                        duration_s = parsed_s;
                    }
                }
            }
        }
        if (valid) {
            if (pct == 0) {
                s_pid_override_on = false;
                s_pid_override_thr = 0;
                s_direct_test_until_us = 0;
                motor_pwm_all_duty(0);
                printf("STOP: all motors zero\n");
            } else {
                s_direct_test_ch = -1;
                s_direct_test_duty = (uint32_t)((pct * 1023U + 50U) / 100U);
                int64_t duration_us = (int64_t)(duration_s * 1000000.0f + 0.5f);
                s_direct_test_until_us = esp_timer_get_time() + duration_us;
                printf("ALL: all 4 motors at %u%% (%lu/1023) for %.2gs\n",
                       pct, (unsigned long)s_direct_test_duty, (double)duration_s);
            }
        } else {
            printf("ERR: use ALL [0-100%%] [0.1-30s]\n");
        }
    } else if (strcasecmp(line, "TEST20") == 0) {
        s_direct_test_ch = -1;
        s_direct_test_duty = 205;
        s_direct_test_until_us = esp_timer_get_time() + 2000000LL;
        printf("TEST20: all 4 motors at 20%% (205/1023) for 2s\n");
    } else if (strcasecmp(line, "SEQ20") == 0) {
        s_direct_test_ch = -2;
        s_direct_test_duty = 205;
        s_direct_test_until_us = esp_timer_get_time() + 8000000LL;
        printf("SEQ20: M1..M4 (GPIO4,5,15,7) one by one, 2s each at 20%%\n");
    } else if ((line[0] == 'M' || line[0] == 'm') && line[1] >= '1' && line[1] <= '4') {
        int ch = line[1] - '1';
        const char *rest = line + 2;
        unsigned int pct = 20;
        float duration_s = 2.0f;
        bool valid = true;
        if (*rest == '\0') {
            pct = 20;
        } else if (strcasecmp(rest, "FULL") == 0) {
            pct = 100;
        } else if (isspace((unsigned char)*rest)) {
            while (isspace((unsigned char)*rest)) {
                rest++;
            }
            char *endptr = NULL;
            long parsed = strtol(rest, &endptr, 10);
            if (endptr == rest || parsed < 0 || parsed > 100) {
                valid = false;
            } else {
                pct = (unsigned int)parsed;
                if (*endptr == '%') {
                    endptr++;
                }
                while (isspace((unsigned char)*endptr)) {
                    endptr++;
                }
                if (*endptr != '\0') {
                    char *sec_end = NULL;
                    float parsed_s = strtof(endptr, &sec_end);
                    if (sec_end == endptr || parsed_s <= 0.0f || parsed_s > 30.0f) {
                        valid = false;
                    } else {
                        if (*sec_end == 's' || *sec_end == 'S') {
                            sec_end++;
                        }
                        while (isspace((unsigned char)*sec_end)) {
                            sec_end++;
                        }
                        if (*sec_end != '\0') {
                            valid = false;
                        }
                        duration_s = parsed_s;
                    }
                }
            }
        } else {
            valid = false;
        }

        if (valid) {
            s_direct_test_ch = ch;
            s_direct_test_duty = (uint32_t)((pct * 1023U + 50U) / 100U);
            int64_t duration_us = (int64_t)(duration_s * 1000000.0f + 0.5f);
            s_direct_test_until_us = esp_timer_get_time() + duration_us;
            printf("M%d: M%d (GPIO%d) at %u%% (%lu/1023) for %.2gs\n",
                   ch + 1, ch + 1, s_motor_pins[ch],
                   pct, (unsigned long)s_direct_test_duty, (double)duration_s);
        } else {
            printf("ERR: use M<1-4> [0-100%%] [0.1-30s]\n");
        }
    } else if (strcasecmp(line, "TEST100") == 0) {
        s_direct_test_ch = -1;
        s_direct_test_duty = 1023;
        s_direct_test_until_us = esp_timer_get_time() + 5000000LL;
        printf("TEST100: all 4 motors at 100%% (1023/1023) for 5s\n");
    } else if (strncasecmp(line, "PID", 3) == 0 &&
               (line[3] == '\0' || isspace((unsigned char)line[3]))) {
        const char *rest = line + 3;
        while (isspace((unsigned char)*rest)) {
            rest++;
        }
        if (*rest == '\0' || strcasecmp(rest, "OFF") == 0 || strcasecmp(rest, "0") == 0 ||
            strcasecmp(rest, "0%") == 0) {
            s_pid_override_on = false;
            s_pid_override_thr = 0;
            motor_pwm_all_duty(0);
            printf("PID: OFF (disarmed)\n");
        } else {
            char *endptr = NULL;
            long parsed = strtol(rest, &endptr, 10);
            if (endptr == rest || parsed < 0 || parsed > 100) {
                printf("ERR: use PID <0-100%%> or PID OFF\n");
            } else {
                s_direct_test_until_us = 0;
                s_pid_override_thr = (uint16_t)(parsed * 10L); // 0..1000
                s_pid_override_on = (parsed > 0);
                printf("PID: %s at %ld%% (%u/1000)\n",
                       s_pid_override_on ? "ON" : "OFF", parsed, (unsigned)s_pid_override_thr);
            }
        }
    } else if (strcasecmp(line, "STOP") == 0) {
        s_pid_override_on = false;
        s_pid_override_thr = 0;
        s_direct_test_until_us = 0;
        motor_pwm_all_duty(0);
        printf("STOP: all motors zero\n");
    } else if (strcasecmp(line, "LEVEL") == 0) {
        s_zero_level_req = true;
        printf("LEVEL: zeroed roll/pitch reference\n");
#endif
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
#ifdef DIRECT_ESP32_PWM
    usb_serial_jtag_driver_config_t usb_cfg = {
        .rx_buffer_size = 1024,
        .tx_buffer_size = 1024,
    };
    usb_serial_jtag_driver_install(&usb_cfg);
#endif

    print_board_info();

    char line[128];
    size_t idx = 0;
    uint8_t ch = 0;

    while (1) {
        int n = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(10));
#ifdef DIRECT_ESP32_PWM
        if (n <= 0) {
            n = usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(10));
        }
#endif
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
    wifi_udp_set_cmd_handler(handle_cli_line);
    ESP_ERROR_CHECK(wifi_udp_start());
#ifdef DIRECT_ESP32_PWM
    motor_pwm_init();
#else
    fpga_uart_init();
    const flight_control_output_t disarmed = {0};
    (void)fpga_send(&disarmed);
#endif
    esp_err_t imu_result = ESP_FAIL;
    for (int attempt = 0; attempt < 3; ++attempt) {
        imu_result = mpu6050_init(&s_imu, FLIGHT_LOOP_HZ, IMU_LPF_CUTOFF_HZ);
        if (imu_result == ESP_OK) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (imu_result == ESP_OK) {
        esp_err_t cal_res = ESP_FAIL;
        for (int attempt = 0; attempt < 2; ++attempt) {
            cal_res = mpu6050_calibrate_gyro(&s_imu, 500, 2);
            if (cal_res == ESP_OK) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(250));
        }
        s_imu_ready = true;
        if (cal_res != ESP_OK) {
            ESP_LOGW(TAG, "Gyro cal failed (%s); continuing with uncalibrated gyro for bench telemetry",
                     esp_err_to_name(cal_res));
        }
    } else {
        s_imu_ready = false;
        ESP_LOGE(TAG, "IMU initialization failed after 3 tries (%s); outputs will remain disarmed",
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
