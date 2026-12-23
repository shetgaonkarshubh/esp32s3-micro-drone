#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "fpga_protocol.h"

static const char *TAG = "fpga_link";
#define FPGA_UART UART_NUM_1
#define TX_PIN 16
#define RX_PIN 18
#define SEND_PERIOD_US 20000
#define SETTLE_US 150000

static fpga_parser_t parser;
static uint8_t command[COMMAND_SIZE];

static bool test_stage(const char *name, bool sending, int duration_ms)
{
    const int64_t start = esp_timer_get_time();
    const int64_t end = start + (int64_t)duration_ms * 1000;
    int64_t next_send = start;
    unsigned sent = 0, valid = 0, wrong = 0;
    unsigned bad_before = parser.crc_errors;
    bool have_sequence = false, sequence_advanced = false, armed_seen = false;
    bool write_failed = false;
    uint8_t first_sequence = 0;
    fpga_telemetry_t latest = {0};
    uint8_t buffer[64];

    ESP_LOGI(TAG, "%s: %s zero-duty commands", name, sending ? "sending" : "paused");
    while (esp_timer_get_time() < end) {
        const int64_t now = esp_timer_get_time();
        if (sending && now >= next_send) {
            if (uart_write_bytes(FPGA_UART, command, COMMAND_SIZE) == COMMAND_SIZE) {
                ++sent;
            } else {
                write_failed = true;
            }
            next_send = now + SEND_PERIOD_US;
        }
        const int received = uart_read_bytes(FPGA_UART, buffer, sizeof(buffer),
                                             pdMS_TO_TICKS(2));
        for (int i = 0; i < received; ++i) {
            if (!fpga_parse_byte(&parser, buffer[i], &latest)) {
                continue;
            }
            if ((latest.status & STATUS_ARM_MASK) == STATUS_ARMED) {
                armed_seen = true;
            }
            if (esp_timer_get_time() - start < SETTLE_US) {
                continue;
            }
            if (!have_sequence) {
                first_sequence = latest.sequence;
                have_sequence = true;
            } else if (latest.sequence != first_sequence) {
                sequence_advanced = true;
            }
            ++valid;
            if (((latest.status & STATUS_WATCHDOG) != 0) != !sending) {
                ++wrong;
            }
        }
    }

    const bool pass = valid >= 2 && sequence_advanced && wrong == 0 &&
                      !armed_seen && !write_failed && (!sending || sent > 0);
    ESP_LOGI(TAG, "%s %s: TX=%u RX=%u bad_CRC=%u wrong_WDT=%u",
             name, pass ? "PASS" : "FAIL", sent, valid,
             parser.crc_errors - bad_before, wrong);
    if (valid > 0) {
        ESP_LOGI(TAG, "  FPGA status=0x%02X seq=%u rx_errors=%u watchdog=%u arm_state=%u",
                 (unsigned)latest.status, (unsigned)latest.sequence,
                 (unsigned)latest.rx_errors,
                 (unsigned)((latest.status & STATUS_WATCHDOG) != 0),
                 (unsigned)(latest.status & STATUS_ARM_MASK));
    } else {
        ESP_LOGW(TAG, "  No CRC-valid FPGA status. Check board, bitstream, TX/RX and common GND.");
    }
    if (armed_seen) {
        ESP_LOGE(TAG, "  Unexpected ARMED telemetry; stop and check FPGA state.");
    }
    return pass;
}

void app_main(void)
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
    ESP_ERROR_CHECK(uart_set_pin(FPGA_UART, TX_PIN, RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    fpga_make_disarmed_command(command);

    ESP_LOGI(TAG, "UART1 GPIO16 TX -> FPGA 25; GPIO18 RX <- FPGA 26; 115200 8N1");
    ESP_LOGI(TAG, "BENCH TEST: motor duties stay zero, arm and clear-fault flags stay off.");
    unsigned cycle = 0;
    while (true) {
        ++cycle;
        bool baseline = test_stage("1 IDLE WATCHDOG", false, 400);
        bool receive = test_stage("2 COMMAND LINK", true, 1000);
        bool loss = test_stage("3 LINK LOSS", false, 400);
        bool recover = test_stage("4 LINK RECOVERY", true, 1000);
        ESP_LOGI(TAG, "CYCLE %u %s: %s", cycle,
                 (baseline && receive && loss && recover) ? "PASS" : "FAIL",
                 "watchdog assertion, clearing, and recovery via bidirectional UART");
    }
}
