#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "fpga_protocol.h"

#define FPGA_UART UART_NUM_1
#define CONSOLE_UART UART_NUM_0
#ifndef TEST_DUTY
#define TEST_DUTY 409
#endif
#define PULSE_US 2000000
#define ARM_TIMEOUT_US 300000
#define TELEMETRY_TIMEOUT_US 100000

typedef enum { IDLE, ARMING, PULSE1, PULSE2, PULSE3, PULSE4 } test_state_t;

void run_motor1(void)
{
    const uart_config_t cfg = {
        .baud_rate=115200, .data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE, .stop_bits=UART_STOP_BITS_1,
        .flow_ctrl=UART_HW_FLOWCTRL_DISABLE, .source_clk=UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(FPGA_UART, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(FPGA_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(FPGA_UART,16,18,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART,1024,0,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(CONSOLE_UART,&cfg));
    usb_serial_jtag_driver_config_t usb_cfg = {
        .rx_buffer_size = 1024,
        .tx_buffer_size = 1024,
    };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_cfg));

    fpga_parser_t parser = {0};
    fpga_telemetry_t telemetry = {0};
    int64_t last_rx = 0, deadline = 0, last_log = 0;
    test_state_t state = IDLE;
    char line[32];
    unsigned used = 0;
    printf("Motor 1 bench test: idle, all duties zero.\n");
    printf("MOTOR1 triggers %u/1023 for 2s each on M1 (27), M2 (28), M3 (29), M4 (30); STOP disarms.\n", (unsigned)TEST_DUTY);
    TickType_t next = xTaskGetTickCount();
    for (;;) {
        uint8_t buffer[64];
        int count = uart_read_bytes(FPGA_UART,buffer,sizeof(buffer),0);
        for (int i=0; i<count; ++i) {
            fpga_telemetry_t frame;
            if (fpga_parse_byte(&parser,buffer[i],&frame) &&
                (!last_rx || frame.sequence!=telemetry.sequence)) {
                telemetry=frame;
                last_rx=esp_timer_get_time();
            }
        }

        int64_t now=esp_timer_get_time();
        bool healthy=last_rx && now-last_rx<=TELEMETRY_TIMEOUT_US &&
                    !(telemetry.status&(STATUS_WATCHDOG|STATUS_FAILSAFE|STATUS_KILL));
        uint8_t arm_state=telemetry.status&STATUS_ARM_MASK;
        for (int src = 0; src < 2; ++src) {
            count = src == 0
                ? uart_read_bytes(CONSOLE_UART,buffer,sizeof(buffer),0)
                : usb_serial_jtag_read_bytes(buffer,sizeof(buffer),0);
            for (int i=0;i<count;++i) {
                char c=(char)buffer[i];
                if (c=='\r' || c=='\n') {
                    line[used]=0;
                    if (strcmp(line,"STOP")==0) state=IDLE;
                    if (strcmp(line,"MOTOR1")==0 && state==IDLE &&
                        healthy && arm_state==STATUS_DISARMED) {
                        state=ARMING;
                        deadline=now+ARM_TIMEOUT_US;
                        printf("Requesting zero-duty FPGA arm.\n");
                    }
                    used=0;
                } else if (used<sizeof(line)-1) {
                    line[used++]=c;
                } else {
                    used=0;
                    state=IDLE;
                }
            }
        }

        if (state!=IDLE && !healthy) {
            printf("Test stopped, all motor duties zero.\n");
            state=IDLE;
        } else if (state!=IDLE && now>=deadline) {
            if (state==PULSE1) {
                state=PULSE2;
                deadline=now+PULSE_US;
                printf("Motor 1 done; Motor 2 pulse begins.\n");
            } else if (state==PULSE2) {
                state=PULSE3;
                deadline=now+PULSE_US;
                printf("Motor 2 done; Motor 3 pulse begins.\n");
            } else if (state==PULSE3) {
                state=PULSE4;
                deadline=now+PULSE_US;
                printf("Motor 3 done; Motor 4 pulse begins.\n");
            } else {
                printf("Test stopped, all motor duties zero.\n");
                state=IDLE;
            }
        }
        if (state==ARMING && arm_state==STATUS_ARMED) {
            state=PULSE1;
            deadline=now+PULSE_US;
            printf("FPGA acknowledged arm; Motor 1 pulse begins.\n");
        }
        if ((state==PULSE1 || state==PULSE2 || state==PULSE3 || state==PULSE4) && arm_state!=STATUS_ARMED) state=IDLE;
        uint16_t duty[4]={0,0,0,0};
        if (state==PULSE1) duty[0]=TEST_DUTY;
        if (state==PULSE2) duty[1]=TEST_DUTY;
        if (state==PULSE3) duty[2]=TEST_DUTY;
        if (state==PULSE4) duty[3]=TEST_DUTY;
        uint8_t flags = (state != IDLE) ? COMMAND_ARM : 0;
        if (state == IDLE && last_rx && (now - last_rx) <= TELEMETRY_TIMEOUT_US &&
            arm_state == STATUS_FAILSAFE_STATE && !(telemetry.status & STATUS_KILL)) {
            flags = COMMAND_CLEAR_FAULT;
        }
        uint8_t cmd[COMMAND_SIZE];
        fpga_make_command(cmd, flags, duty);
        if (uart_write_bytes(FPGA_UART,cmd,sizeof(cmd))!=sizeof(cmd)) state=IDLE;
        if (now-last_log>=1000000) {
            printf("FPGA=%02X telemetry=%d CRC=%u M1=%u M2=%u M3=%u M4=%u state=%d\n",
                   telemetry.status,healthy,parser.crc_errors,duty[0],duty[1],duty[2],duty[3],state);
            last_log=now;
        }
        vTaskDelayUntil(&next,pdMS_TO_TICKS(20));
    }
}
