#ifndef FPGA_PROTOCOL_H
#define FPGA_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { COMMAND_SIZE = 12, TELEMETRY_SIZE = 6 };
enum { COMMAND_ARM = 0x01, COMMAND_ESTOP = 0x02, COMMAND_CLEAR_FAULT = 0x04 };
enum {
    STATUS_ARM_MASK = 0x03, STATUS_DISARMED = 0x01, STATUS_ARMED = 0x02,
    STATUS_FAILSAFE_STATE = 0x03, STATUS_WATCHDOG = 0x04,
    STATUS_FAILSAFE = 0x08, STATUS_KILL = 0x10, STATUS_CRC_ERROR = 0x20
};

typedef struct {
    uint8_t status;
    uint8_t rx_errors;
    uint8_t sequence;
} fpga_telemetry_t;

typedef struct {
    uint8_t bytes[TELEMETRY_SIZE];
    size_t used;
    unsigned crc_errors;
} fpga_parser_t;

uint8_t fpga_crc8(const uint8_t *data, size_t length);
void fpga_make_command(uint8_t command[COMMAND_SIZE], uint8_t flags,
                       const uint16_t motor[4]);
void fpga_make_disarmed_command(uint8_t command[COMMAND_SIZE]);
bool fpga_parse_byte(fpga_parser_t *parser, uint8_t byte, fpga_telemetry_t *out);

#endif
