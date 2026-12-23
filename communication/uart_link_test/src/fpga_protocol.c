#include "fpga_protocol.h"
#include <string.h>

uint8_t fpga_crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0x07 : 0));
        }
    }
    return crc;
}

void fpga_make_command(uint8_t command[COMMAND_SIZE], uint8_t flags,
                       const uint16_t motor[4])
{
    command[0] = 0xAA;
    command[1] = 0x55;
    command[2] = flags & 0x07;
    for (unsigned i = 0; i < 4; ++i) {
        // Enforce the hardware's 10-bit range and zero every disarmed command.
        uint16_t duty = (command[2] & COMMAND_ARM) &&
                        !(command[2] & (COMMAND_ESTOP | COMMAND_CLEAR_FAULT))
                        ? motor[i] : 0;
        if (duty > 1023) {
            duty = 1023;
        }
        command[3 + 2*i] = (uint8_t)duty;
        command[4 + 2*i] = (uint8_t)(duty >> 8);
    }
    command[COMMAND_SIZE - 1] = fpga_crc8(command + 2, 9);
}

void fpga_make_disarmed_command(uint8_t command[COMMAND_SIZE])
{
    const uint16_t zero[4] = {0};
    fpga_make_command(command, 0, zero);
}

bool fpga_parse_byte(fpga_parser_t *parser, uint8_t byte, fpga_telemetry_t *out)
{
    parser->bytes[parser->used++] = byte;
    // Retain a possible sync byte while recovering from noise or bad CRC.
    while (parser->used > 0) {
        if (parser->bytes[0] == 0x55 &&
            (parser->used == 1 || parser->bytes[1] == 0xAA)) {
            if (parser->used < TELEMETRY_SIZE) {
                return false;
            }
            if (fpga_crc8(parser->bytes + 2, 3) == parser->bytes[5]) {
                out->status = parser->bytes[2];
                out->rx_errors = parser->bytes[3];
                out->sequence = parser->bytes[4];
                parser->used = 0;
                return true;
            }
            ++parser->crc_errors;
        }
        --parser->used;
        memmove(parser->bytes, parser->bytes + 1, parser->used);
    }
    return false;
}
