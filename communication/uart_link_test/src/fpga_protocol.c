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

void fpga_make_disarmed_command(uint8_t command[COMMAND_SIZE])
{
    memset(command, 0, COMMAND_SIZE);
    command[0] = 0xAA;
    command[1] = 0x55;
    // Payload: flags=0, and four little-endian motor duties all zero.
    command[COMMAND_SIZE - 1] = fpga_crc8(command + 2, 9);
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
