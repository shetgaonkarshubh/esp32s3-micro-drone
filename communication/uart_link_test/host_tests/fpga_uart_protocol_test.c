#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fpga_protocol.h"

int main(void) {
    const uint8_t command_expected[] = {0xAA, 0x55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    uint8_t command[COMMAND_SIZE];
    fpga_make_disarmed_command(command);
    assert(memcmp(command, command_expected, sizeof(command)) == 0);
    assert(fpga_crc8((const uint8_t *)"123456789", 9) == 0xf4);

    fpga_parser_t parser = {0};
    fpga_telemetry_t got;
    assert(!fpga_parse_byte(&parser, 0x00, &got));
    assert(!fpga_parse_byte(&parser, 0x55, &got));
    for (unsigned seq = 0; seq < 256; seq++) {
        uint8_t frame[] = {0x55, 0xAA, 0x04, 0x37, (uint8_t)seq, 0};
        frame[5] = fpga_crc8(frame + 2, 3);
        for (unsigned i = 0; i < sizeof(frame); ++i) {
            assert(fpga_parse_byte(&parser, frame[i], &got) == (i == 5));
        }
        assert(got.status == 4 && got.rx_errors == 0x37 && got.sequence == seq);
    }

    uint8_t frame[] = {0x55, 0xAA, 0x01, 0x84, 0x55, 0};
    frame[5] = fpga_crc8(frame + 2, 3) ^ 1;
    for (unsigned i = 0; i < sizeof(frame); ++i) {
        assert(!fpga_parse_byte(&parser, frame[i], &got));
    }
    assert(parser.crc_errors == 1);
    frame[5] ^= 1;
    for (unsigned i = 0; i < sizeof(frame); ++i) {
        assert(fpga_parse_byte(&parser, frame[i], &got) == (i == 5));
    }
    assert(got.sequence == 0x55 && got.status == 1);
    puts("PASS: CRC-8 reference, zero-duty command, 256 telemetry sequences, noise and CRC recovery");
    return 0;
}
