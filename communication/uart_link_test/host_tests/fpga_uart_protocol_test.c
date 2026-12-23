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

    const uint16_t active_motor[4] = {0, 1, 512, 2000};
    fpga_make_command(command, COMMAND_ARM, active_motor);
    const uint8_t expected_active[] = {0xAA, 0x55, 0x01, 0, 0, 1, 0, 0, 2, 0xFF, 3};
    assert(memcmp(command, expected_active, sizeof(expected_active)) == 0);
    assert(command[11] == fpga_crc8(expected_active + 2, 9));
    fpga_make_command(command, COMMAND_ESTOP | COMMAND_ARM, active_motor);
    assert(command[2] == (COMMAND_ESTOP | COMMAND_ARM));
    for (unsigned i = 3; i < 11; ++i) assert(command[i] == 0);
    fpga_make_command(command, COMMAND_CLEAR_FAULT, active_motor);
    assert(command[2] == COMMAND_CLEAR_FAULT);
    for (unsigned i = 3; i < 11; ++i) assert(command[i] == 0);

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
