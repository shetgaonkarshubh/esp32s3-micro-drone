# ESP32-S3 to Tang Nano 9K UART bench test

Connect ESP32-S3 GPIO16 (TX) to Tang Nano 9K FPGA package pin 25 (RX), GPIO18 (RX) to pin 26 (TX), and GND to GND. Use 3.3 V UART signals. Use the pins labelled GPIO16 and GPIO18; the board console TX/RX labels correspond to UART0 (GPIO43/44 on the DevKitC-1). Power the boards using their USB ports and disconnect motor power during the test.

Program the existing Flight Controller Tang Nano 9K bitstream with Gowin Programmer. The FPGA project already implements this UART protocol, so the test requires no HDL modifications. Select SRAM programming and the generated file at `fpga/gowin/impl/pnr/Flight_Controller_TangNano9K.fs`.

Open this folder as a separate PlatformIO project (ESP-IDF), select the ESP32 serial port, then build and upload. Run the serial monitor at 115200 baud. The test repeats four stages: idle/watchdog asserted, transmit valid zero-duty commands at 50 Hz/watchdog cleared, stop transmitting/watchdog asserted, resume/watchdog cleared. All stages require multiple CRC-valid telemetry frames with advancing FPGA sequence numbers; flags and all motor duties remain zero.

Expected serial output includes `CYCLE 1 PASS`, then further PASS cycles. A FAIL with no valid telemetry points to the FPGA-to-ESP32 return link, FPGA programming or wiring. Valid telemetry with watchdog remaining asserted during command stages points to the ESP32-to-FPGA path. The FPGA's LED[2] should change with the watchdog. LED[3] toggles on valid command packet counts.

This temporary program does not use Wi-Fi, IMU or the original flight firmware. Flash the final flight firmware again when done.

## Host protocol test

From this directory, compile and run the reference test:

```sh
gcc -std=c11 -Wall -Wextra -Werror -I src host_tests/fpga_uart_protocol_test.c src/fpga_protocol.c -o protocol_test
./protocol_test
```

For FPGA-side USB captures see [UART diagnostics](../../fpga/gowin/uart_diagnostics/README.md).
