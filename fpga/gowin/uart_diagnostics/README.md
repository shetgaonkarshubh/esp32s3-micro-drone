# Tang Nano 9K UART diagnostics

Two temporary SRAM builds isolate the ESP32 UART connection. Both reuse the production `TangNano9K_Top` and retain external UART pins 25/26. Both force the four motor outputs low and mirror a signal onto the onboard USB-to-UART bridge (FPGA pin 17). Keep motor power disconnected during bench testing.

## Build and monitor

From this directory with Gowin EDA installed:

| Diagnostic | Project | Command | USB monitor |
| --- | --- | --- | --- |
| FPGA telemetry | `Flight_Controller_UART_Telemetry_Debug.gprj` | `gw_sh build_telemetry.tcl` | `python monitor.py COM5 --seconds 30` |
| Raw ESP32 RX | `Flight_Controller_UART_Raw_RX_Debug.gprj` | `gw_sh build_raw_rx.tcl` | `python monitor.py COM5 --seconds 30 --raw-rx` |

Install pyserial with `python -m pip install pyserial`. Replace COM5 with the Tang Nano 9K USB serial port on your PC. Program the matching `.fs` under `impl/pnr/` in SRAM mode. Use only one monitor process at a time.

The telemetry diagnostic decodes the FPGA's outgoing 6-byte status frames and reports CRC errors, watchdog state, arming state and receive error counter. The raw RX diagnostic mirrors the incoming wire byte-for-byte and counts the exact zero-duty command `AA 55 00 00 00 00 00 00 00 00 00 00`.

## Link wiring and interpretation

* ESP32-S3 GPIO17 (UART1 TX) -> FPGA package pin 25 (left header position 5 from USB-C end).
* FPGA package pin 26 (left header position 6) -> ESP32-S3 GPIO18 (UART1 RX).
* Common GND. Both UARTs use 115200 baud, 8N1, 3.3 V logic.

Run the companion `communication/uart_link_test` ESP32 firmware. The ESP32 board header marked TX/RX typically refers to UART0 console GPIO43/44, so use the numbered GPIO17/18 pins configured by the test.

Valid telemetry with the watchdog constantly asserted indicates that valid command frames are missing. Raw console text on pin 25 indicates a UART0 connection; zero bytes indicates no observed electrical activity. A successful link has valid telemetry, advancing sequence numbers, and watchdog transitions as the ESP32 stops and restarts commands.

## Simulation and restore

`Link_Smoke_tb.v` checks valid zero-duty commands, CRC-valid telemetry and watchdog timeout/recovery at the actual FPGA UART bit rate using the production board wrapper. It passed XSim simulation.

After testing, restore `../impl/pnr/Flight_Controller_TangNano9K.fs` with Gowin Programmer. The debug bitstreams are generated locally and excluded from Git.
