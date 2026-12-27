# Tang Nano 9K flight controller

This Gowin project builds the flight-controller RTL from the adjacent Vivado source directory. It targets the Sipeed Tang Nano 9K with device **GW1NR-9C**, part **GW1NR-LV9QN88PC6/I5**, and uses the onboard 27 MHz clock.

## Build

Open `Flight_Controller_TangNano9K.gprj` in Gowin EDA. The synthesis top is `TangNano9K_Top`, which instantiates the existing `Drone_Top` and adds a power-on reset and synchronized button-reset release. Run synthesis and place & route, or execute the supplied Tcl script with `gw_sh build.tcl` from this directory.

The physical constraints are in `TangNano9K.cst` and the clock constraint is in `TangNano9K.sdc`. The generated SRAM programming file is `impl/pnr/Flight_Controller_TangNano9K.fs` after a successful build.

## Pin assignment

The numbers are **FPGA package pin numbers**, as printed in the Sipeed pin map. The six external signals occupy consecutive 3.3 V GPIO pads (25 through 30) on the left header when the board is viewed with the USB-C connector at the top.

| Signal | FPGA pin | I/O standard | Connection |
|---|---:|---|---|
| clk_27m | 52 | LVCMOS33 | Onboard 27 MHz oscillator |
| btn_rst_n | 4 | LVCMOS18 | S2, active-low reset after configuration |
| btn_kill_n | 3 | LVCMOS18 | S1, active-low kill |
| esp_uart_rx | 25 (IOB8A) | LVCMOS33 | ESP32 TX |
| esp_uart_tx | 26 (IOB8B) | LVCMOS33 | ESP32 RX |
| motor_pwm[0] | 28 (IOB11B) | LVCMOS33 | M1 (FL) driver logic input |
| motor_pwm[1] | 27 (IOB11A) | LVCMOS33 | M2 (FR) driver logic input |
| motor_pwm[2] | 30 (IOB13B) | LVCMOS33 | M3 (RR) driver logic input |
| motor_pwm[3] | 29 (IOB13A) | LVCMOS33 | M4 (RL) driver logic input |
| leds_n[0] | 10 | LVCMOS18 | Armed |
| leds_n[1] | 11 | LVCMOS18 | Failsafe active |
| leds_n[2] | 13 | LVCMOS18 | Watchdog timeout |
| leds_n[3] | 14 | LVCMOS18 | Valid-packet heartbeat |
| leds_n[4] | 15 | LVCMOS18 | CRC error toggle |
| leds_n[5] | 16 | LVCMOS18 | Kill switch active |

The UART uses 115200 baud, 8 data bits, no parity, and one stop bit. Use the existing binary FPGA command and telemetry protocol in the ESP32 firmware. Connect the ESP32 and FPGA grounds. The PWM pins are 3.3 V control signals for compatible motor-driver inputs. Use external gate/input pulldowns so that the driver stays off during configuration or loss of FPGA power. Verify the board and controller signals on the bench with motor power disconnected before connecting the motor drivers.

Reference: [Sipeed Tang Nano 9K documentation and pin map](https://github.com/sipeed/sipeed_wiki/blob/main/docs/hardware/en/tang/Tang-Nano-9K/Nano-9K.md), [official pin map image](https://github.com/sipeed/sipeed_wiki/blob/main/docs/hardware/zh/tang/Tang-Nano-9K/assets/clip_image010.webp), and [Sipeed reference constraints](https://github.com/sipeed/TangNano-9K-example/blob/main/uart/src/top.cst).

## Verification

Gowin EDA V1.9.12.04 completed synthesis, placement and routing, and bitstream generation for the specified device. The routed design used 803 of 8640 logic resources (10%) and 15 I/O ports. The 27 MHz clock had no setup or hold violations, with a reported maximum frequency of 83.687 MHz.

The board wrapper is also covered by `TangNano9K_Top_tb.v`, which checks startup reset, UART arming, active PWM, and immediate reset-button output clamping. It passed behavioral simulation in XSim. The 21 existing module regressions remain available in the Vivado simulation files.

Physical wiring, ESP32 firmware integration, and bench validation are required before flight.
