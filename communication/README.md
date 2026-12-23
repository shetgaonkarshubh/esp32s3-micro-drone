# ESP32 flight controller

This ESP-IDF PlatformIO application integrates the existing Wi-Fi UDP receiver,
MPU6050 driver, attitude estimator, cascaded controller, quad-X motor mixer and
FPGA UART protocol. The 500 Hz flight task runs on Core 1; networking and the
existing serial CLI remain on Core 0.

## Wiring

| ESP32-S3 GPIO | Connection |
| --- | --- |
| GPIO9 SDA | MPU6050 SDA |
| GPIO8 SCL | MPU6050 SCL |
| 3V3 and GND | MPU6050 VCC and GND, AD0 tied low for address 0x68 |
| GPIO16 UART1 TX | Tang Nano 9K FPGA package pin 25 (RX) |
| GPIO18 UART1 RX | Tang Nano 9K FPGA package pin 26 (TX) |
| GND | Common FPGA ground |

The FPGA link runs at 115200 baud, 8N1. The production firmware uses the same
CRC-8 encoder/parser as the standalone UART link test.

Mount the MPU6050 with X forward, Y left, Z up. Positive rotations follow the
right-hand rule. Check the axis signs with the drone tilted by hand before any
powered motor testing. The MPU6050 has no magnetometer; yaw is rate controlled.
Roll and pitch use accelerometer/gyro complementary fusion.

## Motor layout

Viewed from above, nose facing forward:

    M1 FL (CW)       M2 FR (CCW)
          \          /
           [nose ↑]
          /          \
    M4 RL (CCW)      M3 RR (CW)

The FPGA motor outputs M1/M2/M3/M4 are pins 27/28/29/30 respectively. Match the
actual driver wiring and propeller rotation to this ordering. Positive roll
increases the left motors, positive pitch increases the rear motors, and
positive yaw increases the CW rotors to generate CCW reaction torque.

## Flight control

The existing pilot UDP packet remains unchanged (throttle 0–1000, roll/pitch/yaw
−500–500 and arm switch). Roll and pitch map to ±30 degrees and then through an
outer proportional angle loop to bounded rate targets. Yaw maps to ±120 deg/s.
The inner rate PID uses derivative-on-measurement with low-pass filtering,
bounded integrators and integral clamping when control or mixer saturation occurs.
The mixer preserves collective throttle and scales corrections uniformly when
they would exceed the 10-bit FPGA duty range. Zero throttle produces four zeros.

Rate gains in `src/flight_control.c` are initial bench-test values in PWM-count
units. Actual PID tuning, sensor mounting, motor directions, thrust and timing
measurements are required before flight.

## Bench operation

1. Build the `communication` PlatformIO project and program the ESP32 with motor
   power disconnected and propellers removed. Program the production Gowin
   bitstream on the FPGA.
2. Keep the IMU flat and stationary during the boot-time calibration of 500
   samples. Failed calibration holds the controller disarmed until reboot.
3. Use the existing UDP commands on port 4210 and serial monitor at 115200.
   Send a fresh disarmed setpoint (`0,0,0,0,0`) first. Verify IMU, pilot and
   telemetry status are healthy. A new arm request (`0,0,0,0,1`) must have zero
   throttle; the firmware waits for FPGA acknowledgement before allowing duty.
4. Verify all four mixed duties and their signs on the bench before connecting
   motor power. To disarm, send `0,0,0,0,0` and confirm all outputs return to zero.

The firmware disarms on stale UDP commands, stale FPGA feedback, hardware
watchdog/kill/failsafe status, IMU read failure, bad sample timing or unreasonable
attitude. After any fault, a fresh explicit pilot disarm is required before a
new arm request. FPGA watchdog and hardware kill remain independent.

## Build and tests

Open this folder in PlatformIO or run `pio run`. The hardware IMU bench project
and standalone UART link test are still available in their existing directories.

Host test from this directory:

```sh
gcc -std=c11 -Wall -Wextra -Werror -I src -I uart_link_test/src host_tests/flight_control_test.c src/flight_control.c -lm -o flight_control_test
./flight_control_test
```

The test covers mixer directions and limits, collective-preserving saturation,
PID integral behavior, attitude filtering, arming handshake and fault recovery.
Run the protocol test in `uart_link_test` to check the command encoder and
telemetry decoder separately.
