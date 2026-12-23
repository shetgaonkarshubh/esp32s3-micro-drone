# ESP32/FPGA bench diagnostics

These are the temporary diagnostic programs used while bringing up the
ESP32-S3-N16R8, GY-521 IMU and Tang Nano 9K. They reuse the production IMU driver
and FPGA packet encoder/parser.

## Select a firmware

This is a separate PlatformIO project. Firmware selection is by build
environment.

| Environment | Purpose |
| --- | --- |
| `i2c_scan` | Scan the bus at 100 and 400 kHz with GPIO9/8 and swapped assignments |
| `i2c_register_probe` | Compare repeated-start and split register reads; inspect WHO_AM_I and config/data registers |
| `imu_samples` | Run startup calibration and report accelerometer, gyro, temperature, successful reads and errors |
| `motor_5` | Motor 1, 51/1023 duty (5%), two-second pulse |
| `motor_15` | Motor 1, 154/1023 duty (15%), two-second pulse |
| `motor_20` | Motor 1, 205/1023 duty (20%), two-second pulse |
| `motor_30` | Motor 1, 307/1023 duty (30%), two-second pulse |
| `motor_40` | Motor 1, 409/1023 duty (40%), two-second pulse |

For example, build and flash an IMU probe from this directory:

```sh
pio run -e i2c_register_probe
pio run -e i2c_register_probe -t upload --upload-port COM7
pio device monitor -p COM7 -b 115200
```

Use the actual serial port of your board. COM7 was the CH343 UART bridge on the
tested Windows laptop; native USB is another connector. The IMU tests send
no motor commands, so keep the motor supply disconnected.

## Motor 1 bench test

This temporary firmware does not run the IMU or PID loop. It starts disarmed,
waits for healthy FPGA telemetry, and arms with zero duties. Only the literal
serial command `MOTOR1` triggers a pulse on M1 (FPGA package pin 27). The
selected duty is sent after FPGA arming acknowledgement. The firmware returns
to disarmed after two seconds or on stale telemetry or fault. `STOP` disarms.

Use the 3.3 V FPGA PWM output through a suitable motor driver with a flyback
diode, external gate pulldown and a separate rated motor supply. Remove the
propeller before any powered bench test. Keep the motor power disconnected for
logic-only tests. The FPGA may accept motor commands even if the physical
driver or motor wiring is faulty, so telemetry cannot establish motor speed or
actual pin voltage.

Example build with the 5% environment:

```sh
pio run -e motor_5
pio run -e motor_5 -t upload --upload-port COM7
```

With the correct firmware uploaded, open the UART0 console at 115200 and
observe a disarmed status (FPGA=01, telemetry=1, M1=0). Enter the command only
when the motor circuit is ready. Alternatively, with pyserial installed:

```sh
python host/run_motor_pulse.py --port COM7 --expected-duty 51 --run
```

The helper verifies a healthy disarmed start, triggers one pulse, checks the
reported duty and timed shutdown, and sends STOP on exit. Its expected duty
argument is a verification value, not a way to configure the firmware.

Restore the normal `communication` PlatformIO project before flight testing.
The diagnostic firmware replaces the flight application while programmed.

## UART capture and live tests

The dual-port capture helper in `host/dual_uart_capture.py` was used with the
FPGA USB UART-mirror diagnostic bitstream and ESP32 serial console. Adjust its
port names at the top of main() to match your hardware. Production FPGA
firmware does not mirror UART telemetry to its USB port.

`host/reset_and_capture.py` resets the ESP32 and prints live boot and flight
status. Use its `--native-usb` option for the native ESP32 USB JTAG/serial
connector.

Bench observations: the GY-521 responded at 0x68, reported WHO_AM_I 0x75, and
passed register verification, gyro calibration and repeated sample batches
without read errors when the I2C wiring was working. The five motor pulse
settings above were accepted by the FPGA and each returned to disarmed
with zero UART CRC errors. No physical motor movement was confirmed by those
serial observations.
