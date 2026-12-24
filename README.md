# ESP32-S3 + Tang Nano 9K Micro Drone

Dual-controller quadcopter architecture combining an **ESP32-S3-N16R8** (Wi-Fi SoftAP, 500 Hz IMU attitude/PID flight loop) with a **Gowin Tang Nano 9K FPGA** (hardware UART watchdog, CRC-8 validation, arming FSM, and 4-channel motor PWM).

## Repository Layout

| Directory | Purpose |
| :--- | :--- |
| [`communication/`](communication/) | Main ESP-IDF / PlatformIO flight controller firmware (Core 0 Wi-Fi UDP + CLI, Core 1 500 Hz PID & mixer) |
| [`communication/bench_tests/`](communication/bench_tests/) | Hardware bring-up environments (I2C scan, MPU6050 probes, single-motor pulse, and `motor27_wifi` ON/OFF bench mode) |
| [`communication/uart_link_test/`](communication/uart_link_test/) | Shared FPGA CRC-8 UART protocol (`fpga_protocol.c/.h`) and standalone link test |
| [`hardware/imu/`](hardware/imu/) | Shared MPU6050 I2C driver (`mpu6050.c/.h`) and standalone IMU test |
| [`fpga/`](fpga/) | Verilog modules, simulation testbenches, and Tang Nano 9K Gowin project (`fpga/gowin/`) |
| [`web_controller/`](web_controller/) | Browser ground control station (`bridge.py` WebSocket-to-UDP bridge, full controller `/`, and Motor 27 switch `/motor27`) |

## Hardware Wiring

| ESP32-S3 GPIO | Connection |
| :--- | :--- |
| `GPIO9` | MPU6050 `SDA` |
| `GPIO8` | MPU6050 `SCL` |
| `GPIO16` (`UART1 TX`) | Tang Nano 9K pin `25` (`RX`) |
| `GPIO18` (`UART1 RX`) | Tang Nano 9K pin `26` (`TX`) |
| `GND` | Common ground (MPU6050 + FPGA) |

FPGA motor outputs **M1 / M2 / M3 / M4** map to Tang Nano 9K package pins **27 / 28 / 29 / 30**.

## Quick Start

### 1. Build & Flash ESP32-S3 Firmware
For the **full flight controller** (`communication/`):
```bash
cd communication
pio run -t upload
```

For the **Motor 27 (M1) Wi-Fi ON/OFF bench test** (`communication/bench_tests/`):
```bash
cd communication/bench_tests
pio run -e motor27_wifi -t upload
```

### 2. Connect & Run the Web Controller
1. Connect your laptop Wi-Fi to the ESP32-S3 SoftAP:
   - **SSID:** `ESP32S3-Drone-AP`
   - **Password:** `drone1234`
2. Start the local WebSocket-to-UDP bridge from the repo root:
   ```bash
   python3 web_controller/bridge.py
   ```
3. Open in your browser:
   - **Full Ground Control:** `http://127.0.0.1:8080/`
   - **Motor 27 (Pin 27) ON/OFF Switch:** `http://127.0.0.1:8080/motor27`

## Further Documentation
- [communication/README.md](communication/README.md) — Flight control, mixer, wiring, and host C tests
- [communication/bench_tests/README.md](communication/bench_tests/README.md) — Bench diagnostic environments
- [fpga/gowin/README.md](fpga/gowin/README.md) — Tang Nano 9K bitstream build and constraints
- [web_controller/README.md](web_controller/README.md) — Web controller usage and keyboard/gamepad controls
