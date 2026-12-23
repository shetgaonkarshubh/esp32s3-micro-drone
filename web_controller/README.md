# ESP32-S3 Drone Web Controller (WebSocket → UDP Bridge)

A browser-based ground control station for the ESP32-S3 micro drone. Because browsers cannot send raw UDP packets directly, `bridge.py` serves the web UI over HTTP and forwards WebSocket control frames as 12-byte binary UDP packets to the ESP32-S3 SoftAP (`192.168.4.1:4210`).

## Quick Start

1. Connect your computer to the drone's Wi-Fi SoftAP:
   - **SSID:** `ESP32S3-Drone-AP`
   - **Password:** `drone1234`
2. Start the local bridge (requires Python 3 and `aiohttp`):
   ```bash
   python3 web_controller/bridge.py
   ```
   Optional flags: `--http-host 127.0.0.1 --http-port 8080 --drone-ip 192.168.4.1 --drone-port 4210`
3. Open `http://127.0.0.1:8080` in your browser.

## Controls

- **Virtual Sticks:** Drag with mouse or touch (Left: Throttle/Yaw, Right: Roll/Pitch).
- **Keyboard:**
  - `W` / `S` — Throttle up / down
  - `A` / `D` — Yaw left / right (auto-centers on release)
  - `↑` / `↓` — Pitch forward / back (auto-centers on release)
  - `←` / `→` — Roll left / right (auto-centers on release)
  - `Space` — Emergency Disarm (sets throttle to `0`)
- **Gamepad:** Any USB/Bluetooth controller via `navigator.getGamepads()` (Button 0 toggles Arm/Disarm).
