# PID Flight Control & Tuning (`pid/`)

Standalone, host-testable cascaded **Angle → Rate PID** controller, complementary attitude filter, and quad-X mixer matching the ESP32-S3 direct-PWM drone (`communication/src/flight_control.c`).

## Hardware Mapping
- `M1` (`GPIO4`) — Front-Left (**CCW**)
- `M2` (`GPIO5`) — Front-Right (**CW**)
- `M3` (`GPIO15`) — Rear-Right (**CCW**)
- `M4` (`GPIO7`) — Rear-Left (**CW**)
- `MPU6050` IMU — `SDA = GPIO9`, `SCL = GPIO8` (required: `IMU=1` before arming)

## Files
- `pid_config.h` — single file with all PID gains, limits, and filter time constants
- `pid.h` / `pid.c` — standalone cascaded PID + attitude filter + quad-X mixer
- `pid_test.c` — host unit tests (hover, roll/pitch/yaw signs, saturation, anti-windup, safety)
- `monitor.py` — live serial monitor for `IMU`, `roll`, `pitch`, and `M=M1,M2,M3,M4`

## Run Host Tests
```bash
gcc -Wall -Wextra -O2 pid/pid.c pid/pid_test.c -lm -o /tmp/pid_test && /tmp/pid_test
```

## Live Telemetry
```bash
python3 pid/monitor.py
```

## Step-by-Step Tuning Checklist (Props OFF first!)
1. **Verify IMU (`IMU=1`):** Reconnect MPU6050 and confirm `roll` & `pitch` signs in `monitor.py`:
   - Tilt **right** → `roll` positive; **rear** motor pushes up on tilt-back test.
   - Tilt **nose down** → `pitch` positive.
2. **Prop-off correction check:** Hold level, arm at low throttle (`~15–20%`), gently tilt the frame by hand:
   - Tilting **left** down should speed up **M1 & M4** (left side).
   - Tilting **nose** down should speed up **M1 & M2** (front side).
3. **Tethered / hand-held PID tuning** (edit `pid_config.h`):
   - **Start with P only:** set `KI = 0`, `KD = 0`, low `KP = 0.6`.
   - **Raise `KP`** until the frame fights your hand firmly without fast oscillation, then back off ~20%.
   - **Add `KD`** (e.g. `0.002` → `0.004` → `0.006`) to damp bounce-back. If motors buzz or get warm, `KD` is too high.
   - **Add `KI`** (e.g. `0.2` → `0.5` → `0.8`) last to hold level against battery sag or CG offset.
4. **Symptom guide:**
   - Slow wobble → `KP` too low
   - Fast oscillation / twitching → `KP` too high
   - Buzzing / hot motors → `KD` too high
   - Slow drift → `KI` too low (or CG / IMU calibration offset)
