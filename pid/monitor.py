#!/usr/bin/env python3
"""Live serial telemetry monitor for PID bench tuning on /dev/ttyACM0."""
import sys
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
BAUD = 115200


def main() -> int:
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.2)
    except serial.SerialException as exc:
        print(f"Serial error on {PORT}: {exc}", file=sys.stderr)
        return 1

    print(f"Monitoring {PORT} @ {BAUD} (Ctrl+C to stop)...")
    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if "IMU=" in line or "Single test" in line or "Motor test" in line:
                print(line)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
