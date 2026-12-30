#!/usr/bin/env python3
"""Send a bench-test command to the ESP32-S3 over USB-Serial/JTAG."""
import re
import sys
import time
import serial

PORT = "/dev/ttyACM0"
BAUD = 115200


def _compute_wait_seconds(cmd: str) -> float:
    upper = cmd.upper()
    if upper == "SEQ20":
        return 10.5
    if upper == "TEST100":
        return 7.5
    match = re.fullmatch(r"M[1-4]\s+\d+%?\s+(\d+(?:\.\d+)?)s?", upper)
    if match:
        return max(3.5, float(match.group(1)) + 2.5)
    return 4.5


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: motor_cmd.py <CMD>", file=sys.stderr)
        return 1

    cmd = " ".join(sys.argv[1:]).strip()
    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.1)
    except serial.SerialException as exc:
        print(f"Serial error on {PORT}: {exc}", file=sys.stderr)
        return 1

    try:
        deadline = time.monotonic() + 4.0
        ready = False
        while time.monotonic() < deadline:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line:
                print(line)
                if "Flight control on Core" in line:
                    ready = True
                    break

        if not ready:
            print("Warning: boot banner not seen before sending command", file=sys.stderr)

        ser.write((cmd + "\n").encode("utf-8"))
        ser.flush()

        wait_s = _compute_wait_seconds(cmd)
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line:
                print(line)
                if "Motor test complete" in line or "STOP: all motors zero" in line:
                    break
                if line.startswith("ERR:"):
                    return 2
    finally:
        ser.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
