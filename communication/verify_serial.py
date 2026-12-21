#!/usr/bin/env python3
"""Verify sending and receiving serial data with the connected ESP32-S3-N16R8."""

import glob
import sys
import time
import serial


def find_port() -> str:
    if len(sys.argv) > 1:
        return sys.argv[1]
    candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if not candidates:
        raise SystemExit(
            "No /dev/ttyACM* or /dev/ttyUSB* device found. "
            "Connect the ESP32-S3-N16R8 and pass the port if needed."
        )
    return candidates[0]


def read_until_match(ser: serial.Serial, expected: str, timeout: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        print(f"<- {line}")
        if expected in line:
            return True
    return False


def main() -> None:
    port = find_port()
    print(f"Opening {port} at 115200 baud...")
    with serial.Serial(port, 115200, timeout=0.5) as ser:
        time.sleep(0.5)
        ser.reset_input_buffer()

        print("-> PING")
        ser.write(b"PING\n")
        if not read_until_match(ser, "PONG", timeout=5.0):
            raise SystemExit("FAIL: did not receive PONG from ESP32-S3.")

        payload = "hello-esp32-s3-n16r8"
        print(f"-> {payload}")
        ser.write(f"{payload}\n".encode("utf-8"))
        if not read_until_match(ser, f"RX_ACK: {payload}", timeout=5.0):
            raise SystemExit("FAIL: did not receive echo acknowledgment.")

        print("-> INFO")
        ser.write(b"INFO\n")
        read_until_match(ser, "==========================================", timeout=3.0)

    print("PASS: Verified bidirectional serial communication with ESP32-S3-N16R8.")


if __name__ == "__main__":
    main()
