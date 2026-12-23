"""Reset the ESP32 and capture boot, IMU and flight-controller logs."""
import argparse
import time

import serial
from esptool.reset import HardReset

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--native-usb", action="store_true")
    parser.add_argument("--seconds", type=float, default=12)
    args = parser.parse_args()

    port = serial.Serial(port=None, baudrate=115200, timeout=0.2)
    port.port = args.port
    port.dtr = False
    port.rts = False
    port.open()
    try:
        port.reset_input_buffer()
        HardReset(port, uses_usb=args.native_usb)()
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            line = port.readline().decode("utf-8", "replace").strip()
            if line:
                print(line, flush=True)
    finally:
        port.close()

if __name__ == "__main__":
    main()
