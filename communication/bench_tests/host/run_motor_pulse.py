"""Trigger one explicit, time-bounded motor bench pulse and verify shutdown."""
import argparse
import re
import time

import serial

def read_line(port):
    line = port.readline().decode("utf-8", "replace").strip()
    if line:
        print(line, flush=True)
    return line

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--expected-duty", type=int, required=True,
                        choices=(51, 154, 205, 307, 409))
    parser.add_argument("--run", action="store_true",
                        help="Explicitly authorize one motor pulse")
    args = parser.parse_args()
    if not args.run:
        parser.error("Specify --run when ready to trigger the pulse.")

    port = serial.Serial(port=None, baudrate=115200, timeout=0.15,
                         write_timeout=0.5)
    port.port = args.port
    port.dtr = False
    port.rts = False
    port.open()
    try:
        end = time.monotonic() + 8
        while time.monotonic() < end:
            line = read_line(port)
            if re.fullmatch(r"FPGA=01 telemetry=1 CRC=0 M1=0 M2=0 M3=0 M4=0 state=0", line):
                break
        else:
            raise SystemExit("No healthy disarmed starting status; pulse not sent.")

        port.write(b"MOTOR1\n")
        port.flush()
        end = time.monotonic() + 12
        armed = saw_m1 = saw_m2 = saw_m3 = saw_m4 = stopped = disarmed = False
        while time.monotonic() < end:
            line = read_line(port)
            if "FPGA acknowledged arm" in line:
                armed = True
            if f"M1={args.expected_duty} " in line:
                saw_m1 = True
            if f"M2={args.expected_duty} " in line:
                saw_m2 = True
            if f"M3={args.expected_duty} " in line:
                saw_m3 = True
            if f"M4={args.expected_duty} " in line:
                saw_m4 = True
            if "Test stopped" in line:
                stopped = True
            if stopped and re.fullmatch(
                r"FPGA=01 telemetry=1 CRC=0 M1=0 M2=0 M3=0 M4=0 state=0", line
            ):
                disarmed = True
                break
        print(f"RESULT arm_ack={armed} m1_observed={saw_m1} m2_observed={saw_m2} m3_observed={saw_m3} m4_observed={saw_m4} timed_stop={stopped} disarmed={disarmed}")
        if not (armed and saw_m1 and saw_m2 and saw_m3 and saw_m4 and stopped and disarmed):
            raise SystemExit("Pulse did not meet the requested telemetry checks.")
    finally:
        try:
            port.write(b"STOP\n")
            port.flush()
            end = time.monotonic() + 2
            while time.monotonic() < end:
                line = read_line(port)
                if "M1=0 M2=0 M3=0 M4=0 state=0" in line:
                    print("Final:", line)
                    break
            else:
                print("No final zero-duty status received.")
        finally:
            port.close()

if __name__ == "__main__":
    main()
