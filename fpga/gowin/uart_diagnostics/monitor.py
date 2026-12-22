import argparse
import time
import serial

def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 0xff
    return crc

def monitor(port, duration):
    buf = bytearray()
    valid = invalid = 0
    watchdog = set()
    states = set()
    errors = []
    end = time.monotonic() + duration
    with serial.Serial(port, 115200, timeout=0.1) as ser:
        while time.monotonic() < end:
            buf.extend(ser.read(1024))
            while len(buf) >= 6:
                if buf[:2] != b"\x55\xaa":
                    del buf[0]
                    continue
                frame = buf[:6]
                if crc8(frame[2:5]) != frame[5]:
                    invalid += 1
                    del buf[0]
                    continue
                del buf[:6]
                valid += 1
                status, count, sequence = frame[2:5]
                wdt, state = bool(status & 4), status & 3
                if wdt not in watchdog or state not in states:
                    print(f"seq={sequence} watchdog={int(wdt)} arm_state={state} rx_errors={count}", flush=True)
                watchdog.add(wdt)
                states.add(state)
                errors.append(count)
    print(f"Valid FPGA frames: {valid}; CRC-invalid frames: {invalid}")
    print(f"Watchdog values observed: {sorted(int(v) for v in watchdog)}")
    if errors:
        print(f"FPGA RX error counter first/last: {errors[0]}/{errors[-1]}")
    return valid

def monitor_raw_rx(port, duration):
    """Inspect bytes received on the FPGA's external UART RX pin."""
    data = bytearray()
    end = time.monotonic() + duration
    with serial.Serial(port, 115200, timeout=0.1) as ser:
        while time.monotonic() < end:
            data.extend(ser.read(1024))
    zero_command = bytes.fromhex("aa55") + bytes(10)
    exact = data.count(zero_command)
    print(f"Received bytes: {len(data)}")
    print(f"AA 55 sync headers: {data.count(bytes.fromhex('aa55'))}")
    print(f"Exact disarmed commands: {exact}")
    print(f"First 96 bytes: {data[:96].hex(' ')}")
    return exact

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("port")
    parser.add_argument("--seconds", type=float, default=8)
    parser.add_argument("--raw-rx", action="store_true", help="use the raw RX diagnostic bitstream")
    args = parser.parse_args()
    capture = monitor_raw_rx if args.raw_rx else monitor
    raise SystemExit(0 if capture(args.port, args.seconds) else 1)
