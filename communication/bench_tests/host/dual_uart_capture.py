import serial, time, collections
from pathlib import Path

def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc

def port(name):
    s = serial.Serial(port=None, baudrate=115200, timeout=0)
    s.port = name
    s.dtr = False
    s.rts = False
    s.open()
    return s

def main():
    fpga = port("COM5")
    try:
        esp = port("COM6")
    except Exception as exc:
        print("ESP32 console unavailable:", exc, flush=True)
        esp = None
    buf = bytearray()
    console = bytearray()
    counts = collections.Counter()
    errors = []
    seqs = []
    end = time.monotonic() + 20
    try:
        while time.monotonic() < end:
            buf.extend(fpga.read(4096))
            if esp:
                console.extend(esp.read(4096))
            while len(buf) >= 6:
                if buf[:2] != b"\x55\xaa":
                    del buf[0]
                    continue
                frame = buf[:6]
                if crc8(frame[2:5]) != frame[5]:
                    counts["crc_invalid"] += 1
                    del buf[0]
                    continue
                del buf[:6]
                status, error, seq = frame[2:5]
                key = f"watchdog={(status >> 2) & 1} arm_state={status & 3}"
                if counts[key] == 0:
                    print(f"FPGA: {key} sequence={seq} RX errors={error}", flush=True)
                counts[key] += 1
                errors.append(error)
                seqs.append(seq)
            time.sleep(.01)
    finally:
        fpga.close()
        if esp:
            esp.close()
    print("FPGA results:", dict(counts))
    if seqs:
        print("Valid telemetry frames:", len(seqs), "sequence first/last:", seqs[0], seqs[-1], "FPGA RX errors first/last:", errors[0], errors[-1])
    print("ESP32 console bytes:", len(console))
    decoded = console.decode("utf-8", errors="replace")
    for line in decoded.splitlines()[-45:]:
        print(line)
    Path(__file__).with_name("dual_uart_esp_console.txt").write_text(decoded, encoding="utf-8")

if __name__ == "__main__":
    main()
