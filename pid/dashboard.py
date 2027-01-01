#!/usr/bin/env python3
"""
Zero-dependency live Madgwick AHRS & PID telemetry dashboard.
Supports both USB serial and wireless Wi-Fi UDP!

Usage:
  USB mode:   python3 pid/dashboard.py /dev/ttyACM0
  Wi-Fi mode: python3 pid/dashboard.py --wifi
"""
import json
import os
import queue
import re
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import serial

BAUD = 115200
HTTP_PORT = 8765
UDP_CTRL_PORT = 4210
UDP_TELEM_PORT = 4211
DEFAULT_DRONE_IP = "192.168.4.1"
HERE = os.path.dirname(os.path.abspath(__file__))

WIFI_MODE = "--wifi" in sys.argv
if WIFI_MODE:
    idx = sys.argv.index("--wifi")
    DRONE_IP = sys.argv[idx + 1] if len(sys.argv) > idx + 1 and not sys.argv[idx + 1].startswith("-") else DEFAULT_DRONE_IP
    PORT = f"udp://{DRONE_IP}:{UDP_CTRL_PORT}"
else:
    DRONE_IP = DEFAULT_DRONE_IP
    PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"

LINE_RE = re.compile(
    r"IMU=(\d+)\s+pilot=(\d+)\s+state=(\d+)\s+"
    r"roll=([-0-9.]+)\s+pitch=([-0-9.]+)(?:\s+yaw=([-0-9.]+))?\s+"
    r"M=(\d+),(\d+),(\d+),(\d+)"
    r"(?:\s+a=([-0-9.]+),([-0-9.]+),([-0-9.]+))?"
    r"(?:\s+g=([-0-9.]+),([-0-9.]+),([-0-9.]+))?"
)

_clients_lock = threading.Lock()
_clients: list[queue.Queue] = []
_ser_lock = threading.Lock()
_ser: serial.Serial | None = None
_udp_sock: socket.socket | None = None
_latest: dict = {"connected": False, "port": PORT}


def _broadcast(payload: dict) -> None:
    msg = f"data: {json.dumps(payload)}\n\n".encode("utf-8")
    with _clients_lock:
        dead = []
        for q in _clients:
            try:
                if q.qsize() > 30:
                    try:
                        q.get_nowait()
                    except queue.Empty:
                        pass
                q.put_nowait(msg)
            except Exception:
                dead.append(q)
        for q in dead:
            _clients.remove(q)


def _handle_line(line: str) -> None:
    global _latest
    m = LINE_RE.search(line)
    if m:
        data = {
            "type": "telemetry",
            "ts": time.time(),
            "connected": True,
            "imu": int(m.group(1)),
            "pilot": int(m.group(2)),
            "state": int(m.group(3)),
            "roll": float(m.group(4)),
            "pitch": float(m.group(5)),
            "yaw": float(m.group(6)) if m.group(6) is not None else 0.0,
            "m": [int(m.group(7)), int(m.group(8)), int(m.group(9)), int(m.group(10))],
            "a": [
                float(m.group(11)) if m.group(11) is not None else 0.0,
                float(m.group(12)) if m.group(12) is not None else 0.0,
                float(m.group(13)) if m.group(13) is not None else 0.0,
            ],
            "g": [
                float(m.group(14)) if m.group(14) is not None else 0.0,
                float(m.group(15)) if m.group(15) is not None else 0.0,
                float(m.group(16)) if m.group(16) is not None else 0.0,
            ],
        }
        _latest = data
        _broadcast(data)
    elif line and any(tag in line for tag in ("PID:", "LEVEL:", "STOP:", "M1:", "M2:", "M3:", "M4:", "ALL:", "Single test", "Motor test")):
        _broadcast({"type": "log", "line": line})


def _serial_reader() -> None:
    global _ser, _latest
    while True:
        try:
            s = serial.Serial(PORT, BAUD, timeout=0.2)
            with _ser_lock:
                _ser = s
            _broadcast({"type": "status", "connected": True, "port": PORT})
            while True:
                raw = s.readline()
                if not raw:
                    continue
                _handle_line(raw.decode("utf-8", errors="replace").strip())
        except (serial.SerialException, OSError) as exc:
            _latest = {"connected": False, "port": PORT, "error": str(exc)}
            _broadcast({"type": "status", "connected": False, "port": PORT, "error": str(exc)})
            with _ser_lock:
                if _ser is not None:
                    try:
                        _ser.close()
                    except Exception:
                        pass
                    _ser = None
            time.sleep(1.5)


def _udp_reader() -> None:
    global _udp_sock, _latest
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", UDP_TELEM_PORT))
    sock.settimeout(0.25)
    _udp_sock = sock

    last_hello = 0.0
    last_rx = 0.0
    while True:
        now = time.monotonic()
        if now - last_hello >= 0.5:
            try:
                sock.sendto(b"HELLO", (DRONE_IP, UDP_CTRL_PORT))
            except OSError:
                pass
            last_hello = now
        try:
            data, _ = sock.recvfrom(1024)
            last_rx = now
            line = data.decode("utf-8", errors="replace").strip()
            if line:
                _handle_line(line)
        except socket.timeout:
            if last_rx == 0.0 or now - last_rx > 2.0:
                _latest = {"connected": False, "port": PORT}
                _broadcast({"type": "status", "connected": False, "port": PORT})
        except OSError:
            time.sleep(0.5)


def _send_command(cmd: str) -> bool:
    if WIFI_MODE:
        if _udp_sock is None:
            return False
        try:
            _udp_sock.sendto(f"CMD:{cmd}".encode("utf-8"), (DRONE_IP, UDP_CTRL_PORT))
            return True
        except OSError:
            return False
    with _ser_lock:
        if _ser is not None and _ser.is_open:
            try:
                _ser.write((cmd + "\n").encode("utf-8"))
                _ser.flush()
                return True
            except Exception:
                return False
    return False


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            html_path = os.path.join(HERE, "dashboard.html")
            with open(html_path, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif parsed.path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            q: queue.Queue = queue.Queue()
            with _clients_lock:
                _clients.append(q)
            try:
                self.wfile.write(f"data: {json.dumps(_latest)}\n\n".encode("utf-8"))
                self.wfile.flush()
                while True:
                    try:
                        msg = q.get(timeout=5.0)
                        self.wfile.write(msg)
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                with _clients_lock:
                    if q in _clients:
                        _clients.remove(q)
        else:
            self.send_error(404)

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path == "/cmd":
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length).decode("utf-8", errors="replace")
            try:
                cmd = json.loads(raw).get("cmd", "").strip()
            except Exception:
                cmd = ""
            ok = _send_command(cmd) if cmd else False
            resp = json.dumps({"ok": ok, "cmd": cmd}).encode("utf-8")
            self.send_response(200 if ok else 503)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(resp)))
            self.end_headers()
            self.wfile.write(resp)
        else:
            self.send_error(404)


def main() -> int:
    target = _udp_reader if WIFI_MODE else _serial_reader
    threading.Thread(target=target, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", HTTP_PORT), Handler)
    mode = f"Wi-Fi UDP ({DRONE_IP}:{UDP_CTRL_PORT} -> :{UDP_TELEM_PORT})" if WIFI_MODE else f"USB Serial ({PORT})"
    print(f"Madgwick AHRS Dashboard running at http://localhost:{HTTP_PORT} [{mode}]", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
