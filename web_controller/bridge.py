#!/usr/bin/env python3
"""Local HTTP + WebSocket-to-UDP bridge for the ESP32-S3 Drone Controller.

Serves the web UI on http://localhost:<http_port>/ and forwards control frames
received over ws://localhost:<http_port>/ws as 12-byte binary UDP packets to
the ESP32-S3 SoftAP (default 192.168.4.1:4210).
"""

import argparse
import asyncio
import json
import pathlib
import socket
import struct
import time

from aiohttp import WSMsgType, web

WEB_DIR = pathlib.Path(__file__).resolve().parent
INDEX_HTML = WEB_DIR / "index.html"
MOTOR27_HTML = WEB_DIR / "motors.html"
MOTORS_HTML = WEB_DIR / "motors.html"


def clamp(val: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(val)))


def pack_drone_packet(
    throttle: int, roll: int, pitch: int, yaw: int, armed: bool
) -> bytes:
    """Pack the 12-byte binary packet expected by wifi_udp.c:parse_udp_packet().

    Layout: [0xAA, 0x55, thr_H, thr_L, roll_H, roll_L,
             pitch_H, pitch_L, yaw_H, yaw_L, arm, xor_crc]
    where xor_crc = XOR of bytes[2..10].
    """
    thr = clamp(throttle, 0, 1000)
    r = clamp(roll, -500, 500)
    p = clamp(pitch, -500, 500)
    y = clamp(yaw, -500, 500)
    arm_byte = 1 if armed else 0

    # If disarmed, force throttle to 0 as an extra safety guard on the bridge.
    if arm_byte == 0:
        thr = 0

    header_and_body = struct.pack(">2sHhhhB", b"\xaa\x55", thr, r, p, y, arm_byte)
    crc = 0
    for byte in header_and_body[2:11]:
        crc ^= byte
    return header_and_body + bytes([crc])


class UdpBridgeState:
    def __init__(self, drone_ip: str, drone_port: int) -> None:
        self.drone_ip = drone_ip
        self.drone_port = drone_port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tx_packets = 0
        self.last_tx_time = 0.0

    def send_control(
        self, throttle: int, roll: int, pitch: int, yaw: int, armed: bool
    ) -> bytes:
        pkt = pack_drone_packet(throttle, roll, pitch, yaw, armed)
        self.sock.sendto(pkt, (self.drone_ip, self.drone_port))
        self.tx_packets += 1
        self.last_tx_time = time.monotonic()
        return pkt

    def send_disarm(self) -> None:
        self.send_control(0, 0, 0, 0, False)


async def handle_index(request: web.Request) -> web.Response:
    return web.FileResponse(INDEX_HTML)


async def handle_motors(request: web.Request) -> web.Response:
    return web.FileResponse(MOTORS_HTML)


async def handle_ws(request: web.Request) -> web.WebSocketResponse:
    ws = web.WebSocketResponse(heartbeat=5.0)
    await ws.prepare(request)

    bridge: UdpBridgeState = request.app["bridge"]
    peer = request.remote or "unknown"
    print(f"[WS] Client connected: {peer}")

    await ws.send_json(
        {
            "type": "hello",
            "drone_ip": bridge.drone_ip,
            "drone_port": bridge.drone_port,
            "tx_packets": bridge.tx_packets,
        }
    )

    try:
        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                try:
                    data = json.loads(msg.data)
                    pkt = bridge.send_control(
                        throttle=int(data.get("t", 0)),
                        roll=int(data.get("r", 0)),
                        pitch=int(data.get("p", 0)),
                        yaw=int(data.get("y", 0)),
                        armed=bool(data.get("a", False)),
                    )
                    if bridge.tx_packets % 10 == 0:
                        await ws.send_json(
                            {
                                "type": "stats",
                                "tx_packets": bridge.tx_packets,
                                "last_hex": pkt.hex(" "),
                            }
                        )
                except (ValueError, TypeError, json.JSONDecodeError) as exc:
                    await ws.send_json({"type": "error", "message": str(exc)})
            elif msg.type == WSMsgType.ERROR:
                print(f"[WS] Error: {ws.exception()}")
    finally:
        # Safety: immediately send a disarm packet if the browser tab disconnects.
        bridge.send_disarm()
        print(f"[WS] Client disconnected ({peer}); sent DISARM UDP packet.")

    return ws


def create_app(drone_ip: str, drone_port: int) -> web.Application:
    app = web.Application()
    app["bridge"] = UdpBridgeState(drone_ip, drone_port)
    app.router.add_get("/", handle_index)
    app.router.add_get("/motors", handle_motors)
    app.router.add_get("/motor27", handle_motors)
    app.router.add_get("/ws", handle_ws)
    return app


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Local WebSocket-to-UDP bridge for the ESP32-S3 drone."
    )
    parser.add_argument("--http-host", default="127.0.0.1", help="HTTP bind host")
    parser.add_argument("--http-port", type=int, default=8080, help="HTTP/WS port")
    parser.add_argument(
        "--drone-ip", default="192.168.4.1", help="ESP32 SoftAP IP address"
    )
    parser.add_argument(
        "--drone-port", type=int, default=4210, help="ESP32 UDP control port"
    )
    args = parser.parse_args()

    print(
        f"Drone Web Controller running at http://{args.http_host}:{args.http_port}\n"
        f"Motors 27-30 ON/OFF page at   http://{args.http_host}:{args.http_port}/motors\n"
        f"Forwarding WebSocket frames -> UDP {args.drone_ip}:{args.drone_port}"
    )
    app = create_app(args.drone_ip, args.drone_port)
    web.run_app(app, host=args.http_host, port=args.http_port, print=None)


if __name__ == "__main__":
    main()
