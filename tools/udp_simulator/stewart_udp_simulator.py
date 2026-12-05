#!/usr/bin/env python3
"""Local dual-controller UDP simulator for the RWCONTROL Qt host.

It binds two Windows KM-TEST loopback controller endpoints and sends 54-byte
periodic feedback:
  lower controller: 192.168.31.88:8080
  upper controller: 192.168.31.89:8080

The simulator also listens for host commands on both endpoints and can inject
three malformed sources: an unknown IP, an unexpected source port, and a CRC
error frame. No third-party Python packages are required.
"""

from __future__ import annotations

import argparse
import math
import select
import signal
import socket
import struct
import sys
import time
from dataclasses import dataclass
from typing import Iterable


CONTROLLER_PORT = 8080
LOWER_IP = "192.168.31.88"
UPPER_IP = "192.168.31.89"
BAD_PORT = 18080
UNKNOWN_PORT = 18081


def crc16_modbus(data: bytes) -> int:
    """Match rwcontrol::crc16Modbus; the wire format writes high byte first."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def build_periodic_feedback(cmd: int, positions: Iterable[int], torques: Iterable[int], *, corrupt_crc: bool = False) -> bytes:
    positions = list(positions)
    torques = list(torques)
    if len(positions) != 6 or len(torques) != 6:
        raise ValueError("periodic feedback requires exactly six positions and six torques")

    body = bytearray((0xA5, 0x55, cmd, 0x00))
    body.extend(struct.pack("<6i", *positions))
    body.extend(struct.pack("<6i", *torques))
    crc = crc16_modbus(body)
    body.extend(((crc >> 8) & 0xFF, crc & 0xFF))
    if corrupt_crc:
        body[-1] ^= 0xFF
    return bytes(body)


def hex_bytes(data: bytes) -> str:
    return " ".join(f"{byte:02X}" for byte in data)


def send_datagram(sock: socket.socket, payload: bytes, host: tuple[str, int]) -> bool:
    """Send without stopping when Windows reports an ICMP port-unreachable reset."""
    try:
        sock.sendto(payload, host)
        return True
    except ConnectionResetError:
        return False


@dataclass
class Controller:
    name: str
    ip: str
    port: int
    sock: socket.socket
    base_position: int
    phase: float
    sent: int = 0
    commands: int = 0

    @classmethod
    def create(cls, name: str, ip: str, port: int, base_position: int, phase: float) -> "Controller":
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((ip, port))
        sock.setblocking(False)
        return cls(name, ip, port, sock, base_position, phase)

    def periodic_packet(self, elapsed_s: float) -> bytes:
        # Deliberately distinct position bands make source mixing obvious in UI/CSV.
        positions = [
            self.base_position + axis * 100_000 + int(30_000 * math.sin(elapsed_s * 2.0 + self.phase + axis))
            for axis in range(6)
        ]
        torques = [int(100 * math.sin(elapsed_s * 3.0 + self.phase + axis * 0.4)) for axis in range(6)]
        return build_periodic_feedback(0x16, positions, torques)

    def send_feedback(self, host: tuple[str, int], elapsed_s: float) -> None:
        if send_datagram(self.sock, self.periodic_packet(elapsed_s), host):
            self.sent += 1

    def receive_commands(self) -> None:
        while True:
            try:
                payload, peer = self.sock.recvfrom(2048)
            except BlockingIOError:
                return
            except ConnectionResetError:
                continue
            self.commands += 1
            print(f"RX {self.name:<4} <- {peer[0]}:{peer[1]}  {hex_bytes(payload)}", flush=True)

    def close(self) -> None:
        self.sock.close()


def build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Simulate two RWCONTROL Stewart controllers on loopback.")
    parser.add_argument("--host", default="127.0.0.1", help="Host IP running the Qt upper computer (default: 127.0.0.1).")
    parser.add_argument("--host-port", type=int, default=8080, help="Host UDP listen port (default: 8080).")
    parser.add_argument("--rate", type=int, choices=(10, 50, 100), default=50, help="Periodic feedback rate in Hz (default: 50).")
    parser.add_argument("--duration", type=float, default=0.0, help="Stop after seconds; 0 means run until Ctrl+C.")
    parser.add_argument("--no-errors", action="store_true", help="Do not inject unknown-source, bad-port, or bad-CRC frames.")
    parser.add_argument("--error-every", type=int, default=50, help="Inject each error type every N valid ticks (default: 50).")
    return parser


def run(args: argparse.Namespace) -> int:
    if args.error_every <= 0:
        raise ValueError("--error-every must be positive")

    controllers = [
        Controller.create("lower", LOWER_IP, CONTROLLER_PORT, 10_000_000, 0.0),
        Controller.create("upper", UPPER_IP, CONTROLLER_PORT, 50_000_000, 1.3),
    ]
    bad_port_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    bad_port_socket.bind((LOWER_IP, BAD_PORT))
    host = (args.host, args.host_port)
    # Use the host-side test address on a different port. It is not one of the
    # configured controller IPs, but stays on the same KM-TEST adapter so
    # Windows can route it to the host listener.
    unknown_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    unknown_socket.bind((args.host, UNKNOWN_PORT))
    stop_requested = False

    def request_stop(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    print(f"Host destination: {host[0]}:{host[1]}")
    print(f"Controllers: lower={LOWER_IP}:{CONTROLLER_PORT}, upper={UPPER_IP}:{CONTROLLER_PORT}")
    print(f"Feedback rate: {args.rate} Hz per controller; position bands lower~10M, upper~50M.")
    if args.no_errors:
        print("Error injection: disabled")
    else:
        print(f"Error injection: every {args.error_every} ticks (unknown IP, wrong port, CRC error).")

    start = time.monotonic()
    next_tick = start
    tick = 0
    period_s = 1.0 / args.rate
    try:
        while not stop_requested:
            now = time.monotonic()
            if args.duration and now - start >= args.duration:
                break

            readable, _, _ = select.select([controller.sock for controller in controllers], [], [], max(0.0, next_tick - now))
            for sock in readable:
                next(controller for controller in controllers if controller.sock is sock).receive_commands()

            now = time.monotonic()
            if now < next_tick:
                continue

            elapsed_s = now - start
            for controller in controllers:
                controller.send_feedback(host, elapsed_s)
            tick += 1

            if not args.no_errors and tick % args.error_every == 0:
                send_datagram(unknown_socket, controllers[0].periodic_packet(elapsed_s), host)
                send_datagram(bad_port_socket, controllers[1].periodic_packet(elapsed_s), host)
                bad_crc = build_periodic_feedback(0x16,
                                                  [10_000_000 + axis for axis in range(6)],
                                                  [100 + axis for axis in range(6)],
                                                  corrupt_crc=True)
                send_datagram(controllers[0].sock, bad_crc, host)
                print(f"INJECT tick={tick}: unknown={args.host}:{UNKNOWN_PORT}, bad-port={LOWER_IP}:{BAD_PORT}, bad-crc={LOWER_IP}:8080", flush=True)

            if tick % args.rate == 0:
                print(f"TX {elapsed_s:6.1f}s: lower={controllers[0].sent}, upper={controllers[1].sent}", flush=True)

            next_tick += period_s
            if next_tick < now:
                next_tick = now + period_s
    finally:
        for controller in controllers:
            controller.close()
        bad_port_socket.close()
        unknown_socket.close()

    print("Stopped. " + ", ".join(f"{controller.name}: sent={controller.sent}, commands={controller.commands}" for controller in controllers))
    return 0


def main() -> int:
    try:
        return run(build_argument_parser().parse_args())
    except (OSError, ValueError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
