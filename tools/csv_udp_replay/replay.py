#!/usr/bin/env python3
"""Replay two recorded encoder CSV streams as RWCONTROL UDP feedback."""

import argparse
import csv
import socket
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

DEFAULT_DIR = Path(r"D:/Documents/GitHub/Stewart/Stewart数据处理/output/separated/leg_length_20260625_120931")
DEFAULT_FILES = [DEFAULT_DIR / f"leg_length_20260625_120931_platform{i}_encoder.csv" for i in (1, 2)]
SOURCE_IPS = ("192.168.31.88", "192.168.31.89")


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def packet(positions):
    body = struct.pack("<4B6i6i", 0xA5, 0x55, 0x16, 0, *positions, *([0] * 6))
    return body + struct.pack(">H", crc16(body))


def load_csv(path):
    samples = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = {"timestamp", *(f"P{i}" for i in range(1, 7))}
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            raise ValueError(f"{path}: missing required columns {sorted(required)}")
        for line, row in enumerate(reader, 2):
            try:
                stamp = datetime.fromisoformat(row["timestamp"])
                values = [int(row[f"P{i}"]) for i in range(1, 7)]
                frame = packet(values)
            except (ValueError, TypeError, struct.error) as exc:
                raise ValueError(f"{path}:{line}: invalid timestamp or INT32 position: {exc}") from exc
            if samples and stamp < samples[-1][0]:
                raise ValueError(f"{path}:{line}: timestamps are not monotonic")
            samples.append((stamp, frame))
    if not samples:
        raise ValueError(f"{path}: no samples")
    return samples


def main():
    parser = argparse.ArgumentParser(description="Replay two encoder CSV files as UDP feedback.")
    parser.add_argument("--platform1", type=Path, default=DEFAULT_FILES[0], help="platform1 encoder CSV")
    parser.add_argument("--platform2", type=Path, default=DEFAULT_FILES[1], help="platform2 encoder CSV")
    parser.add_argument("--host", default="192.168.31.1", help="host receive IP (default: 192.168.31.1)")
    parser.add_argument("--host-port", type=int, default=8080, help="host receive port (default: 8080)")
    parser.add_argument("--speed", type=float, default=1.0, help="replay speed multiplier (default: 1)")
    parser.add_argument("--loop-gap", type=float, default=0.01, help="seconds of recorded time between loops (default: 0.01)")
    parser.add_argument("--duration", type=float, default=0, help="stop after seconds of wall time; 0 runs indefinitely")
    args = parser.parse_args()
    if not 1 <= args.host_port <= 65535 or not 0 < args.speed < float('inf') or not 0 < args.loop_gap < float('inf') or not 0 <= args.duration < float('inf'):
        parser.error("invalid port, speed, loop gap, or duration")

    streams = [load_csv(args.platform1), load_csv(args.platform2)]
    origin = min(stream[0][0] for stream in streams)
    events = [((stamp - origin).total_seconds(), index, frame)
              for index, stream in enumerate(streams) for stamp, frame in stream]
    events.sort(key=lambda event: (event[0], event[1]))
    cycle = events[-1][0] + args.loop_gap
    sockets = []
    try:
        for ip in SOURCE_IPS:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sockets.append(sock)
            sock.bind((ip, 8080))
        print(f"Destination: {args.host}:{args.host_port}; samples: {len(streams[0])}/{len(streams[1])}; cycle: {cycle:.3f}s; speed: {args.speed:g}x", flush=True)
        start = time.monotonic()
        loop = 0
        while True:
            for offset, index, frame in events:
                target = start + (loop * cycle + offset) / args.speed
                if args.duration and target >= start + args.duration:
                    return
                delay = target - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                try:
                    sockets[index].sendto(frame, (args.host, args.host_port))
                except ConnectionResetError:
                    # Windows may report an earlier ICMP port-unreachable here.
                    print("Warning: host port unreachable; feedback frame dropped", file=sys.stderr)
            loop += 1
            print(f"Completed loop {loop}", flush=True)
    finally:
        for sock in sockets:
            sock.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.")
    except (OSError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
