#!/usr/bin/env python3
"""UDP periodic-feedback replay for the RWCONTROL Qt host.

Generates a figure-8 trajectory in the platform XY plane plus a sinusoidal roll
oscillation, runs IK to obtain six leg lengths, converts those to encoder
positions matching LegLengthCalculator's default formula, and emits valid 54-
byte periodic-feedback packets at 50 Hz to 127.0.0.1:8080.

Run with:
    python udp_replay.py
The Qt host should be already running with its local UDP port bound to 8080.
"""

import math
import socket
import struct
import time

# --- Platform geometry (must match StewartGeometry defaults) ---
LOWER_R = 300.0
UPPER_R = 200.0
LOWER_PHASE = 15.0
UPPER_PHASE = 15.0
UPPER_ROT = 30.0
HOME_Z = 400.0

# --- Encoder mapping (must match LegLengthCalculator defaults) ---
LEAD_MM = 5.0
REDUCTION = 1.5
PULSES_PER_TURN = 262144.0
OFFSET_MM = 10.0

DEG2RAD = math.pi / 180.0


def leg_angle_deg(leg_index: int, phase_deg: float, rotation_deg: float) -> float:
    hub = (leg_index + 1) // 2
    sign = 1.0 if (leg_index % 2) == 1 else -1.0
    return 120.0 * hub + sign * phase_deg + rotation_deg


def base_joints():
    out = []
    for i in range(6):
        rad = leg_angle_deg(i, LOWER_PHASE, 0.0) * DEG2RAD
        out.append((LOWER_R * math.cos(rad), LOWER_R * math.sin(rad), 0.0))
    return out


def platform_joints():
    out = []
    for i in range(6):
        rad = leg_angle_deg(i, UPPER_PHASE, UPPER_ROT) * DEG2RAD
        out.append((UPPER_R * math.cos(rad), UPPER_R * math.sin(rad), 0.0))
    return out


def rot_zyx(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp,           cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp,           sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp,               cp * sr,                cp * cr),
    )


def leg_lengths_for_pose(pose):
    x, y, z, roll, pitch, yaw = pose
    R = rot_zyx(roll, pitch, yaw)
    base = base_joints()
    platform = platform_joints()
    lens = []
    for i in range(6):
        px, py, pz = platform[i]
        tx = R[0][0] * px + R[0][1] * py + R[0][2] * pz + x
        ty = R[1][0] * px + R[1][1] * py + R[1][2] * pz + y
        tz = R[2][0] * px + R[2][1] * py + R[2][2] * pz + z
        bx, by, bz = base[i]
        lens.append(math.sqrt((tx - bx) ** 2 + (ty - by) ** 2 + (tz - bz) ** 2))
    return lens


def length_to_position(length_mm: float) -> int:
    """Inverse of LegLengthCalculator.calculate."""
    return int(round((length_mm + OFFSET_MM) * PULSES_PER_TURN * REDUCTION / LEAD_MM))


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_periodic_packet(positions, torques):
    body = bytearray()
    body.append(0xA5)
    body.append(0x55)
    body.append(0x16)        # cmd: sine motion echo (arbitrary choice within periodic)
    body.append(0x00)        # error_code
    for p in positions:
        body += struct.pack("<i", p)
    for t in torques:
        body += struct.pack("<i", t)
    crc = crc16_modbus(bytes(body))
    body.append((crc >> 8) & 0xFF)   # HIGH byte first (matches RwProtocol)
    body.append(crc & 0xFF)
    return bytes(body)


def trajectory(t):
    # XY figure-8: x oscillates at 1 Hz, y at 0.5 Hz
    x = 18.0 * math.sin(2 * math.pi * 0.5 * t)
    y = 12.0 * math.sin(2 * math.pi * 1.0 * t)
    z = HOME_Z + 5.0 * math.sin(2 * math.pi * 0.3 * t)
    roll  = math.radians(3.0 * math.sin(2 * math.pi * 0.4 * t))
    pitch = math.radians(2.0 * math.sin(2 * math.pi * 0.6 * t + 0.5))
    # Default host geometry is near-singular for yaw in FK; keep replay stable.
    # Use asymmetric geometry in the host before reintroducing yaw motion here.
    yaw   = 0.0
    return (x, y, z, roll, pitch, yaw)


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = ("127.0.0.1", 8080)
    print(f"Replaying figure-8 trajectory to {addr[0]}:{addr[1]} at 50 Hz. Ctrl+C to stop.")

    start = time.monotonic()
    period = 1.0 / 50.0
    next_tick = start
    count = 0
    while True:
        t = time.monotonic() - start
        pose = trajectory(t)
        legs = leg_lengths_for_pose(pose)
        positions = [length_to_position(L) for L in legs]
        # Synthetic torques: small triangle wave per leg, just so the chart isn't flat
        torques = [int(50 * math.sin(2 * math.pi * 0.5 * t + i * 0.3)) for i in range(6)]
        pkt = build_periodic_packet(positions, torques)
        sock.sendto(pkt, addr)
        count += 1
        if count % 250 == 0:
            print(f"sent {count} packets ({count/50:.0f} s)")
        next_tick += period
        sleep_for = next_tick - time.monotonic()
        if sleep_for > 0:
            time.sleep(sleep_for)
        else:
            # Falling behind — skip to current time
            next_tick = time.monotonic()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nstopped")
