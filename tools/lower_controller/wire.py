"""RWCONTROL datagrams and serial packets consumed by ImuSerialClient."""

import math
import random
import struct

from model import rotation

LOWER = ("192.168.31.88", 8080)
BASIC = (0, 0x10, 0x11, 0x77, 0x78, 0x79, 0x80, 0x81)


def frame(body):
    crc = 0xFFFF
    for b in body:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return body + struct.pack(">H", crc)


def decode(packet):
    if len(packet) < 4 or packet[0] != 0xA5 or frame(packet[:-2]) != packet:
        raise ValueError("帧头、长度或 CRC 错误")
    cmd = packet[1]
    fmt = {
        0x12: ">6h",
        0x13: ">6h",
        0x16: "<25f",
        0x17: "<3fB",
        0x18: "<3fB",
        0x19: "<3fB",
        0x20: "<6fB",
        0x21: "<6fB",
    }.get(cmd, "4B" if cmd in BASIC else "")
    if not fmt or len(packet) != 4 + struct.calcsize(fmt):
        raise ValueError("未知指令或长度不符")
    data = struct.unpack(fmt, packet[2:-2])
    speed = 1
    if fmt.endswith("fB"):
        data, speed = data[:-1], data[-1]
    if speed < 1 or not all(math.isfinite(x) for x in data):
        raise ValueError("速度或数值无效")
    return cmd, data, speed


def ack(cmd):
    return frame(bytes((0xA5, 0x55, cmd, 0, 0, 0)))


def feedback(cmd, lengths, home):
    counts = [0] * 6
    for leg, motor in enumerate((3, 4, 5, 0, 1, 2)):
        counts[motor] = 3_000_000 + round((lengths[leg] - home[leg]) * 262144 / 10)
    return frame(struct.pack("<4B6i6i", 0xA5, 0x55, cmd, 0, *counts, *([0] * 6)))


def quant(values, scale):
    return [max(-32768, min(32767, round(x * scale))) for x in values]


def ano(kind, payload):
    body = bytes((0xAA, 0xFF, kind, len(payload))) + payload
    s = sc = 0
    for b in body:
        s = (s + b) & 255
        sc = (sc + s) & 255
    return body + bytes((s, sc))


def imu_frame(protocol, state, sigma, rng=random):
    pose, velocity, acceleration = state
    angles = pose[3:]
    rot = rotation(angles)
    # Specific force R^T (a-g), at the platform origin, expressed in g.
    world = [x / 9806.65 for x in acceleration[:3]]
    world[2] += 1
    acc = [sum(col[j] * world[j] for j in range(3)) for col in zip(*rot)]
    r, p = map(math.radians, angles[:2])
    dr, dp, dy = velocity[3:]
    gyro = (
        dr - dy * math.sin(p),
        dp * math.cos(r) + dy * math.sin(r) * math.cos(p),
        -dp * math.sin(r) + dy * math.cos(r) * math.cos(p),
    )
    measured = [(x + rng.gauss(0, sigma) + 180) % 360 - 180 for x in angles]
    if protocol == "HWT6033":
        # Axis-tagged int32 millidegrees, as decoded by parseHwtFrame.
        return (
            struct.pack("<BB3h", 0x55, 0x51, *quant(acc, 2048))
            + struct.pack("<BB3h", 0x55, 0x52, *quant(gyro, 32768 / 2000))
            + b"".join(
                struct.pack("<BBHi", 0x55, 0x53, i + 1, round(x * 1000))
                for i, x in enumerate(measured)
            )
        )
    cr, cp, cy = [math.cos(math.radians(x) / 2) for x in measured]
    sr, sp, sy = [math.sin(math.radians(x) / 2) for x in measured]
    quat = (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )
    return ano(0xF1, struct.pack("<6h", *quant(acc, 8192), *quant(gyro, 32.8))) + ano(
        4, struct.pack("<4hB", *quant(quat, 10000), 0)
    )
