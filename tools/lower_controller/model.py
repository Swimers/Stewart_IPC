"""Lower Stewart mechanism. Pose = X,Y,Z relative to home (mm), R,P,Y (deg)."""

import math

BASE = [
    (-593.719659, 458.254259, 0),
    (593.719659, 458.254259, 0),
    (693.719659, 285.049178, 0),
    (100, -743.303437, 0),
    (-100, -743.303437, 0),
    (-693.719659, 285.049178, 0),
]
PLATFORM = [
    (-100, 489.897949, 0),
    (100, 489.897949, 0),
    (474.264069, -158.346434, 0),
    (374.264069, -331.551515, 0),
    (-374.264069, -331.551515, 0),
    (-474.264069, -158.346434, 0),
]
ZERO = (0.0,) * 6


def rotation(angles):
    a, b, c = map(math.radians, angles)
    sr, sp, sy = map(math.sin, (a, b, c))
    cr, cp, cy = map(math.cos, (a, b, c))
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


class Geometry:
    def __init__(self, base=BASE, platform=PLATFORM):
        for joints in (base, platform):
            if len(joints) != 6 or any(
                len(v) != 3 or not all(math.isfinite(x) for x in v) for v in joints
            ):
                raise ValueError("每组需 6 个有限的 XYZ 铰点坐标")
        self.base, self.platform = base, platform
        self.home = self.lengths(ZERO)
        # Verify six locally independent degrees of freedom at home.
        solve_linear(self.jacobian(ZERO, self.home), ZERO)

    def lengths(self, pose):
        r = rotation(pose[3:])
        offset = (pose[0], pose[1], 695 + pose[2])
        return [
            math.sqrt(
                sum(
                    (sum(v * w for v, w in zip(row, p)) + d - b[i]) ** 2
                    for i, (row, d) in enumerate(zip(r, offset))
                )
            )
            for b, p in zip(self.base, self.platform)
        ]

    def jacobian(self, pose, lengths):
        cols = []
        for axis in range(6):
            shifted = list(pose)
            shifted[axis] += 1e-4
            cols.append([(a - b) * 1e4 for a, b in zip(self.lengths(shifted), lengths)])
        return list(zip(*cols))

    def pose_for(self, target, seed):
        if min(target) <= 0:
            raise ValueError("目标腿长无效")
        pose = list(seed)
        for _ in range(60):
            lengths = self.lengths(pose)
            residual = [a - b for a, b in zip(target, lengths)]
            if max(map(abs, residual)) < 1e-5:
                return pose
            step = solve_linear(self.jacobian(pose, lengths), residual)
            scale = max(
                1.0, *(abs(x) / limit for x, limit in zip(step, (25, 25, 25, 4, 4, 4)))
            )
            pose = [a + b / scale for a, b in zip(pose, step)]
        raise ValueError("目标腿长正解未收敛")


def solve_linear(matrix, rhs):
    rows = [list(row) + [v] for row, v in zip(matrix, rhs)]
    for i in range(6):
        pivot = max(range(i, 6), key=lambda j: abs(rows[j][i]))
        if abs(rows[pivot][i]) < 1e-8:
            raise ValueError("铰点构型奇异")
        rows[i], rows[pivot] = rows[pivot], rows[i]
        rows[i] = [v / rows[i][i] for v in rows[i]]
        for j in range(6):
            if j != i:
                rows[j] = [v - rows[j][i] * w for v, w in zip(rows[j], rows[i])]
    return [row[-1] for row in rows]


class Motion:
    def __init__(self, geometry):
        self.geometry = geometry
        self.start = 0.0
        self.duration = 1.0
        self.coeffs = [(0.0,) * 6] * 6
        self.wave = None
        self.origin = None
        self.cmd = 0
        self.grating = False

    def state(self, now):
        t = max(0.0, now - self.start)
        u = min(1.0, t / self.duration)
        pos, vel, acc = [], [], []
        for axis, (a, b, c, d, e, f) in enumerate(self.coeffs):
            p = a + u * (b + u * (c + u * (d + u * (e + u * f))))
            v = (
                b + u * (2 * c + u * (3 * d + u * (4 * e + 5 * f * u)))
            ) / self.duration
            g = (2 * c + u * (6 * d + u * (12 * e + 20 * f * u))) / self.duration**2
            if self.wave:
                amp, omega, phase, offset = self.wave[axis]
                phi = phase + omega * t
                p += offset + amp * math.sin(phi)
                v += amp * omega * math.cos(phi)
                g -= amp * omega**2 * math.sin(phi)
            pos.append(p)
            vel.append(v)
            acc.append(g)
        return pos, vel, acc

    def command(self, cmd, data, speed, now):
        pos, vel, acc = self.state(now)
        goal = list(pos)
        wave = None
        origin = None
        if cmd in (0, 0x81):
            if cmd == 0x81:
                if data[0] not in (0, 255):
                    raise ValueError("未知光栅开关值")
                self.grating = bool(data[0])
            return
        if cmd in (0x77, 0x78, 0x79):
            goal = list(ZERO)
            if cmd == 0x79:
                goal[2] = 100.0
        elif cmd == 0x80:
            vel = acc = ZERO
        elif cmd in (0x10, 0x11, 0x12, 0x13, 0x19, 0x21):
            leg_mode = cmd in (0x10, 0x12, 0x19, 0x21)
            values = self.geometry.lengths(pos) if leg_mode else goal
            if cmd in (0x10, 0x11):
                axis = data[0] - 1
                direction = (data[2] or data[3]) if cmd == 0x10 else data[3]
                if axis not in range(6) or direction not in (14, 15):
                    raise ValueError("点动轴号或方向错误")
                values[axis] += (1 if direction == 14 else -1) * data[
                    1 if leg_mode or axis < 3 else 2
                ]
            else:
                for i, x in enumerate(data):
                    values[i] = (
                        self.geometry.home[i] if cmd in (0x19, 0x21) else values[i]
                    ) + x
            if leg_mode:
                goal = self.geometry.pose_for(values, pos)
        elif cmd == 0x20:
            goal = [*data[4:], *data[:4]]
        elif cmd in (0x17, 0x18):
            origin = (self.origin or data) if cmd == 0x17 else None
            goal[2:5] = [x - y for x, y in zip(data, origin or ZERO)]
        elif cmd == 0x16:
            wave = []
            for i in (4, 5, 0, 1, 2, 3):
                amp, period, phase, offset = data[4 * i : 4 * i + 4]
                if amp and period < 0.001:
                    raise ValueError("有效周期必须至少为 1 ms")
                omega = 2 * math.pi / period if amp else 0.0
                wave.append(
                    (amp, omega, math.radians(phase) + omega * data[24], offset)
                )
            # Fade the initial pose/velocity/acceleration mismatch to zero.
            goal = list(ZERO)
            for i, (amp, w, phi, off) in enumerate(wave):
                pos[i] -= off + amp * math.sin(phi)
                vel[i] -= amp * w * math.cos(phi)
                acc[i] += amp * w * w * math.sin(phi)
        else:
            raise ValueError("不支持的指令")
        duration = max(
            0.5,
            *(
                1.875 * abs(x - y) / (s * speed)
                for x, y, s in zip(goal, pos, (40, 40, 40, 8, 8, 8))
            )
        )
        coeffs = []
        for p, v, g, end in zip(pos, vel, acc, goal):
            b, c, delta = v * duration, 0.5 * g * duration**2, end - p
            coeffs.append(
                (
                    p,
                    b,
                    c,
                    10 * delta - 6 * b - 3 * c,
                    -15 * delta + 8 * b + 3 * c,
                    6 * delta - 3 * b - c,
                )
            )
        self.coeffs, self.start, self.duration = coeffs, now, duration
        self.wave, self.origin, self.cmd = wave, origin, cmd
