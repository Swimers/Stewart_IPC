import math
import queue
import socket
import struct
import threading
import time
import unittest
from unittest.mock import patch

import simulator
from model import Geometry, Motion, ZERO
from wire import ack, decode, feedback, frame, imu_frame


class ControllerTest(unittest.TestCase):
    def test_protocol_and_motion(self):
        geometry = Geometry()
        motion = Motion(geometry)
        cases = [
            (0, "4B", [0] * 4),
            (0x10, "4B", [1, 1, 14, 0]),
            (0x11, "4B", [4, 0, 1, 15]),
            (0x12, ">6h", [1, -1, 0, 0, 0, 0]),
            (0x13, ">6h", [0, 0, 1, 2, 0, 0]),
            (0x17, "<3fB", [4, 1, 2, 1]),
            (0x18, "<3fB", [4, 1, 2, 1]),
            (0x19, "<3fB", [1, 2, 3, 1]),
            (0x21, "<6fB", [1, 2, 3, 4, 5, 6, 1]),
            (0x20, "<6fB", [3, 1, 2, 0, 4, 5, 1]),
            (0x16, "<25f", [1, 3, 0, 0] * 6 + [0]),
        ]
        cases.extend((cmd, "4B", [0] * 4) for cmd in (0x77, 0x78, 0x79, 0x80, 0x81))
        for i, (cmd, fmt, values) in enumerate(cases):
            now = i * 10.0
            before = motion.state(now)[0]
            packet = frame(bytes((0xA5, cmd)) + struct.pack(fmt, *values))
            motion.command(*decode(packet), now)
            for a, b in zip(before, motion.state(now)[0]):
                self.assertAlmostEqual(a, b, places=7)
            end = motion.state(now + 9)[0]
            if cmd == 0x21:
                for a, b, ref in zip(geometry.lengths(end), geometry.home, values):
                    self.assertAlmostEqual(a - b, ref, places=4)
            if cmd == 0x20:
                for actual, wanted in zip(end, (4, 5, 3, 1, 2, 0)):
                    self.assertAlmostEqual(actual, wanted)
            if cmd == 0x16:
                self.assertAlmostEqual(
                    motion.state(now + 8)[0][0], math.sin(2 * math.pi * 8 / 3)
                )
        self.assertEqual(
            frame(bytes.fromhex("A5 80 00 00 00 00")).hex(), "a580000000003019"
        )

    def test_imu_wire(self):
        static = ([0, 0, 0, 30, 0, 0], ZERO, ZERO)
        hwt = imu_frame("HWT6033", static, 0)
        self.assertEqual(len(hwt), 40)
        self.assertEqual(struct.unpack_from("<hhh", hwt, 2), (0, 1024, 1774))
        self.assertEqual(struct.unpack_from("<BBHi", hwt, 16), (0x55, 0x53, 1, 30000))
        ano = imu_frame("ANO DT", static, 0)
        for packet in (ano[:18], ano[18:]):
            self.assertEqual(packet[-2], sum(packet[:-2]) % 256)
            self.assertEqual(
                packet[-1],
                sum(sum(packet[:k]) for k in range(1, len(packet) - 1)) % 256,
            )
        w, x, y, z = struct.unpack_from("<4h", ano, 22)
        self.assertAlmostEqual(math.degrees(2 * math.atan2(x, w)), 30, delta=0.015)
        self.assertEqual((y, z), (0, 0))

    def test_retarget_and_stop(self):
        motion = Motion(Geometry())
        motion.command(0x20, (10, 2, 0, 0, 0, 0), 1, 0)
        before = motion.state(0.25)
        self.assertGreater(before[1][2], 0)
        motion.command(0x20, (5, -1, 2, 0, 0, 0), 1, 0.25)
        for a, b in zip(before, motion.state(0.25)):
            for x, y in zip(a, b):
                self.assertAlmostEqual(x, y)
        position = motion.state(0.4)[0]
        motion.command(0x80, (), 1, 0.4)
        self.assertEqual(motion.state(5), (position, list(ZERO), list(ZERO)))

    def test_udp_loop(self):
        geometry = Geometry()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as host:
            host.bind(("127.0.0.1", 0))
            host.settimeout(2)
            events = queue.Queue()
            stop = threading.Event()
            with patch.object(simulator, "LOWER", ("127.0.0.1", 0)):
                worker = threading.Thread(
                    target=simulator.run,
                    args=(
                        geometry,
                        host.getsockname(),
                        500,
                        50,
                        [],
                        0,
                        stop,
                        events.put,
                    ),
                )
                worker.start()
                try:
                    initial, peer = host.recvfrom(128)
                    self.assertEqual(initial, feedback(0, geometry.home, geometry.home))
                    host.sendto(bytes.fromhex("a580000000000000"), peer)
                    host.sendto(
                        frame(
                            bytes((165, 32)) + struct.pack("<6fB", 2, 1, 0, 0, 0, 0, 1)
                        ),
                        peer,
                    )
                    expected = feedback(
                        32, geometry.lengths([0, 0, 2, 1, 0, 0]), geometry.home
                    )
                    intermediate = received_ack = False
                    deadline = time.monotonic() + 2
                    while time.monotonic() < deadline:
                        data, sender = host.recvfrom(128)
                        self.assertEqual(peer, sender)
                        self.assertEqual(frame(data[:-2]), data)
                        if len(data) == 8:
                            self.assertEqual(data, ack(32))
                            received_ack = True
                        elif data == expected:
                            break
                        elif data[2] == 32 and data[4:28] != initial[4:28]:
                            intermediate = True
                    else:
                        self.fail("target not reached")
                    self.assertTrue(intermediate and received_ack)
                finally:
                    stop.set()
                    worker.join(2)
                    self.assertFalse(worker.is_alive())


if __name__ == "__main__":
    unittest.main()
