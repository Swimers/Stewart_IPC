import contextlib
import csv
import io
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

import calibrate as cal


class CalibrationTest(unittest.TestCase):
    def setUp(self):
        self.directory = TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.plan = cal.read_json(cal.DEFAULT_PLAN)
        self.mount = cal.rotation_zyx([7, -11, -33])
        self.navigation = cal.rotation_zyx([4, -3, 26])

    def make_csv(self, name, points, navigation, *, inverse=False):
        result = self.root / name
        header = ["index", *cal.CMD_FIELDS, "speed", *cal.ATTITUDE_FIELDS, *cal.IMU_FIELDS]
        commands = np.array([[p[key] for key in cal.PLAN_AXES] for p in points])
        imu = navigation @ cal.rotation_zyx(commands[:, 3:]) @ self.mount
        angles = cal.euler_zyx(cal.transpose(imu) if inverse else imu)
        with result.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(header)
            for index, (cmd, point, rpy) in enumerate(zip(commands, points, angles), 1):
                # Deliberately unrelated FK values must survive and must not affect the computation.
                writer.writerow([index, *cmd, point["speed"], 80, -50, 120, *rpy])
        return result

    def test_fit_and_apply_with_new_navigation_reference(self):
        for inverse, direction in enumerate(cal.DIRECTIONS):
            with self.subTest(direction=direction), contextlib.redirect_stdout(io.StringIO()):
                samples = self.make_csv(f"fit{inverse}.csv", self.plan["points"], self.navigation, inverse=inverse)
                model = self.root / f"mount{inverse}.json"
                cal.fit(SimpleNamespace(plan=cal.DEFAULT_PLAN, samples=samples, output=model, imu_direction=direction))
                report = cal.read_json(model)
                np.testing.assert_allclose(report["R_platform_from_imu"], self.mount, atol=1e-12)
                self.assertEqual(report["validation"]["points"], 4)
                self.assertLess(report["validation"]["rotationRmseDeg"], 1e-10)

                new_navigation = cal.rotation_zyx([-5, 9, -18])
                for use_commands in (False, True):
                    points = self.plan["points"][1:7] if use_commands else self.plan["points"][:7]
                    source = self.make_csv("historic.csv", points, new_navigation, inverse=inverse)
                    output = self.root / f"aligned{inverse}_{use_commands}.csv"
                    args = SimpleNamespace(input=source, output=output, calibration=model,
                                           reference_csv=None, fit_command_reference=use_commands)
                    if use_commands:
                        args.fit_command_reference = False
                        with self.assertRaisesRegex(ValueError, "no zero command"):
                            cal.apply(args)
                        args.fit_command_reference = True
                    cal.apply(args)
                    with output.open(encoding="utf-8-sig", newline="") as stream:
                        converted = list(csv.DictReader(stream))
                    _, raw = cal.read_static_csv(source)
                    np.testing.assert_allclose(cal.values(converted, cal.IMU_FIELDS),
                                               cal.values(raw, cal.CMD_FIELDS[3:]), atol=1e-8)
                    self.assertEqual(cal.values(converted, cal.RAW_FIELDS).tolist(),
                                     cal.values(raw, cal.IMU_FIELDS).tolist())
                    self.assertEqual(converted[0]["roll_deg"], "80")
                    with self.assertRaises(FileExistsError):
                        cal.apply(args)

    def test_rejects_wrong_script_and_single_axis(self):
        points = self.plan["points"][:]
        points[3] = {**points[3], "c": 1.5}
        _, rows = cal.read_static_csv(self.make_csv("wrong.csv", points, self.navigation))
        with self.assertRaisesRegex(ValueError, "point 4"):
            cal.plan_roles(self.plan, rows)
        rotations = cal.rotation_zyx([[0, 0, angle] for angle in [0, 2, 4, -2, -4]])
        with self.assertRaisesRegex(ValueError, "unobservable"):
            cal.fit_mount(rotations, self.navigation @ rotations @ self.mount)


if __name__ == "__main__":
    unittest.main()
