"""Fit an IMU mount rotation and align static-script CSVs to Stewart commands."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PLAN = ROOT / "config/motion/motion_script_imu_mount_calibration.json"
PLAN_AXES = ("x", "y", "z", "a", "b", "c")
CMD_FIELDS = ("x_cmd_mm", "y_cmd_mm", "z_cmd_mm", "a_cmd_deg", "b_cmd_deg", "c_cmd_deg")
ATTITUDE_FIELDS = ("roll_deg", "pitch_deg", "yaw_deg")
IMU_FIELDS = tuple(f"imu_{axis}" for axis in ATTITUDE_FIELDS)
RAW_FIELDS = tuple(f"imu_raw_{axis}" for axis in ATTITUDE_FIELDS)
DIRECTIONS = ("imu-to-navigation", "navigation-to-imu")


def rotation_zyx(rpy_deg):
    roll, pitch, yaw = np.deg2rad(rpy_deg).T
    sr, sp, sy = np.sin((roll, pitch, yaw))
    cr, cp, cy = np.cos((roll, pitch, yaw))
    entries = (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
               sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
               -sp, cp * sr, cp * cr)
    return np.stack(entries, axis=-1).reshape((*np.shape(roll), 3, 3))


def transpose(rotations):
    return rotations.swapaxes(-1, -2)


def euler_zyx(rotations):
    r = rotations
    horizontal = np.hypot(r[..., 0, 0], r[..., 1, 0])
    away_from_gimbal_lock = horizontal > 1e-10
    roll = np.where(away_from_gimbal_lock, np.arctan2(r[..., 2, 1], r[..., 2, 2]), 0.0)
    pitch = np.arctan2(-r[..., 2, 0], horizontal)
    yaw = np.where(away_from_gimbal_lock, np.arctan2(r[..., 1, 0], r[..., 0, 0]),
                   np.arctan2(-r[..., 0, 1], r[..., 1, 1]))
    return np.rad2deg(np.stack((roll, pitch, yaw), axis=-1))


def skew_vector(r):
    return np.stack((r[..., 2, 1] - r[..., 1, 2], r[..., 0, 2] - r[..., 2, 0],
                     r[..., 1, 0] - r[..., 0, 1]), axis=-1) / 2


def rotation_angle(r):
    sine = np.linalg.norm(skew_vector(r), axis=-1)
    cosine = np.clip((np.trace(r, axis1=-2, axis2=-1) - 1) / 2, -1, 1)
    return np.arctan2(sine, cosine)


def rotation_vectors(r):
    angle = rotation_angle(r)
    if np.any(angle > np.pi - 1e-5):
        raise ValueError("relative calibration angle near 180 degrees; check data and orientation convention")
    return skew_vector(r) / np.sinc(angle[..., None] / np.pi)


def project_rotation(matrix):
    u, singular, vt = np.linalg.svd(matrix)
    correction = np.diag([1, 1, np.linalg.det(u @ vt)])
    return u @ correction @ vt, singular


def read_static_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        header = reader.fieldnames or []
        required = {"index", *CMD_FIELDS, *IMU_FIELDS}
        missing = required.difference(header)
        if missing or len(set(header)) != len(header):
            raise ValueError(f"{path.name}: missing columns {sorted(missing)} or duplicate headers")
        if set(RAW_FIELDS).intersection(header):
            raise ValueError(f"{path.name}: already contains calibrated IMU data; use the original CSV")
        rows = []
        for row in reader:
            try:
                if None in row or None in row.values():
                    raise ValueError("row width differs from header")
                if int(row["index"]) < 1:
                    raise ValueError("index must be positive")
                numeric = [float(row[key]) for key in (*CMD_FIELDS, *IMU_FIELDS)]
                if not np.isfinite(numeric).all():
                    raise ValueError("pose has non-finite values")
            except ValueError as error:
                raise ValueError(f"{path.name}:{reader.line_num}: {error}") from error
            rows.append(row)
    if not rows:
        raise ValueError(f"{path.name}: no samples")
    return header, rows


def values(rows, fields):
    return np.array([[float(row[key]) for key in fields] for row in rows])


def imu_rotations(rows, direction):
    rotations = rotation_zyx(values(rows, IMU_FIELDS))
    return rotations if direction == DIRECTIONS[0] else transpose(rotations)


def read_json(path):
    with path.open(encoding="utf-8-sig") as stream:
        document = json.load(stream)
    if not isinstance(document, dict):
        raise ValueError(f"{path.name}: expected a JSON object")
    return document


def plan_roles(plan, rows):
    points = plan.get("points")
    if plan.get("calibrationVersion") != 1 or not isinstance(points, list) or "repeatabilityRounds" in plan:
        raise ValueError("expected a version 1 IMU mount calibration plan without repeatability rounds")
    if len(points) != len(rows) or [int(row["index"]) for row in rows] != list(range(1, len(points) + 1)):
        raise ValueError(f"expected exactly {len(points)} calibration rows in plan order with consecutive indices")
    roles = []
    for index, (point, row) in enumerate(zip(points, rows), 1):
        if not isinstance(point, dict):
            raise ValueError(f"plan point {index} is not an object")
        role = point.get("role")
        if role not in ("anchor", "fit", "validation", "zero_check"):
            raise ValueError(f"plan point {index}: unknown role {role!r}")
        target = np.array([point[key] for key in PLAN_AXES], dtype=float)
        command = [float(row[key]) for key in CMD_FIELDS]
        if not np.allclose(target, command, rtol=0, atol=1e-6) or int(row["speed"]) != point["speed"]:
            raise ValueError(f"point {index}: sent command or speed differs from plan; turn off compensation and check the recording")
        if role in ("anchor", "zero_check") and np.any(target != 0):
            raise ValueError(f"plan point {index}: zero reference must command six zero values")
        roles.append(role)
    if roles.count("anchor") != 1 or roles.count("fit") < 3 or "validation" not in roles:
        raise ValueError("plan needs one anchor, at least three fit points, and held-out validation points")
    return np.array(roles)


def fit_mount(command, imu):
    # A = C_i^T C_j, B = S_i^T S_j, A X = X B. Fit their rotation vectors.
    i, j = np.triu_indices(len(command), k=1)
    a = rotation_vectors(transpose(command[i]) @ command[j])
    b = rotation_vectors(transpose(imu[i]) @ imu[j])
    x, singular = project_rotation(a.T @ b)
    if singular[0] <= 0 or singular[1] <= 1e-3 * singular[0]:
        raise ValueError("mount rotation is unobservable; collect motions about at least two distinct axes")
    return x, singular, float(np.rad2deg(np.sqrt(np.mean((np.linalg.norm(a, axis=1) - np.linalg.norm(b, axis=1))**2))))


def metrics(command, estimate):
    angle = np.rad2deg(rotation_angle(transpose(command) @ estimate))
    per_axis = (euler_zyx(estimate) - euler_zyx(command) + 180) % 360 - 180
    return {
        "points": len(command),
        "rotationRmseDeg": float(np.sqrt(np.mean(angle**2))),
        "maxRotationErrorDeg": float(np.max(angle)),
        "rpyRmseDeg": np.sqrt(np.mean(per_axis**2, axis=0)).tolist(),
    }


def fit(args):
    plan = read_json(args.plan)
    header, rows = read_static_csv(args.samples)
    if "a_target_deg" in header:
        raise ValueError("calibration samples must be collected with compensation disabled")
    roles = plan_roles(plan, rows)
    command = rotation_zyx(values(rows, CMD_FIELDS[3:]))
    imu = imu_rotations(rows, args.imu_direction)
    anchor = int(np.flatnonzero(roles == "anchor")[0])
    fit_rows = roles == "fit"
    solve_rows = fit_rows | (roles == "anchor")
    mount, singular, norm_gap = fit_mount(command[solve_rows], imu[solve_rows])
    base_from_navigation = command[anchor] @ mount @ imu[anchor].T
    converted = base_from_navigation @ imu @ mount.T
    zero = np.flatnonzero(roles == "zero_check")
    report = {
        "schemaVersion": 1,
        "modelType": "stewart-imu-mount",
        "reference": "sent_stewart_command_zyx",
        "imuEulerConvention": "Rz(yaw) Ry(pitch) Rx(roll), degrees",
        "imuDirection": args.imu_direction,
        "R_platform_from_imu": mount.tolist(),
        "mountRpyDeg": euler_zyx(mount).tolist(),
        "fitSingularValues": singular.tolist(),
        "relativeAngleMismatchRmseDeg": norm_gap,
        "sourcePlan": args.plan.name,
        "sourceSamples": args.samples.name,
        "anchorIndex": int(rows[anchor]["index"]),
        "fit": metrics(command[fit_rows], converted[fit_rows]),
        "validation": metrics(command[roles == "validation"], converted[roles == "validation"]),
        "zeroChecks": [
            {"index": int(rows[i]["index"]),
             "imuChangeDeg": float(np.rad2deg(rotation_angle(imu[anchor].T @ imu[i]))),
             "alignedErrorDeg": float(np.rad2deg(rotation_angle(command[i].T @ converted[i])))}
            for i in zero
        ],
    }
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Saved mount calibration: {args.output}")


def read_mount(path):
    document = read_json(path)
    matrix = np.asarray(document.get("R_platform_from_imu"), dtype=float)
    direction = document.get("imuDirection")
    if (document.get("schemaVersion") != 1 or document.get("modelType") != "stewart-imu-mount"
            or document.get("reference") != "sent_stewart_command_zyx"
            or direction not in DIRECTIONS or matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or not np.allclose(matrix.T @ matrix, np.eye(3), rtol=0, atol=1e-8)
            or abs(np.linalg.det(matrix) - 1) > 1e-8):
        raise ValueError("invalid mount calibration or rotation matrix")
    return matrix, direction


def zero_reference(rows, direction, mount):
    for row in rows:
        if all(float(row[key]) == 0 for key in CMD_FIELDS):
            imu = imu_rotations([row], direction)[0]
            return mount @ imu.T, int(row["index"])
    raise ValueError("no zero command with a paired IMU record; supply --reference-csv from the same IMU session, or explicitly use --fit-command-reference")


def apply(args):
    mount, direction = read_mount(args.calibration)
    header, rows = read_static_csv(args.input)
    command = rotation_zyx(values(rows, CMD_FIELDS[3:]))
    imu = imu_rotations(rows, direction)
    if args.fit_command_reference:
        # Retain the calibrated mount. Only recover the batch's constant navigation offset.
        base_from_navigation, _ = project_rotation((command @ mount @ transpose(imu)).mean(axis=0))
        print("Reference: command fit on this batch; this absorbs part of the tracking bias and is not an independent validation.")
    else:
        reference_rows = rows if args.reference_csv is None else read_static_csv(args.reference_csv)[1]
        base_from_navigation, index = zero_reference(reference_rows, direction, mount)
        source = args.reference_csv or args.input
        print(f"Reference: {source.name}, zero pose index {index}")
    estimate = base_from_navigation @ imu @ mount.T
    for row, angles in zip(rows, euler_zyx(estimate)):
        for field, raw_field, angle in zip(IMU_FIELDS, RAW_FIELDS, angles):
            row[raw_field] = row[field]
            row[field] = f"{angle:.9f}"
    with args.output.open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, [*header, *RAW_FIELDS])
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(metrics(command, estimate), indent=2))
    print(f"Saved {len(rows)} converted rows: {args.output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    fit_parser = commands.add_parser("fit", help="fit installation rotation from a calibration collection")
    fit_parser.add_argument("--plan", type=Path, default=DEFAULT_PLAN, help="the exact collection script loaded on the host")
    fit_parser.add_argument("--samples", type=Path, required=True, help="CSV captured during the calibration plan")
    fit_parser.add_argument("--imu-direction", choices=DIRECTIONS, default=DIRECTIONS[0])
    fit_parser.add_argument("--output", type=Path, required=True, help="new calibration JSON")
    fit_parser.set_defaults(run=fit)

    apply_parser = commands.add_parser("apply", help="convert an existing script_static CSV for training")
    apply_parser.add_argument("--calibration", type=Path, required=True)
    apply_parser.add_argument("--input", type=Path, required=True)
    apply_parser.add_argument("--output", type=Path, required=True, help="new CSV with aligned IMU columns")
    reference = apply_parser.add_mutually_exclusive_group()
    reference.add_argument("--reference-csv", type=Path, help="paired zero-pose CSV from the same IMU navigation session")
    reference.add_argument("--fit-command-reference", action="store_true",
                           help="recover the navigation reference using this batch's commanded angles")
    apply_parser.set_defaults(run=apply)
    args = parser.parse_args()
    try:
        args.run(args)
    except (OSError, ValueError, KeyError, TypeError, np.linalg.LinAlgError) as error:
        parser.exit(1, f"Calibration failed: {error}\n")


if __name__ == "__main__":
    main()
