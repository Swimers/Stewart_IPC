"""Train the host's three-axis attitude model from one script_static CSV."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from aqpso_sofnn import regressor_matrix, train


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MODEL = ROOT / "config/fnn/script_static_attitude_compensation_model.json"
POSE_ORDER = ("x_mm", "y_mm", "z_mm", "roll_deg", "pitch_deg", "yaw_deg")
COMMAND_COLUMNS = ("x_cmd_mm", "y_cmd_mm", "z_cmd_mm", "a_cmd_deg", "b_cmd_deg", "c_cmd_deg")
IMU_COLUMNS = ("imu_roll_deg", "imu_pitch_deg", "imu_yaw_deg")
ATTITUDE_AXES = ("roll", "pitch", "yaw")


def wrap_degrees(angle):
    return (angle + 180.0) % 360.0 - 180.0


def parse_number(row, column, *, allow_blank=False):
    text = row[column]
    if text is None:
        raise ValueError(f"truncated row at {column}")
    if allow_blank and not text.strip():
        return np.nan
    try:
        value = float(text)
    except ValueError as exc:
        raise ValueError(f"invalid number in {column}") from exc
    if not np.isfinite(value):
        raise ValueError(f"non-finite value in {column}")
    return value


def read_session(path):
    required = {"index", *COMMAND_COLUMNS, *POSE_ORDER, *IMU_COLUMNS}
    indices, commands, fk_poses, imu_angles = [], [], [], []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        header = reader.fieldnames or []
        missing = required.difference(header)
        if missing or len(header) != len(set(header)):
            raise ValueError(f"{path.name}: duplicate headers or missing columns {sorted(missing)}")
        for row in reader:
            try:
                if None in row or None in row.values():
                    raise ValueError("row width does not match the header")
                indices.append(int(row["index"]))
                commands.append([parse_number(row, column) for column in COMMAND_COLUMNS])
                fk_poses.append([parse_number(row, column) for column in POSE_ORDER])
                imu_angles.append([parse_number(row, column, allow_blank=True) for column in IMU_COLUMNS])
            except ValueError as exc:
                raise ValueError(f"{path.name}:{reader.line_num}: {exc}") from exc
    if not commands or any(np.diff(indices) <= 0):
        raise ValueError(f"{path.name}: expected nonempty observations with increasing point indices")

    commands = np.array(commands)
    fk_angles = np.array(fk_poses)[:, 3:]
    reference = np.array(imu_angles)
    measured = np.isfinite(reference)
    imu_minus_fk = wrap_degrees(reference - fk_angles)
    indices = np.array(indices)
    for axis in range(3):
        known = measured[:, axis]
        missing = ~known
        if not missing.any():
            continue
        if known.sum() < 2 or not known[0] or not known[-1]:
            raise ValueError(f"{path.name}: missing {IMU_COLUMNS[axis]} without bracketing IMU samples")
        # Only interpolate gaps in the same run. The table has point indices, not raw timestamps.
        offset = np.unwrap(np.deg2rad(imu_minus_fk[known, axis]))
        correction = np.rad2deg(np.interp(indices[missing], indices[known], offset))
        reference[missing, axis] = wrap_degrees(fk_angles[missing, axis] + correction)

    summary = {
        "file": path.name,
        "rows": len(commands),
        "interpolatedRows": int((~measured.all(axis=1)).sum()),
        "fkToImuRmseDeg": {
            name: float(np.sqrt(np.mean(imu_minus_fk[measured[:, axis], axis] ** 2)))
            for axis, name in enumerate(ATTITUDE_AXES)
        },
    }
    return commands, reference, measured.all(axis=1), summary


def distinct_observations(commands, references):
    # Re-exported IMU measurements give the same supervision even when the FK differs.
    _, indices = np.unique(np.column_stack((commands, references)), axis=0, return_index=True)
    return np.sort(indices)


def held_out_commands(commands, seed):
    poses, groups = np.unique(commands, axis=0, return_inverse=True)
    if len(poses) < 3:
        raise ValueError("need at least three distinct measured command poses for holdout evaluation")
    # Keep the training extrema on every axis so evaluation tests interpolation.
    reserved = np.unique(np.concatenate((poses.argmin(axis=0), poses.argmax(axis=0))))
    candidates = np.setdiff1d(np.arange(len(poses)), reserved)
    if not len(candidates):
        raise ValueError("no command group can be held out while retaining training extrema")
    size = min(len(candidates), max(1, round(0.2 * len(poses))))
    return np.isin(groups, np.random.default_rng(seed).choice(candidates, size, replace=False))


def fit_scaler(values):
    minimum = values.min(axis=0)
    span = values.max(axis=0) - minimum
    constant = span == 0.0
    return minimum, np.where(constant, 1.0, span), constant


def normalize(values, scaler):
    minimum, span, constant = scaler
    return np.where(constant, 0.0, np.clip((values - minimum) / span, 0.0, 1.0))


def scaler_document(scaler):
    minimum, span, constant = scaler
    return {"minimum": minimum.tolist(), "range": span.tolist(), "constantMask": constant.tolist()}


def fit(commands, residuals, seed, iterations):
    input_scaler = fit_scaler(commands)
    output_scaler = fit_scaler(residuals)
    params = train(normalize(commands, input_scaler), normalize(residuals, output_scaler),
                   seed=seed, iterations=iterations)
    return params, input_scaler, output_scaler


def predict(model, commands):
    (center, width, weights), input_scaler, (minimum, span, _) = model
    phi = regressor_matrix(normalize(commands, input_scaler), center, width)
    return wrap_degrees((phi @ weights) * span + minimum)


def export_model(model, commands, report):
    (center, width, weights), input_scaler, output_scaler = model
    minimum, span, constant = output_scaler
    predictions = predict(model, commands)
    index = np.linalg.norm(predictions, axis=1).argmax()
    return {
        "schemaVersion": 1,
        "modelName": "AQPSO-SOFNN 脚本静态点姿态补偿（IMU参考）",
        "modelType": "AQPSO-SOFNN",
        "inputOrder": POSE_ORDER,
        "outputOrder": POSE_ORDER,
        "residualDefinition": "imu_reference_attitude_minus_sent_command_attitude; xyz_residual_is_zero",
        "compensationOperation": "command_minus_predicted_residual",
        "angularWrap": "[-180,180)",
        "inputDimension": 6,
        "outputDimension": 6,
        "ruleCount": center.shape[1],
        "normalized": True,
        "clipNormalizedInput": True,
        "center": center.tolist(),
        "width": width.tolist(),
        "weights": np.vstack([np.zeros((3, weights.shape[0])), weights.T]).tolist(),
        "inputScaler": scaler_document(input_scaler),
        "outputScaler": scaler_document((np.r_[np.zeros(3), minimum], np.r_[np.ones(3), span],
                                         np.r_[np.ones(3, dtype=bool), constant])),
        "selfTest": {
            "command": commands[index].tolist(),
            "expectedResidual": [0.0, 0.0, 0.0, *predictions[index].tolist()],
            "absoluteTolerance": 1e-9,
        },
        "training": report,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, metavar="FILE.csv",
                        help="path to one script_static CSV file")
    parser.add_argument("--output", type=Path, default=DEFAULT_MODEL, help="path for the host model JSON")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--iterations", type=int, default=80)
    args = parser.parse_args()
    if args.iterations < 1 or args.seed < 0:
        parser.error("iterations must be positive and seed nonnegative")
    if args.input.suffix.lower() != ".csv" or not args.input.is_file():
        parser.error(f"--input must point to an existing CSV file: {args.input}")

    try:
        commands, references, measured, session = read_session(args.input)
        residuals = wrap_degrees(references - commands[:, 3:])

        # Interpolated labels are reserved for the final fit so held-out measured labels
        # cannot leak via interpolation. Split repeated commands as one group.
        measured_indices = np.flatnonzero(measured)
        measured_indices = measured_indices[distinct_observations(commands[measured], references[measured])]
        holdout = held_out_commands(commands[measured_indices], args.seed)
        fit_rows, test_rows = measured_indices[~holdout], measured_indices[holdout]
        print(f"Evaluating {len(fit_rows)} fit and {len(test_rows)} held-out observations", flush=True)
        fitted = fit(commands[fit_rows], residuals[fit_rows], args.seed, args.iterations)
        prediction_errors = wrap_degrees(residuals[test_rows] - predict(fitted, commands[test_rows]))
        rmse = np.sqrt(np.mean(np.stack((residuals[test_rows], prediction_errors)) ** 2, axis=1))

        final_rows = distinct_observations(commands, references)
        print(f"Refitting on {len(final_rows)} distinct observations from {len(commands)} rows", flush=True)
        model = fit(commands[final_rows], residuals[final_rows], args.seed, args.iterations)
        report = {
            "sessions": [session],
            "inputRows": len(commands),
            "distinctLabeledObservations": len(final_rows),
            "distinctPoses": len(np.unique(commands, axis=0)),
            "seed": args.seed,
            "iterations": args.iterations,
            "holdout": {
                "method": "group_by_sent_pose_keep_extrema_in_fit_measured_only",
                "fitRows": len(fit_rows),
                "testRows": len(test_rows),
                "testPoses": len(np.unique(commands[test_rows], axis=0)),
                "rmseDeg": {
                    axis: {"uncompensated": float(base), "predictedResidualRemoved": float(after)}
                    for axis, base, after in zip(ATTITUDE_AXES, *rmse)
                },
            },
        }
        document = export_model(model, commands[final_rows], report)
        encoded = json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(encoded, encoding="utf-8")
        print(json.dumps(report, ensure_ascii=False, indent=2))
        print(f"Exported {document['ruleCount']} rules to {args.output}")
    except (ValueError, OSError, np.linalg.LinAlgError) as exc:
        parser.exit(1, f"Training failed: {exc}\n")


if __name__ == "__main__":
    main()
