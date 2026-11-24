"""Export the AQPSO-SOFNN MATLAB v7.3 model to the host application's JSON format.

This is an offline deployment helper only.  The C++ application does not depend
on Python, h5py, MATLAB, or the training code at runtime.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import h5py
import numpy as np


POSE_ORDER = ["x_mm", "y_mm", "z_mm", "roll_deg", "pitch_deg", "yaw_deg"]


def matlab_array(group: h5py.Group, name: str) -> np.ndarray:
    """Read a MATLAB v7.3 numeric array in MATLAB's visible dimension order."""
    return np.asarray(group[name]).T


def vector(group: h5py.Group, name: str) -> list[float]:
    return matlab_array(group, name).reshape(-1).astype(float).tolist()


def matrix(group: h5py.Group, name: str) -> list[list[float]]:
    return matlab_array(group, name).astype(float).tolist()


def validation_rows(csv_path: Path) -> list[dict[str, str]]:
    with csv_path.open("r", encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def first_validation_sample(rows: list[dict[str, str]]) -> dict[str, list[float]]:
    row = rows[0]
    command = [float(row[name]) for name in (
        "target_x_mm", "target_y_mm", "target_z_mm",
        "target_roll_deg", "target_pitch_deg", "target_yaw_deg",
    )]
    residual = [float(row[name]) for name in (
        "predicted_residual_x_mm", "predicted_residual_y_mm",
        "predicted_residual_z_mm", "predicted_residual_roll_deg",
        "predicted_residual_pitch_deg", "predicted_residual_yaw_deg",
    )]
    return {
        "command": command,
        "expectedResidual": residual,
        "absoluteTolerance": 1.0e-9,
    }


def predict(document: dict, command: list[float]) -> np.ndarray:
    value = np.asarray(command, dtype=float)
    input_scaler = document["inputScaler"]
    if document["normalized"]:
        scaled = (value - input_scaler["minimum"]) / input_scaler["range"]
        scaled[np.asarray(input_scaler["constantMask"], dtype=bool)] = 0.0
    else:
        scaled = value

    center = np.asarray(document["center"], dtype=float)
    width = np.asarray(document["width"], dtype=float)
    activation = np.exp(-np.sum(((scaled[:, None] - center) / width) ** 2, axis=0))
    activation /= max(float(np.sum(activation)), np.finfo(float).tiny)
    regressor = np.concatenate([activation] + [scaled[index] * activation for index in range(6)])
    prediction = np.asarray(document["weights"], dtype=float) @ regressor
    if document["normalized"]:
        output_scaler = document["outputScaler"]
        prediction = prediction * output_scaler["range"] + output_scaler["minimum"]
    prediction[3:6] = (prediction[3:6] + 180.0) % 360.0 - 180.0
    return prediction


def validate_conversion(document: dict, rows: list[dict[str, str]]) -> float:
    maximum_error = 0.0
    for row in rows:
        command = [float(row[name]) for name in (
            "target_x_mm", "target_y_mm", "target_z_mm",
            "target_roll_deg", "target_pitch_deg", "target_yaw_deg",
        )]
        expected = np.asarray([float(row[name]) for name in (
            "predicted_residual_x_mm", "predicted_residual_y_mm",
            "predicted_residual_z_mm", "predicted_residual_roll_deg",
            "predicted_residual_pitch_deg", "predicted_residual_yaw_deg",
        )])
        maximum_error = max(maximum_error, float(np.max(np.abs(predict(document, command) - expected))))
    if maximum_error > 1.0e-9:
        raise RuntimeError(f"MATLAB reference mismatch: maximum absolute error {maximum_error:.17g}")
    return maximum_error


def export_model(model_path: Path, validation_csv: Path, output_path: Path) -> None:
    rows = validation_rows(validation_csv)
    with h5py.File(model_path, "r") as source:
        model = source["model"]
        input_scaler = model["inputScaler"]
        output_scaler = model["outputScaler"]

        document = {
            "schemaVersion": 1,
            "modelName": "AQPSO-SOFNN 六轴位姿残差补偿（ESKF）",
            "modelType": "AQPSO-SOFNN",
            "inputOrder": POSE_ORDER,
            "outputOrder": POSE_ORDER,
            "residualDefinition": "measured_pose_minus_command_pose",
            "compensationOperation": "command_minus_predicted_residual",
            "angularWrap": "[-180,180)",
            "inputDimension": int(vector(model, "inputDimension")[0]),
            "outputDimension": int(vector(model, "outputDimension")[0]),
            "ruleCount": int(vector(model, "ruleCount")[0]),
            "normalized": bool(vector(model, "normalized")[0]),
            "center": matrix(model, "center"),
            "width": matrix(model, "width"),
            "weights": matrix(model, "weights"),
            "inputScaler": {
                "minimum": vector(input_scaler, "minimum"),
                "range": vector(input_scaler, "range"),
                "constantMask": [bool(value) for value in vector(input_scaler, "constantMask")],
            },
            "outputScaler": {
                "minimum": vector(output_scaler, "minimum"),
                "range": vector(output_scaler, "range"),
                "constantMask": [bool(value) for value in vector(output_scaler, "constantMask")],
            },
            "selfTest": first_validation_sample(rows),
        }

    maximum_error = validate_conversion(document, rows)
    document["conversionValidation"] = {
        "sampleCount": len(rows),
        "maximumAbsoluteError": maximum_error,
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(document, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")
    print(f"validated {len(rows)} MATLAB reference samples; max abs error={maximum_error:.3e}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("model_mat", type=Path)
    parser.add_argument("validation_csv", type=Path)
    parser.add_argument("output_json", type=Path)
    args = parser.parse_args()
    export_model(args.model_mat, args.validation_csv, args.output_json)


if __name__ == "__main__":
    main()
