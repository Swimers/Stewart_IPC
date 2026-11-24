"""Validate and import the legacy 6-input/3-output AQPSO-SOFNN JSON model.

The imported model uses the host application's unified six-axis schema.  The
legacy A/B/C predictions map to Roll/Pitch/Yaw; X/Y/Z residuals are exactly zero.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path


POSE_ORDER = ["x_mm", "y_mm", "z_mm", "roll_deg", "pitch_deg", "yaw_deg"]
FEATURE_COLUMNS = [
    "target_x_mm", "target_y_mm", "target_z_mm",
    "target_a_deg", "target_b_deg", "target_c_deg",
]
TARGET_COLUMNS = ["error_a_deg", "error_b_deg", "error_c_deg"]
PREDICTION_COLUMNS = [
    "sofnn_pred_error_a_deg", "sofnn_pred_error_b_deg", "sofnn_pred_error_c_deg",
]


def require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def matrix_shape(value: object) -> tuple[int, int]:
    require(isinstance(value, list) and value, "matrix must be a non-empty array")
    require(all(isinstance(row, list) for row in value), "matrix rows must be arrays")
    columns = len(value[0])
    require(columns > 0 and all(len(row) == columns for row in value), "matrix is ragged")
    return len(value), columns


def check_finite(value: object, field: str) -> None:
    if isinstance(value, dict):
        for key, child in value.items():
            check_finite(child, f"{field}.{key}")
    elif isinstance(value, list):
        for index, child in enumerate(value):
            check_finite(child, f"{field}[{index}]")
    elif isinstance(value, (int, float)):
        require(math.isfinite(float(value)), f"{field} is not finite")


def validate_structure(model: dict) -> None:
    required = {
        "feature_columns", "target_columns", "input_min", "input_max",
        "output_min", "output_max", "rule_num", "center", "width", "weights",
    }
    require(required <= model.keys(), f"missing fields: {sorted(required - model.keys())}")
    require(model["feature_columns"] == FEATURE_COLUMNS, "unexpected feature_columns or order")
    require(model["target_columns"] == TARGET_COLUMNS, "unexpected target_columns or order")
    require(len(model["input_min"]) == 6 and len(model["input_max"]) == 6,
            "input_min/input_max must contain 6 values")
    require(len(model["output_min"]) == 3 and len(model["output_max"]) == 3,
            "output_min/output_max must contain 3 values")
    require(all(upper > lower for lower, upper in zip(model["input_min"], model["input_max"])),
            "each input_max must be greater than input_min")
    require(all(upper > lower for lower, upper in zip(model["output_min"], model["output_max"])),
            "each output_max must be greater than output_min")

    rule_count = model["rule_num"]
    require(isinstance(rule_count, int) and rule_count > 0, "rule_num must be a positive integer")
    require(matrix_shape(model["center"]) == (6, rule_count), "center must be 6 x rule_num")
    require(matrix_shape(model["width"]) == (6, rule_count), "width must be 6 x rule_num")
    require(all(value > 0.0 for row in model["width"] for value in row),
            "all widths must be positive")
    require(matrix_shape(model["weights"]) == (rule_count * 7, 3),
            "weights must be (rule_num * 7) x 3")
    if "linear_beta" in model:
        require(matrix_shape(model["linear_beta"]) == (7, 3), "linear_beta must be 7 x 3")
    check_finite(model, "model")


def predict(model: dict, command: list[float]) -> list[float]:
    scaled = [
        min(1.0, max(0.0, (value - lower) / (upper - lower)))
        for value, lower, upper in zip(command, model["input_min"], model["input_max"])
    ]
    activation = []
    for rule in range(model["rule_num"]):
        exponent = sum(
            ((scaled[axis] - model["center"][axis][rule]) / model["width"][axis][rule]) ** 2
            for axis in range(6)
        )
        activation.append(math.exp(-exponent))
    total = sum(activation)
    normalized = [value / total if total != 0.0 else 0.0 for value in activation]
    regressor = normalized + [
        scaled[axis] * normalized[rule]
        for axis in range(6)
        for rule in range(model["rule_num"])
    ]

    scaled_output = [
        sum(regressor[term] * model["weights"][term][output] for term in range(len(regressor)))
        for output in range(3)
    ]
    return [
        value * (upper - lower) + lower
        for value, lower, upper in zip(scaled_output, model["output_min"], model["output_max"])
    ]


def validate_predictions(model: dict, predictions_path: Path) -> tuple[list[dict[str, str]], float]:
    with predictions_path.open("r", encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    require(rows, "predictions CSV is empty")
    maximum_error = 0.0
    for row_index, row in enumerate(rows, start=2):
        require(all(name in row for name in FEATURE_COLUMNS + PREDICTION_COLUMNS),
                f"predictions CSV is missing required columns at row {row_index}")
        command = [float(row[name]) for name in FEATURE_COLUMNS]
        expected = [float(row[name]) for name in PREDICTION_COLUMNS]
        actual = predict(model, command)
        maximum_error = max(maximum_error, max(abs(a - b) for a, b in zip(actual, expected)))
    require(maximum_error <= 1.0e-9,
            f"prediction mismatch: maximum absolute error {maximum_error:.17g}")
    return rows, maximum_error


def make_host_model(model: dict, rows: list[dict[str, str]], maximum_error: float,
                    source_path: Path) -> dict:
    rule_count = model["rule_num"]
    terms = rule_count * 7
    transposed_weights = [
        [model["weights"][term][output] for term in range(terms)]
        for output in range(3)
    ]
    input_range = [upper - lower for lower, upper in zip(model["input_min"], model["input_max"])]
    output_range = [upper - lower for lower, upper in zip(model["output_min"], model["output_max"])]
    first = rows[0]
    first_command = [float(first[name]) for name in FEATURE_COLUMNS]
    first_prediction = [float(first[name]) for name in PREDICTION_COLUMNS]

    return {
        "schemaVersion": 1,
        "modelName": "AQPSO-SOFNN IMU3姿态误差补偿（A/B/C）",
        "modelType": "AQPSO-SOFNN",
        "inputOrder": POSE_ORDER,
        "outputOrder": POSE_ORDER,
        "residualDefinition": "imu3_attitude_minus_command_attitude; xyz_residual_is_zero",
        "compensationOperation": "command_minus_predicted_residual",
        "angularWrap": "[-180,180)",
        "inputDimension": 6,
        "outputDimension": 6,
        "ruleCount": rule_count,
        "normalized": True,
        "clipNormalizedInput": True,
        "center": model["center"],
        "width": model["width"],
        "weights": [[0.0] * terms for _ in range(3)] + transposed_weights,
        "inputScaler": {
            "minimum": model["input_min"],
            "range": input_range,
            "constantMask": [False] * 6,
        },
        "outputScaler": {
            "minimum": [0.0, 0.0, 0.0] + model["output_min"],
            "range": [1.0, 1.0, 1.0] + output_range,
            "constantMask": [True, True, True, False, False, False],
        },
        "selfTest": {
            "command": first_command,
            "expectedResidual": [0.0, 0.0, 0.0] + first_prediction,
            "absoluteTolerance": 1.0e-9,
        },
        "conversionValidation": {
            "sampleCount": len(rows),
            "maximumAbsoluteError": maximum_error,
        },
        "source": {
            "path": str(source_path),
            "legacyOutputCount": 3,
            "positionCompensation": False,
            "attitudeCompensation": ["roll", "pitch", "yaw"],
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("model_json", type=Path)
    parser.add_argument("predictions_csv", type=Path)
    parser.add_argument("output_json", type=Path)
    args = parser.parse_args()

    model = json.loads(args.model_json.read_text(encoding="utf-8-sig"))
    validate_structure(model)
    rows, maximum_error = validate_predictions(model, args.predictions_csv)
    imported = make_host_model(model, rows, maximum_error, args.model_json)
    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_json.write_text(
        json.dumps(imported, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(f"structure complete; validated {len(rows)} predictions; max abs error={maximum_error:.3e}")


if __name__ == "__main__":
    main()
