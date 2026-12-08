#!/usr/bin/env python3
"""Fit the Exo Std torso frame to the D3 base frame from six probe logs.

The x/y/z and rx/ry/rz trials provide independent translation and angular
motion axes.  Each PCA axis is oriented by its signed correlation with the
matching D3 Cartesian component, then all six observations are projected to
the nearest proper rotation with a Kabsch solve.  No hardware is opened.
"""

from __future__ import annotations

import argparse
import glob
import json
import math
from pathlib import Path
import sys
from typing import Any

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from teleoperator.kinematics import (  # noqa: E402
    QnbotRightArmKinematics,
    RightArmGeometry,
    quaternion_xyzw_to_matrix,
)


LABELS = ("x", "y", "z", "rx", "ry", "rz")
MINIMUM_SIGNED_CORRELATION = 0.60
MAXIMUM_AXIS_RESIDUAL_DEG = 20.0


def _rotation_vector(rotation: np.ndarray) -> np.ndarray:
    cosine = float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0))
    angle = math.acos(cosine)
    if angle < 1e-9:
        return np.zeros(3, dtype=np.float64)
    sine = math.sin(angle)
    if abs(sine) < 1e-7:
        values, vectors = np.linalg.eig(rotation)
        axis = np.real(vectors[:, int(np.argmin(np.abs(values - 1.0)))])
        axis /= np.linalg.norm(axis)
        return axis * angle
    return angle * np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ],
        dtype=np.float64,
    ) / (2.0 * sine)


def _raw_exo_joint(row: dict[str, Any], exo_config: dict[str, Any]) -> np.ndarray:
    if row.get("exo_joint_space") == "qnbot_raw_encoder":
        return np.asarray(row["exo_right_joint_rad"], dtype=np.float64)
    action = np.asarray(
        row.get("exo_right_action_rad", row["exo_right_joint_rad"]),
        dtype=np.float64,
    )
    sign = np.asarray(exo_config["sign_flip_right"], dtype=np.float64)
    offset = np.asarray(exo_config["zero_offsets_right"], dtype=np.float64)
    return action / sign + offset


def _principal_axis(samples: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    if samples.ndim != 2 or samples.shape[0] < 3 or samples.shape[1] != 3:
        raise ValueError("each probe must contain at least three finite 3-D samples")
    if not np.isfinite(samples).all():
        raise ValueError("probe contains a non-finite sample")
    centered = samples - samples.mean(axis=0)
    _, singular, right = np.linalg.svd(centered, full_matrices=False)
    variance = singular**2
    total = float(np.sum(variance))
    if total <= 1e-14:
        raise ValueError("probe motion is too small to determine an axis")
    purity = float(variance[0] / total)
    direction = right[0]
    return direction, centered @ direction, purity


def _latest_probe(directory: Path, label: str) -> Path:
    paths = [
        Path(path)
        for path in sorted(glob.glob(str(directory / f"d3-cartesian-{label}-*.jsonl")))
        if Path(path).stat().st_size > 0
    ]
    if not paths:
        raise FileNotFoundError(f"missing {label!r} probe in {directory}")
    return paths[-1]


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", default="teleoperator/config/config_d3_right_live_test.yaml"
    )
    parser.add_argument("--input-dir", type=Path, default=Path("artifacts/calibration"))
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("artifacts/calibration/d3-exo-frame-alignment.json"),
    )
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    config = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    geometry = RightArmGeometry.from_config(config["exo"]["kinematics"])
    model = QnbotRightArmKinematics(geometry)

    source_axes: list[np.ndarray] = []
    diagnostics: list[dict[str, Any]] = []
    for index, label in enumerate(LABELS):
        path = _latest_probe(args.input_dir, label)
        rows = [
            json.loads(line)
            for line in path.read_text(encoding="utf-8").splitlines()
            if line
        ]
        raw = np.asarray(
            [_raw_exo_joint(row, config["exo"]) for row in rows], dtype=np.float64
        )
        exo_poses = [model.forward_matrix(joint) for joint in raw]
        if index < 3:
            exo_signal = np.asarray([pose[0] for pose in exo_poses])
            robot_signal = np.asarray(
                [row["d3_cart_pose_xyz_xyzw"][index] for row in rows]
            )
        else:
            exo_reference = exo_poses[0][1]
            exo_signal = np.asarray(
                [_rotation_vector(rotation @ exo_reference.T) for _, rotation in exo_poses]
            )
            robot_rotations = np.asarray(
                [
                    quaternion_xyzw_to_matrix(row["d3_cart_pose_xyz_xyzw"][3:])
                    for row in rows
                ]
            )
            robot_reference = robot_rotations[0]
            robot_vectors = np.asarray(
                [_rotation_vector(rotation @ robot_reference.T) for rotation in robot_rotations]
            )
            robot_signal = robot_vectors[:, index - 3]

        direction, projection, purity = _principal_axis(exo_signal)
        if float(np.std(robot_signal)) <= 1e-9:
            raise ValueError(f"{label!r} D3 signal is too small to determine direction")
        correlation = float(np.corrcoef(projection, robot_signal)[0, 1])
        if not math.isfinite(correlation):
            raise ValueError(f"{label!r} correlation is not finite")
        if correlation < 0.0:
            direction = -direction
            correlation = -correlation
        source_axes.append(direction)
        diagnostics.append(
            {
                "label": label,
                "file": str(path),
                "source_axis": direction.tolist(),
                "principal_purity": purity,
                "signed_axis_correlation": correlation,
            }
        )

    # Solve R * source_axis ~= matching D3 unit axis for all six trials.
    source = np.column_stack(source_axes)
    target = np.column_stack((np.eye(3), np.eye(3)))
    left, _, right = np.linalg.svd(target @ source.T)
    rotation = left @ right
    if np.linalg.det(rotation) < 0.0:
        left[:, -1] *= -1.0
        rotation = left @ right

    aligned = rotation @ source
    residual_deg = [
        math.degrees(math.acos(float(np.clip(aligned[i % 3, i], -1.0, 1.0))))
        for i in range(6)
    ]
    minimum_correlation = min(
        float(trial["signed_axis_correlation"]) for trial in diagnostics
    )
    maximum_residual = max(residual_deg)
    result = {
        "hardware_access": False,
        "model": "qnbot_exo_std_official",
        "shoulder_to_robot_rotation": rotation.tolist(),
        "determinant": float(np.linalg.det(rotation)),
        "orthogonality_max_error": float(
            np.max(np.abs(rotation.T @ rotation - np.eye(3)))
        ),
        "axis_residual_deg": residual_deg,
        "maximum_axis_residual_deg": maximum_residual,
        "quality_thresholds": {
            "minimum_signed_axis_correlation": MINIMUM_SIGNED_CORRELATION,
            "maximum_axis_residual_deg": MAXIMUM_AXIS_RESIDUAL_DEG,
        },
        "quality_accepted": bool(
            minimum_correlation >= MINIMUM_SIGNED_CORRELATION
            and maximum_residual <= MAXIMUM_AXIS_RESIDUAL_DEG
        ),
        "trials": diagnostics,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
