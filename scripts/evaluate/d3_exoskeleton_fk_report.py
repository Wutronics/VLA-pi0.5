#!/usr/bin/env python3
"""Evaluate the candidate Qnbot FK against read-only Cartesian probe logs.

This program never imports the D3 hardware SDK and never opens the
exoskeleton serial device. It only reads JSONL files already recorded by
``d3_cartesian_teleop_probe.py``.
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

from teleoperator.kinematics import (
    QnbotRightArmKinematics,
    RightArmGeometry,
    quaternion_angle_rad,
)


def _principal_motion(points: np.ndarray) -> dict[str, Any]:
    centered = points - points.mean(axis=0)
    _, singular_values, right_vectors = np.linalg.svd(centered, full_matrices=False)
    variance = singular_values**2
    total = float(np.sum(variance))
    direction = right_vectors[0]
    projection = centered @ direction
    return {
        "principal_direction": direction.tolist(),
        "principal_purity": float(variance[0] / total) if total > 0.0 else 1.0,
        "principal_span": float(np.ptp(projection)),
        "axis_range": np.ptp(points, axis=0).tolist(),
    }


def analyze_file(path: Path, model: QnbotRightArmKinematics) -> dict[str, Any]:
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line]
    if not rows:
        raise ValueError(f"{path} contains no samples")
    exo_joint = np.asarray([row["exo_right_joint_rad"] for row in rows], dtype=np.float64)
    if exo_joint.ndim != 2 or exo_joint.shape[1] != 7 or not np.isfinite(exo_joint).all():
        raise ValueError(f"{path} contains invalid exoskeleton joints")
    exo_pose = np.asarray([model.forward_pose(joint) for joint in exo_joint])
    d3_pose = np.asarray([row["d3_cart_pose_xyz_xyzw"] for row in rows], dtype=np.float64)
    reference_exo_quaternion = exo_pose[0, 3:]
    reference_d3_quaternion = d3_pose[0, 3:]
    exo_orientation = np.asarray(
        [quaternion_angle_rad(reference_exo_quaternion, quat) for quat in exo_pose[:, 3:]]
    )
    d3_orientation = np.asarray(
        [quaternion_angle_rad(reference_d3_quaternion, quat) for quat in d3_pose[:, 3:]]
    )
    return {
        "file": str(path),
        "label": str(rows[0].get("label", path.stem)),
        "sample_count": len(rows),
        "candidate_exo_position": _principal_motion(exo_pose[:, :3]),
        "candidate_exo_orientation_max_deg": math.degrees(float(np.max(exo_orientation))),
        "observed_d3_position": _principal_motion(d3_pose[:, :3]),
        "observed_d3_orientation_max_deg": math.degrees(float(np.max(d3_orientation))),
    }


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        default="teleoperator/config/config_d3_right_live_test.yaml",
    )
    parser.add_argument(
        "--input-glob",
        default="artifacts/calibration/d3-cartesian-*.jsonl",
    )
    parser.add_argument("--output", type=Path, default=None)
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    config = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    geometry = RightArmGeometry.from_config(config["exo"]["kinematics"])
    model = QnbotRightArmKinematics(geometry)
    paths = [Path(path) for path in sorted(glob.glob(args.input_glob))]
    if not paths:
        raise SystemExit(f"no calibration logs matched {args.input_glob!r}")
    result = {
        "geometry": {
            "upper_arm_m": geometry.upper_arm_m,
            "forearm_m": geometry.forearm_m,
            "handle_offset_m": geometry.handle_offset_m,
            "total_reach_m": (
                geometry.upper_arm_m + geometry.forearm_m + geometry.handle_offset_m
            ),
            "joint_axes": list(geometry.joint_axes),
            "encoder_frame_verified": geometry.encoder_frame_verified,
        },
        "control_authorized": False,
        "warning": (
            "Candidate FK only: encoder zero/sign/axes require validation before live control."
        ),
        "trials": [analyze_file(path, model) for path in paths],
    }
    encoded = json.dumps(result, ensure_ascii=False, indent=2)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(encoded + "\n", encoding="utf-8")
    print(encoded)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
