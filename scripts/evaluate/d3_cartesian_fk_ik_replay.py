#!/usr/bin/env python3
"""Replay Qnbot FK targets through D3 MuJoCo IK without hardware access."""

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

from src.simulation import D3RightArmSim
from teleoperator.kinematics import (
    CartesianRetargeter,
    QnbotRightArmKinematics,
    RightArmGeometry,
    quaternion_angle_rad,
)


def _shortest_delta(current: np.ndarray, previous: np.ndarray) -> np.ndarray:
    return (current - previous + math.pi) % (2.0 * math.pi) - math.pi


def _raw_exo_joint(row: dict[str, Any], exo_config: dict[str, Any]) -> np.ndarray:
    """Return vendor encoder coordinates, including legacy probe conversion."""
    if row.get("exo_joint_space") == "qnbot_raw_encoder":
        return np.asarray(row["exo_right_joint_rad"], dtype=np.float64)
    action = np.asarray(
        row.get("exo_right_action_rad", row["exo_right_joint_rad"]),
        dtype=np.float64,
    )
    sign = np.asarray(exo_config["sign_flip_right"], dtype=np.float64)
    offset = np.asarray(exo_config["zero_offsets_right"], dtype=np.float64)
    return action / sign + offset


def replay_trial(
    path: Path,
    sim: D3RightArmSim,
    model: QnbotRightArmKinematics,
    mapping: dict[str, Any],
    exo_config: dict[str, Any],
) -> dict[str, Any]:
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line]
    if not rows:
        raise ValueError(f"{path} contains no samples")
    exo = np.asarray(
        [_raw_exo_joint(row, exo_config) for row in rows], dtype=np.float64
    )
    robot_reference_joint = np.asarray(rows[0]["d3_feedback_joint_rad"], dtype=np.float64)
    robot_reference_pose = np.asarray(
        sim.forward_kinematics(robot_reference_joint), dtype=np.float64
    )
    retargeter = CartesianRetargeter(
        model,
        translation_gain=mapping["translation_gain"],
        orientation_gain=float(mapping["orientation_gain"]),
        shoulder_to_robot_rotation=np.asarray(
            mapping["shoulder_to_robot_rotation"], dtype=np.float64
        ),
    )
    retargeter.capture(exo[0], robot_reference_pose)
    interpolation_steps = int(mapping["replay_interpolation_steps"])
    if interpolation_steps < 1:
        raise ValueError("replay_interpolation_steps must be positive")

    previous_exo = exo[0]
    previous_solution = robot_reference_joint
    attempted = 0
    succeeded = 0
    maximum_joint_step_rad = 0.0
    maximum_position_error_m = 0.0
    maximum_orientation_error_rad = 0.0
    for sampled_exo in exo:
        delta = _shortest_delta(sampled_exo, previous_exo)
        for step in range(1, interpolation_steps + 1):
            interpolated_exo = previous_exo + delta * (step / interpolation_steps)
            target_pose = retargeter.map(interpolated_exo)
            attempted += 1
            try:
                solution = np.asarray(
                    sim.inverse_kinematics(
                        target_pose, reference_joint_rad=previous_solution
                    ),
                    dtype=np.float64,
                )
            except ValueError:
                continue
            reconstructed = np.asarray(sim.forward_kinematics(solution), dtype=np.float64)
            succeeded += 1
            maximum_joint_step_rad = max(
                maximum_joint_step_rad,
                float(np.max(np.abs(solution - previous_solution))),
            )
            maximum_position_error_m = max(
                maximum_position_error_m,
                float(np.linalg.norm(reconstructed[:3] - target_pose[:3])),
            )
            maximum_orientation_error_rad = max(
                maximum_orientation_error_rad,
                quaternion_angle_rad(reconstructed[3:], target_pose[3:]),
            )
            previous_solution = solution
        previous_exo = sampled_exo
    return {
        "file": str(path),
        "label": str(rows[0].get("label", path.stem)),
        "attempted_ik": attempted,
        "successful_ik": succeeded,
        "ik_success_rate": succeeded / attempted if attempted else 0.0,
        "maximum_joint_step_deg": math.degrees(maximum_joint_step_rad),
        "maximum_position_reconstruction_error_m": maximum_position_error_m,
        "maximum_orientation_reconstruction_error_deg": math.degrees(
            maximum_orientation_error_rad
        ),
    }


def _accepted(trial: dict[str, Any], limits: dict[str, Any]) -> bool:
    return bool(
        trial["ik_success_rate"] >= float(limits["minimum_ik_success_rate"])
        and trial["maximum_joint_step_deg"] <= float(limits["maximum_joint_step_deg"])
        and trial["maximum_position_reconstruction_error_m"]
        <= float(limits["maximum_position_reconstruction_error_m"])
        and trial["maximum_orientation_reconstruction_error_deg"]
        <= float(limits["maximum_orientation_reconstruction_error_deg"])
    )


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", default="teleoperator/config/config_d3_right_live_test.yaml"
    )
    parser.add_argument(
        "--input-glob", default="artifacts/calibration/d3-cartesian-*.jsonl"
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("artifacts/calibration/d3-cartesian-fk-ik-replay.json"),
    )
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    config = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    geometry = RightArmGeometry.from_config(config["exo"]["kinematics"])
    model = QnbotRightArmKinematics(geometry)
    mapping = config["robot"]["cartesian_mapping_candidate"]
    candidates = [
        Path(path)
        for path in sorted(glob.glob(args.input_glob))
        if "-idle-" not in Path(path).name and "-sim-" not in Path(path).name
    ]
    paths = [path for path in candidates if path.stat().st_size > 0]
    ignored_empty = [str(path) for path in candidates if path.stat().st_size == 0]
    if not paths:
        raise SystemExit(f"no motion logs matched {args.input_glob!r}")
    with D3RightArmSim(render=False, realtime=False) as sim:
        trials = [
            replay_trial(path, sim, model, mapping, config["exo"]) for path in paths
        ]
    limits = mapping["acceptance"]
    for trial in trials:
        trial["accepted"] = _accepted(trial, limits)
    result = {
        "hardware_access": False,
        "live_control_enabled": bool(mapping.get("control_enabled", False)),
        "geometry_encoder_frame_verified": geometry.encoder_frame_verified,
        "translation_gain": mapping["translation_gain"],
        "orientation_gain": mapping["orientation_gain"],
        "interpolation_steps": mapping["replay_interpolation_steps"],
        "acceptance": limits,
        "ignored_empty_files": ignored_empty,
        "all_trials_accepted": all(trial["accepted"] for trial in trials),
        "trials": trials,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result["all_trials_accepted"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
