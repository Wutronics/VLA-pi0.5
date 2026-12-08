#!/usr/bin/env python3
"""Audit D3 startup waypoints against the configured table without hardware."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import yaml


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robots.d3 import D3TableCollisionGuard, TableCollisionConfig  # noqa: E402


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", default="teleoperator/config/config_d3_right_live_test.yaml"
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("artifacts/evaluation/d3-table-collision-audit.json"),
    )
    parser.add_argument(
        "--path-samples",
        type=int,
        default=101,
        help="dense offline samples per waypoint segment",
    )
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    config = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
    table = config["robot"]["workspace_guard"]["table_block"]
    guard = D3TableCollisionGuard(
        TableCollisionConfig(
            near_x_m=float(table["near_x_m"]),
            top_z_m=float(table["top_z_m"]),
            safety_margin_m=float(table["safety_margin_m"]),
            path_samples=args.path_samples,
            max_joint_sample_step_rad=math.radians(
                float(table.get("max_path_joint_step_deg", 2.0))
            ),
        )
    )
    waypoints = config["robot"]["startup_trajectory"]["waypoints"]
    endpoints = []
    for waypoint in waypoints:
        bodies = guard.colliding_bodies(waypoint["joint_rad"])
        endpoints.append(
            {
                "name": waypoint["name"],
                "safe": not bodies,
                "colliding_bodies": list(bodies),
            }
        )
    segments = []
    for start, target in zip(waypoints, waypoints[1:]):
        collision = guard.first_path_collision(
            start["joint_rad"], target["joint_rad"]
        )
        segments.append(
            {
                "start": start["name"],
                "target": target["name"],
                "safe": collision is None,
                "first_collision": None
                if collision is None
                else {
                    "path_fraction": collision.path_fraction,
                    "body_names": list(collision.body_names),
                    "joint_position_rad": list(collision.joint_position_rad),
                },
            }
        )
    accepted = all(item["safe"] for item in endpoints + segments)
    result = {
        "hardware_access": False,
        "table_block": {
            "near_x_m": guard.config.near_x_m,
            "top_z_m": guard.config.top_z_m,
            "safety_margin_m": guard.config.safety_margin_m,
            "max_path_joint_step_deg": math.degrees(
                guard.config.max_joint_sample_step_rad
            ),
            "effective_near_x_m": (
                guard.config.near_x_m - guard.config.safety_margin_m
            ),
            "effective_top_z_m": (
                guard.config.top_z_m + guard.config.safety_margin_m
            ),
        },
        "path_samples": args.path_samples,
        "startup_trajectory_accepted": accepted,
        "endpoints": endpoints,
        "segments": segments,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
