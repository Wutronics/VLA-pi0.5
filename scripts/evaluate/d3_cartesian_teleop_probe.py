#!/usr/bin/env python3
"""Record read-only D3 Cartesian telemetry for exoskeleton mapping calibration.

The script polls the local collection dashboard.  It has no controller SDK
dependency and exposes no actuator call, so it can run beside a normal teleop
session without owning the serial port or robot connection.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import statistics
import time
from typing import Any
from urllib.request import ProxyHandler, build_opener


DEFAULT_URL = "http://127.0.0.1:8765/api/status"


def _finite_vector(value: Any, length: int) -> list[float] | None:
    if not isinstance(value, (list, tuple)) or len(value) != length:
        return None
    result = [float(item) for item in value]
    return result if all(math.isfinite(item) for item in result) else None


def extract_sample(payload: dict[str, Any], label: str) -> dict[str, Any] | None:
    """Extract one stable calibration row from a dashboard status payload."""
    exo = payload.get("exoskeleton") or {}
    robot = payload.get("robot") or {}
    status = robot.get("right_status") or {}
    exo_joint = _finite_vector(exo.get("right_joint_raw_rad"), 7)
    exo_action = _finite_vector(exo.get("right_action_rad"), 7)
    command = _finite_vector(robot.get("command_joint_rad"), 7)
    feedback = _finite_vector(robot.get("feedback_joint_rad"), 7)
    cart_pose = _finite_vector(status.get("pose"), 7)
    published = payload.get("published_at_unix_s")
    if (
        exo_joint is None
        or command is None
        or feedback is None
        or cart_pose is None
        or not isinstance(published, (int, float))
        or not math.isfinite(float(published))
    ):
        return None
    return {
        "published_at_unix_s": float(published),
        "label": label,
        "collection_state": (payload.get("collection") or {}).get("state"),
        "exo_source_timestamp_s": exo.get("source_timestamp_s"),
        "exo_telemetry_format_version": exo.get("telemetry_format_version"),
        "exo_joint_space": "qnbot_raw_encoder",
        "exo_right_joint_rad": exo_joint,
        "exo_right_action_rad": exo_action,
        "exo_torso_quat_raw": _finite_vector(exo.get("torso_quat_raw"), 4),
        "exo_extra_quat_raw": _finite_vector(exo.get("extra_quat_raw"), 4),
        "d3_command_joint_rad": command,
        "d3_feedback_joint_rad": feedback,
        "d3_cart_pose_xyz_xyzw": cart_pose,
    }


def summarize(samples: list[dict[str, Any]]) -> dict[str, Any]:
    if not samples:
        return {"sample_count": 0}
    timestamps = [row["published_at_unix_s"] for row in samples]
    duration = max(timestamps) - min(timestamps)
    positions = [row["d3_cart_pose_xyz_xyzw"][:3] for row in samples]
    position_range = [
        max(point[axis] for point in positions) - min(point[axis] for point in positions)
        for axis in range(3)
    ]
    intervals = [
        later - earlier
        for earlier, later in zip(timestamps, timestamps[1:])
        if later > earlier
    ]
    return {
        "sample_count": len(samples),
        "duration_s": duration,
        "effective_hz": (len(samples) - 1) / duration if duration > 0 else None,
        "interval_p50_ms": statistics.median(intervals) * 1000.0 if intervals else None,
        "d3_position_range_m": position_range,
        "states": sorted({str(row.get("collection_state")) for row in samples}),
        "imu_format_versions": sorted(
            {
                int(row["exo_telemetry_format_version"])
                for row in samples
                if isinstance(row.get("exo_telemetry_format_version"), int)
            }
        ),
        "torso_imu_available": any(row.get("exo_torso_quat_raw") for row in samples),
        "extra_imu_available": any(row.get("exo_extra_quat_raw") for row in samples),
    }


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=DEFAULT_URL)
    parser.add_argument("--duration-s", type=float, default=10.0)
    parser.add_argument("--poll-hz", type=float, default=20.0)
    parser.add_argument(
        "--label",
        default="idle",
        help="motion label, for example idle/x/y/z/rx/ry/rz",
    )
    parser.add_argument("--output", type=Path, default=None)
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    if not math.isfinite(args.duration_s) or args.duration_s <= 0:
        raise SystemExit("--duration-s must be positive")
    if not math.isfinite(args.poll_hz) or args.poll_hz <= 0:
        raise SystemExit("--poll-hz must be positive")
    # Local telemetry must never be routed through HTTP_PROXY.  Several lab
    # machines use a loopback proxy on :7890; urllib otherwise sends this
    # 127.0.0.1 request to that proxy and reports misleading timeouts.
    opener = build_opener(ProxyHandler({}))
    try:
        with opener.open(args.url, timeout=1.0) as response:
            json.load(response)
    except Exception as exc:
        raise SystemExit(
            f"dashboard is unavailable at {args.url}: {exc}. Start "
            "scripts/collect/run_d3_right_dashboard.sh first."
        ) from exc
    output = args.output or Path(
        "artifacts/calibration/"
        f"d3-cartesian-{args.label}-{datetime.now().strftime('%Y%m%d-%H%M%S')}.jsonl"
    )
    output.parent.mkdir(parents=True, exist_ok=True)
    samples: list[dict[str, Any]] = []
    last_published: float | None = None
    deadline = time.monotonic() + args.duration_s
    period = 1.0 / args.poll_hz
    with output.open("w", encoding="utf-8") as stream:
        while time.monotonic() < deadline:
            started = time.monotonic()
            try:
                with opener.open(args.url, timeout=min(1.0, period * 4.0)) as response:
                    payload = json.load(response)
                row = extract_sample(payload, args.label)
                if row is not None and row["published_at_unix_s"] != last_published:
                    stream.write(json.dumps(row, ensure_ascii=False) + "\n")
                    stream.flush()
                    samples.append(row)
                    last_published = row["published_at_unix_s"]
            except Exception as exc:
                print(f"[probe] dashboard read failed: {exc}")
            remaining = period - (time.monotonic() - started)
            if remaining > 0:
                time.sleep(remaining)
    result = summarize(samples)
    print(json.dumps({"output": str(output), **result}, ensure_ascii=False, indent=2))
    return 0 if samples else 2


if __name__ == "__main__":
    raise SystemExit(main())
