#!/usr/bin/env python3
"""Visualise Qnbot right-arm motion on the official D3 MuJoCo model.

Hardware mode opens only the Qnbot serial device. It never imports the
physical D3 SDK, connects to the controller, or sends a real robot command.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time
from typing import Iterable

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
TELEOPERATOR_DIR = ROOT / "teleoperator"
if str(TELEOPERATOR_DIR) not in sys.path:
    sys.path.insert(0, str(TELEOPERATOR_DIR))

from src.simulation import D3RightArmSim
from read_exo import ExoReader, load_config


def _vector7(values: Iterable[float], label: str) -> np.ndarray:
    result = np.asarray(list(values), dtype=float)
    if result.shape != (7,) or not np.all(np.isfinite(result)):
        raise ValueError(f"{label} must contain seven finite values")
    return result


class RelativeMapper:
    """Map exoskeleton deltas around a captured reference onto D3 joints."""

    def __init__(self, indices: Iterable[int], sign: Iterable[float], gain: Iterable[float]):
        self.indices = np.asarray(list(indices), dtype=int)
        self.sign = _vector7(sign, "sign")
        self.gain = _vector7(gain, "gain")
        if self.indices.shape != (7,) or sorted(self.indices.tolist()) != list(range(7)):
            raise ValueError("exo_indices must be a permutation of 0..6")
        if not np.isin(self.sign, (-1.0, 1.0)).all():
            raise ValueError("sign values must be +1 or -1")
        if (self.gain <= 0).any():
            raise ValueError("gain values must be positive")
        self.exo_reference: np.ndarray | None = None
        self.robot_reference: np.ndarray | None = None

    def capture(self, exo_right: Iterable[float], robot_right: Iterable[float]) -> None:
        self.exo_reference = _vector7(exo_right, "exo reference")[self.indices]
        self.robot_reference = _vector7(robot_right, "robot reference")

    def map(self, exo_right: Iterable[float]) -> tuple[np.ndarray, np.ndarray]:
        if self.exo_reference is None or self.robot_reference is None:
            raise RuntimeError("capture references before mapping")
        selected = _vector7(exo_right, "exo right")[self.indices]
        # All seven wearable channels represent rotary human joints. Use the
        # shortest angular difference so encoder wrap at +/-pi cannot create a
        # false jump close to 360 degrees.
        delta = (selected - self.exo_reference + math.pi) % (2.0 * math.pi) - math.pi
        target = self.robot_reference + delta * self.sign * self.gain
        return delta, target


class VelocityAccelerationLimiter:
    """Apply per-joint velocity and acceleration limits to a target stream."""

    def __init__(
        self,
        initial_position: Iterable[float],
        max_velocity_rad_s: Iterable[float],
        max_acceleration_rad_s2: Iterable[float],
    ) -> None:
        self.position = _vector7(initial_position, "initial position").copy()
        self.velocity = np.zeros(7, dtype=float)
        self.max_velocity = _vector7(max_velocity_rad_s, "max velocity")
        self.max_acceleration = _vector7(max_acceleration_rad_s2, "max acceleration")
        if (self.max_velocity <= 0).any() or (self.max_acceleration <= 0).any():
            raise ValueError("velocity and acceleration limits must be positive")

    def reset(self, position: Iterable[float]) -> None:
        self.position = _vector7(position, "reset position").copy()
        self.velocity.fill(0.0)

    def update(self, requested: Iterable[float], dt_s: float) -> np.ndarray:
        target = _vector7(requested, "requested target")
        if not math.isfinite(dt_s) or dt_s <= 0:
            raise ValueError("dt_s must be finite and positive")
        error = target - self.position
        desired_velocity = np.clip(error / dt_s, -self.max_velocity, self.max_velocity)
        max_delta_velocity = self.max_acceleration * dt_s
        self.velocity += np.clip(
            desired_velocity - self.velocity,
            -max_delta_velocity,
            max_delta_velocity,
        )
        step = self.velocity * dt_s
        overshoot = np.abs(step) >= np.abs(error)
        step[overshoot] = error[overshoot]
        self.velocity[overshoot] = 0.0
        self.position += step
        return self.position.copy()


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        default="teleoperator/config/config_d3_right.yaml",
        help="D3 external-skeleton mapping config",
    )
    parser.add_argument("--no-render", action="store_true", help="run without MuJoCo GUI")
    parser.add_argument(
        "--synthetic",
        action="store_true",
        help="use generated joint motion instead of opening the exoskeleton",
    )
    parser.add_argument(
        "--duration-s",
        type=float,
        default=None,
        help="optional automatic exit time; useful for headless self-tests",
    )
    parser.add_argument("--control-hz", type=float, default=50.0)
    parser.add_argument(
        "--max-velocity-deg-s",
        type=float,
        default=90.0,
        help="simulation command velocity limit for all joints",
    )
    parser.add_argument(
        "--max-acceleration-deg-s2",
        type=float,
        default=360.0,
        help="simulation command acceleration limit for all joints",
    )
    parser.add_argument(
        "--log",
        default=None,
        help="JSONL diagnostics path; defaults to artifacts/calibration/",
    )
    return parser.parse_args()


def _synthetic_exo(elapsed_s: float) -> np.ndarray:
    """Exercise one channel at a time with a small smooth sine wave."""
    joint = min(int(elapsed_s // 1.5), 6)
    phase = (elapsed_s % 1.5) / 1.5
    result = np.zeros(7, dtype=float)
    result[joint] = math.radians(12.0) * math.sin(phase * 2.0 * math.pi)
    return result


def main() -> int:
    args = _parse_args()
    if args.control_hz <= 0:
        raise SystemExit("--control-hz must be positive")
    if args.duration_s is not None and args.duration_s <= 0:
        raise SystemExit("--duration-s must be positive")
    if args.max_velocity_deg_s <= 0 or args.max_acceleration_deg_s2 <= 0:
        raise SystemExit("velocity and acceleration limits must be positive")

    config = load_config(args.config)
    mapping_cfg = config["robot"]["relative_mapping"]
    mapper = RelativeMapper(
        mapping_cfg.get("exo_indices", range(7)),
        mapping_cfg.get("sign", [1] * 7),
        mapping_cfg.get("gain", [1] * 7),
    )
    period_s = 1.0 / args.control_hz
    max_velocity = np.full(7, math.radians(args.max_velocity_deg_s))
    max_acceleration = np.full(7, math.radians(args.max_acceleration_deg_s2))
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    log_path = Path(args.log or f"artifacts/calibration/d3-exo-sim-{stamp}.jsonl")
    log_path.parent.mkdir(parents=True, exist_ok=True)

    reader: ExoReader | None = None
    print("\n=== Qnbot 外骨骼 -> D3 MuJoCo 右臂可视化 ===")
    print("安全边界：不导入 carm 真机 SDK，不连接 10.42.0.101，不发送真机命令。")
    print("映射顺序:", mapper.indices.tolist())
    print("候选符号:", mapper.sign.astype(int).tolist())
    print("映射增益:", mapper.gain.tolist())
    if not args.synthetic:
        print("左手红键：捕获当前参考并开始跟随；再次按下：暂停跟随。")
        print("Ctrl+C 或关闭 MuJoCo 窗口退出。")

    with D3RightArmSim(render=not args.no_render, realtime=False) as sim:
        physics_steps = max(1, round(period_s / sim.timestep_s))
        initial = np.asarray(sim.state().joint_position_rad, dtype=float)
        limiter = VelocityAccelerationLimiter(initial, max_velocity, max_acceleration)
        active = bool(args.synthetic)
        if args.synthetic:
            mapper.capture(np.zeros(7), initial)
        else:
            reader = ExoReader(config["exo"])
            reader.open()

        started = time.monotonic()
        last_loop = started
        last_report = 0.0
        red_previous = False
        last_red_edge = 0.0
        clipped_frames = 0
        frame_count = 0
        try:
            with log_path.open("w", encoding="utf-8") as log_stream:
                while sim.viewer_is_running:
                    now = time.monotonic()
                    elapsed = now - started
                    if args.duration_s is not None and elapsed >= args.duration_s:
                        break

                    if args.synthetic:
                        exo_right = _synthetic_exo(elapsed)
                        red = False
                    else:
                        frame = reader.read() if reader is not None else None
                        if frame is None:
                            hold = sim.state().joint_position_rad
                            sim.track_joint_steps(hold, steps=physics_steps)
                            remaining = period_s - (time.monotonic() - now)
                            if remaining > 0:
                                time.sleep(remaining)
                            continue
                        exo_right = np.asarray(frame["action"][7:14], dtype=float)
                        red = bool(frame["red_button"])
                        rising = red and not red_previous and now - last_red_edge >= 0.35
                        if rising:
                            last_red_edge = now
                            if active:
                                active = False
                                limiter.reset(sim.state().joint_position_rad)
                                print("\n[红键] 已暂停跟随；仿真保持当前姿态")
                            else:
                                actual = np.asarray(sim.state().joint_position_rad, dtype=float)
                                mapper.capture(exo_right, actual)
                                limiter.reset(actual)
                                active = True
                                print("\n[红键] 已捕获参考姿态并开始仿真跟随")
                        red_previous = red

                    dt_s = min(max(now - last_loop, 0.001), 2.0 * period_s)
                    last_loop = now
                    actual_before = np.asarray(sim.state().joint_position_rad, dtype=float)
                    if active:
                        exo_delta, requested = mapper.map(exo_right)
                        limits = np.asarray(sim.right_joint_limits_rad, dtype=float)
                        clipped = np.clip(requested, limits[:, 0], limits[:, 1])
                        if not np.allclose(clipped, requested):
                            clipped_frames += 1
                        requested = clipped
                        command = limiter.update(requested, dt_s)
                    else:
                        exo_delta = np.zeros(7, dtype=float)
                        requested = actual_before.copy()
                        command = actual_before.copy()

                    sim.track_joint_steps(command, steps=physics_steps)
                    actual = np.asarray(sim.state().joint_position_rad, dtype=float)
                    record = {
                        "elapsed_s": elapsed,
                        "active": active,
                        "exo_right_rad": exo_right.tolist(),
                        "exo_delta_rad": exo_delta.tolist(),
                        "mapped_requested_rad": requested.tolist(),
                        "limited_command_rad": command.tolist(),
                        "sim_actual_rad": actual.tolist(),
                        "loop_dt_s": dt_s,
                    }
                    log_stream.write(json.dumps(record, ensure_ascii=False) + "\n")
                    frame_count += 1

                    if now - last_report >= 0.5:
                        state = "跟随" if active else "暂停"
                        print(
                            f"\r[{state}] 外骨骼增量(deg)="
                            f"{np.round(np.rad2deg(exo_delta), 1).tolist()}  "
                            f"仿真(deg)={np.round(np.rad2deg(actual), 1).tolist()}",
                            end="",
                            flush=True,
                        )
                        last_report = now
                    remaining = period_s - (time.monotonic() - now)
                    if remaining > 0:
                        time.sleep(remaining)
        except KeyboardInterrupt:
            print("\n收到 Ctrl+C，正在关闭仿真。")
        finally:
            if reader is not None:
                reader.close()

    print(f"\n日志已保存：{log_path}")
    print(f"帧数：{frame_count}，映射目标触及关节限位的帧数：{clipped_frames}")
    print("PASS: 外骨骼-D3 仿真可视化程序正常退出；未连接真机。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
