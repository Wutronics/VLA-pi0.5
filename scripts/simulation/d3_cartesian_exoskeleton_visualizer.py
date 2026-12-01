#!/usr/bin/env python3
"""Drive the D3 MuJoCo right arm from Qnbot Cartesian FK targets.

Safety boundary: this program imports the Qnbot serial reader and the D3
MuJoCo adapter only. It does not import ``carm`` (the physical-robot SDK), does
not connect to the D3 controller address, and has no real actuator call.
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

from read_exo import ExoReader, load_config
from src.simulation import D3RightArmSim
from teleoperator.kinematics import (
    CartesianRetargeter,
    QnbotRightArmKinematics,
    RightArmGeometry,
    quaternion_angle_rad,
)


def _vector7(values: Iterable[float], label: str) -> np.ndarray:
    result = np.asarray(list(values), dtype=np.float64)
    if result.shape != (7,) or not np.isfinite(result).all():
        raise ValueError(f"{label} must contain seven finite values")
    return result


class JointVelocityAccelerationLimiter:
    """Continuous joint limiter applied after each Cartesian IK solution."""

    def __init__(
        self,
        initial_joint_rad: Iterable[float],
        maximum_velocity_rad_s: Iterable[float],
        maximum_acceleration_rad_s2: Iterable[float],
    ) -> None:
        self.position = _vector7(initial_joint_rad, "initial_joint_rad").copy()
        self.velocity = np.zeros(7, dtype=np.float64)
        self.maximum_velocity = _vector7(
            maximum_velocity_rad_s, "maximum_velocity_rad_s"
        )
        self.maximum_acceleration = _vector7(
            maximum_acceleration_rad_s2, "maximum_acceleration_rad_s2"
        )
        if (self.maximum_velocity <= 0.0).any() or (
            self.maximum_acceleration <= 0.0
        ).any():
            raise ValueError("joint velocity and acceleration limits must be positive")

    def reset(self, joint_rad: Iterable[float]) -> None:
        self.position = _vector7(joint_rad, "joint_rad").copy()
        self.velocity.fill(0.0)

    def update(self, requested_joint_rad: Iterable[float], dt_s: float) -> np.ndarray:
        requested = _vector7(requested_joint_rad, "requested_joint_rad")
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be finite and positive")
        error = requested - self.position
        desired_velocity = np.clip(
            error / dt_s, -self.maximum_velocity, self.maximum_velocity
        )
        maximum_velocity_change = self.maximum_acceleration * dt_s
        self.velocity += np.clip(
            desired_velocity - self.velocity,
            -maximum_velocity_change,
            maximum_velocity_change,
        )
        step = self.velocity * dt_s
        reached = np.abs(step) >= np.abs(error)
        step[reached] = error[reached]
        self.velocity[reached] = 0.0
        self.position += step
        return self.position.copy()


def _synthetic_exo(elapsed_s: float) -> np.ndarray:
    """Small one-channel-at-a-time motion for headless smoke tests."""
    joint = min(int(elapsed_s // 1.0), 6)
    phase = elapsed_s % 1.0
    result = np.zeros(7, dtype=np.float64)
    result[joint] = math.radians(8.0) * math.sin(phase * 2.0 * math.pi)
    return result


def _configured_startup_waypoints(config: dict) -> list[tuple[str, np.ndarray]]:
    """Return the operator-verified P0..ready path from the shared profile."""
    startup = config.get("robot", {}).get("startup_trajectory", {})
    if not startup.get("enabled", False):
        raise ValueError("robot.startup_trajectory must be enabled for ready-pose simulation")
    raw_waypoints = startup.get("waypoints")
    if not isinstance(raw_waypoints, list) or len(raw_waypoints) < 2:
        raise ValueError("robot.startup_trajectory requires at least two waypoints")
    waypoints: list[tuple[str, np.ndarray]] = []
    for index, raw in enumerate(raw_waypoints):
        if not isinstance(raw, dict):
            raise ValueError("startup waypoint must be a mapping")
        name = str(raw.get("name", f"P{index}"))
        waypoints.append(
            (name, _vector7(raw.get("joint_rad", ()), f"startup waypoint {name}"))
        )
    return waypoints


def _move_simulation_to_ready(
    sim: D3RightArmSim,
    waypoints: list[tuple[str, np.ndarray]],
    *,
    segment_duration_s: float,
) -> np.ndarray:
    """Replay the same verified initialization path used by the real D3."""
    if not math.isfinite(segment_duration_s) or segment_duration_s <= 0.0:
        raise ValueError("startup segment duration must be finite and positive")
    current = np.asarray(sim.state().joint_position_rad, dtype=np.float64)
    print("[仿真初始化] 回放与真机相同的预备路径：")
    for name, target in waypoints:
        maximum_error_deg = math.degrees(float(np.max(np.abs(target - current))))
        if maximum_error_deg <= 0.25:
            print(f"  - {name}: 已在该路点，跳过")
            continue
        print(f"  - {name}: 移动中（最大关节变化 {maximum_error_deg:.1f}°）")
        state = sim.move_joint(
            target,
            duration_s=segment_duration_s,
            settle_s=0.10,
        )
        current = np.asarray(state.joint_position_rad, dtype=np.float64)
    final_name, final_target = waypoints[-1]
    final_error_deg = math.degrees(float(np.max(np.abs(current - final_target))))
    if final_error_deg > 3.0:
        raise RuntimeError(
            f"simulation did not reach {final_name}: maximum error {final_error_deg:.2f} deg"
        )
    print(
        f"[仿真初始化] 已到达 {final_name} 向前预备位，"
        f"最大关节误差 {final_error_deg:.2f}°"
    )
    return current


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", default="teleoperator/config/config_d3_right_live_test.yaml"
    )
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument(
        "--synthetic",
        action="store_true",
        help="generate small joint motion instead of opening the Qnbot serial port",
    )
    parser.add_argument("--duration-s", type=float, default=None)
    parser.add_argument("--control-hz", type=float, default=50.0)
    parser.add_argument(
        "--startup-segment-s",
        type=float,
        default=1.5,
        help="simulated duration of each P0..ready initialization segment",
    )
    parser.add_argument(
        "--skip-ready-pose",
        action="store_true",
        help="debug only: start from the MuJoCo default instead of P3_ready",
    )
    parser.add_argument(
        "--log",
        default=None,
        help="JSONL diagnostics path; defaults to artifacts/calibration/",
    )
    parser.add_argument(
        "--maximum-consecutive-ik-failures",
        type=int,
        default=5,
        help="pause simulated following after this many consecutive IK failures",
    )
    return parser.parse_args()


def main() -> int:
    args = _parse_args()
    if not math.isfinite(args.control_hz) or args.control_hz <= 0.0:
        raise SystemExit("--control-hz must be positive")
    if args.duration_s is not None and (
        not math.isfinite(args.duration_s) or args.duration_s <= 0.0
    ):
        raise SystemExit("--duration-s must be positive")
    if args.maximum_consecutive_ik_failures < 1:
        raise SystemExit("--maximum-consecutive-ik-failures must be positive")
    if not math.isfinite(args.startup_segment_s) or args.startup_segment_s <= 0.0:
        raise SystemExit("--startup-segment-s must be positive")

    config = load_config(args.config)
    geometry = RightArmGeometry.from_config(config["exo"]["kinematics"])
    model = QnbotRightArmKinematics(geometry)
    mapping = config["robot"]["cartesian_mapping_candidate"]
    retargeter = CartesianRetargeter(
        model,
        translation_gain=mapping["translation_gain"],
        orientation_gain=float(mapping["orientation_gain"]),
        shoulder_to_robot_rotation=np.asarray(
            mapping["shoulder_to_robot_rotation"], dtype=np.float64
        ),
    )
    velocity = np.deg2rad(
        _vector7(config["robot"]["max_velocity_deg_s"], "max_velocity_deg_s")
    )
    acceleration = np.deg2rad(
        _vector7(
            config["robot"]["max_acceleration_deg_s2"],
            "max_acceleration_deg_s2",
        )
    )
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    log_path = Path(
        args.log or f"artifacts/calibration/d3-cartesian-sim-{stamp}.jsonl"
    )
    log_path.parent.mkdir(parents=True, exist_ok=True)

    print("\n=== Qnbot FK -> D3 Cartesian IK -> MuJoCo ===")
    print("安全边界：仅读取外骨骼 USB；不导入真机 carm SDK，不连接 D3 控制器。")
    print(
        "实测长度(mm)：",
        round(geometry.upper_arm_m * 1000),
        round(geometry.forearm_m * 1000),
        round(geometry.handle_offset_m * 1000),
    )
    print(
        f"候选增益：位置 {mapping['translation_gain']}x，姿态 "
        f"{mapping['orientation_gain']}x"
    )
    if not geometry.encoder_frame_verified:
        print("[提示] 编码器轴系尚未批准用于真机；本程序只做仿真方向验证。")
    if not args.synthetic:
        print("右手或左手红键：捕获当前外骨骼/仿真参考并开始；再次按下则暂停。")
        print("蓝键不会开始数据集录制；Ctrl+C 或关闭窗口退出。")

    reader: ExoReader | None = None
    frame_count = 0
    ik_failure_count = 0
    consecutive_ik_failures = 0
    active = bool(args.synthetic)
    with D3RightArmSim(
        render=not args.no_render,
        realtime=not args.no_render,
    ) as sim:
        if not args.skip_ready_pose:
            actual = _move_simulation_to_ready(
                sim,
                _configured_startup_waypoints(config),
                segment_duration_s=args.startup_segment_s,
            )
        else:
            actual = np.asarray(sim.state().joint_position_rad, dtype=np.float64)
            print("[仿真初始化] 调试参数已跳过 P3_ready；不得据此做方向验收")
        physics_steps = max(1, round((1.0 / args.control_hz) / sim.timestep_s))
        limiter = JointVelocityAccelerationLimiter(actual, velocity, acceleration)
        previous_ik = actual.copy()
        captured_robot_pose: np.ndarray | None = None
        if args.synthetic:
            captured_robot_pose = np.asarray(sim.forward_kinematics(actual), dtype=np.float64)
            retargeter.capture(np.zeros(7), captured_robot_pose)
        else:
            reader = ExoReader(config["exo"])
            reader.open()

        started = time.monotonic()
        last_loop = started
        last_report = 0.0
        try:
            with log_path.open("w", encoding="utf-8") as log_stream:
                while sim.viewer_is_running:
                    loop_started = time.monotonic()
                    elapsed = loop_started - started
                    if args.duration_s is not None and elapsed >= args.duration_s:
                        break

                    if args.synthetic:
                        exo_right = _synthetic_exo(elapsed)
                        red_event = False
                    else:
                        frame = reader.read() if reader is not None else None
                        if frame is None:
                            sim.track_joint_steps(actual, steps=physics_steps)
                            time.sleep(max(0.0, 1.0 / args.control_hz))
                            continue
                        exo_right = np.asarray(frame["action"][7:14], dtype=np.float64)
                        red_event = bool(frame.get("red_button_event", False))

                    if red_event:
                        actual = np.asarray(sim.state().joint_position_rad, dtype=np.float64)
                        if active:
                            active = False
                            limiter.reset(actual)
                            print("\n[红键] 已暂停笛卡尔仿真跟随")
                        else:
                            captured_robot_pose = np.asarray(
                                sim.forward_kinematics(actual), dtype=np.float64
                            )
                            retargeter.capture(exo_right, captured_robot_pose)
                            previous_ik = actual.copy()
                            limiter.reset(actual)
                            consecutive_ik_failures = 0
                            active = True
                            print("\n[红键] 已捕获参考，开始笛卡尔仿真跟随")

                    dt_s = min(
                        max(loop_started - last_loop, 1.0 / args.control_hz),
                        2.0 / args.control_hz,
                    )
                    last_loop = loop_started
                    target_pose: np.ndarray | None = None
                    if active:
                        target_pose = retargeter.map(exo_right)
                        try:
                            requested = np.asarray(
                                sim.inverse_kinematics(
                                    target_pose, reference_joint_rad=previous_ik
                                ),
                                dtype=np.float64,
                            )
                            previous_ik = requested
                            consecutive_ik_failures = 0
                        except ValueError:
                            ik_failure_count += 1
                            consecutive_ik_failures += 1
                            requested = limiter.position.copy()
                            if (
                                consecutive_ik_failures
                                >= args.maximum_consecutive_ik_failures
                            ):
                                active = False
                                print(
                                    "\n[IK] 连续失败达到阈值，仿真已自动暂停；"
                                    "请回到较小动作范围后重新按红键捕获参考。"
                                )
                        command = limiter.update(requested, dt_s)
                    else:
                        command = actual.copy()
                        limiter.reset(command)

                    sim.track_joint_steps(command, steps=physics_steps)
                    actual_state = sim.state()
                    actual = np.asarray(actual_state.joint_position_rad, dtype=np.float64)
                    actual_pose = np.asarray(actual_state.flange_pose_xyz_quat, dtype=np.float64)
                    if target_pose is not None and captured_robot_pose is not None:
                        target_delta_mm = (
                            target_pose[:3] - captured_robot_pose[:3]
                        ) * 1000.0
                        position_error_mm = float(
                            np.linalg.norm(target_pose[:3] - actual_pose[:3]) * 1000.0
                        )
                        orientation_error_deg = math.degrees(
                            quaternion_angle_rad(target_pose[3:], actual_pose[3:])
                        )
                    else:
                        target_delta_mm = np.zeros(3)
                        position_error_mm = 0.0
                        orientation_error_deg = 0.0
                    record = {
                        "elapsed_s": elapsed,
                        "active": active,
                        "exo_right_joint_rad": exo_right.tolist(),
                        "target_pose_xyz_xyzw": (
                            target_pose.tolist() if target_pose is not None else None
                        ),
                        "command_joint_rad": command.tolist(),
                        "actual_joint_rad": actual.tolist(),
                        "actual_pose_xyz_xyzw": actual_pose.tolist(),
                        "target_delta_xyz_mm": target_delta_mm.tolist(),
                        "position_error_mm": position_error_mm,
                        "orientation_error_deg": orientation_error_deg,
                        "ik_failure_count": ik_failure_count,
                    }
                    log_stream.write(json.dumps(record, ensure_ascii=False) + "\n")
                    frame_count += 1

                    if loop_started - last_report >= 0.25:
                        state = "跟随" if active else "暂停"
                        print(
                            f"\r[{state}] 目标位移(mm)="
                            f"{np.round(target_delta_mm, 1).tolist()}  "
                            f"位置误差={position_error_mm:.1f}mm  "
                            f"姿态误差={orientation_error_deg:.1f}°  "
                            f"IK失败={ik_failure_count}",
                            end="",
                            flush=True,
                        )
                        last_report = loop_started
                    remaining = 1.0 / args.control_hz - (
                        time.monotonic() - loop_started
                    )
                    if remaining > 0.0:
                        time.sleep(remaining)
        except KeyboardInterrupt:
            print("\n收到 Ctrl+C，正在关闭仿真。")
        finally:
            if reader is not None:
                reader.close()

    print(f"\n日志已保存：{log_path}")
    print(f"仿真帧数：{frame_count}，IK 失败数：{ik_failure_count}")
    print("PASS: 笛卡尔可视化程序退出；未连接或控制真机。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
