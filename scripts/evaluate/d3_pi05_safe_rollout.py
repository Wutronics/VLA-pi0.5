#!/usr/bin/env python3
"""Conservative D3 right-arm pi0.5 trial. Default: configuration check only.

This is not a replacement for the physical emergency stop or a proof that the
table model matches the real scene. The live path requires explicit opt-in and
keeps the existing D3 safety adapter as the final command authority.
"""

from __future__ import annotations

import argparse
import math
import os
from pathlib import Path
import sys
import time
from typing import Callable

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from src.robots.d3 import D3TableCollisionGuard, TableCollisionConfig


TASK = "Place the paper cup in the basket on the left."
LIVE_CONFIRMATION = "I_CONFIRM_D3_PI05_POLICY_TRIAL"


class TrialRejected(RuntimeError):
    """A policy command or return route failed the early, non-latching gate."""


class EarlyWorkspaceGate:
    """Non-latching preview; the hardware adapter retains the hard/latching guard."""

    def __init__(
        self,
        guard: D3TableCollisionGuard,
        flange_fk: Callable[[np.ndarray], tuple[float, ...]],
        min_flange_x_m: float,
        joint_limits: np.ndarray,
        joint_margin_rad: float,
    ) -> None:
        self.guard = guard
        self.flange_fk = flange_fk
        self.min_flange_x_m = min_flange_x_m
        self.joint_limits = np.asarray(joint_limits, dtype=np.float64)
        self.joint_margin_rad = joint_margin_rad
        if self.joint_limits.shape != (7, 2):
            raise ValueError("expected 7 joint limit pairs")

    def check_path(self, start: np.ndarray, target: np.ndarray) -> None:
        start = np.asarray(start, dtype=np.float64)
        target = np.asarray(target, dtype=np.float64)
        if start.shape != (7,) or target.shape != (7,) or not np.isfinite(start).all() or not np.isfinite(target).all():
            raise TrialRejected("non-finite or malformed joint path")
        lower = self.joint_limits[:, 0] + self.joint_margin_rad
        upper = self.joint_limits[:, 1] - self.joint_margin_rad
        if np.any(lower >= upper) or np.any(target < lower) or np.any(target > upper):
            raise TrialRejected("target is outside the inner joint limits")
        collision = self.guard.first_path_collision(start, target)
        if collision is not None:
            raise TrialRejected(
                "early table boundary: " + ", ".join(collision.body_names)
            )
        # The cable/flange constraint is also checked along the whole path.
        count = max(5, int(math.ceil(float(np.max(np.abs(target - start))) / math.radians(2))) + 1)
        for fraction in np.linspace(0.0, 1.0, count):
            joint = start + (target - start) * float(fraction)
            pose = self.flange_fk(joint)
            if len(pose) < 3 or not math.isfinite(float(pose[0])):
                raise TrialRejected("flange FK is invalid")
            if float(pose[0]) < self.min_flange_x_m:
                raise TrialRejected("wrist-cable rear boundary")


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("teleoperator/config/config_d3_right_live_test.yaml"))
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--dataset-root", type=Path, default=Path("data/data129_2_annotated_2cam"))
    parser.add_argument("--task", default=TASK)
    parser.add_argument("--mode", choices=("check", "shadow", "execute"), default="check")
    parser.add_argument("--max-steps", type=int, default=10)
    parser.add_argument("--max-step-deg", type=float, default=1.0)
    parser.add_argument("--extra-table-margin-m", type=float, default=0.02)
    parser.add_argument("--allow-gripper", action="store_true")
    return parser.parse_args()


def _config_preflight(args: argparse.Namespace) -> tuple[dict, Path, Path]:
    config_path = args.config.resolve()
    checkpoint = args.checkpoint.resolve()
    dataset_root = args.dataset_root.resolve()
    cfg = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    robot = cfg["robot"]
    workspace = robot["workspace_guard"]
    table = workspace["table_block"]
    if not (workspace.get("enabled") and table.get("enabled") and robot["startup_trajectory"].get("enabled")):
        raise TrialRejected("startup trajectory and table/workspace guards must all be enabled")
    if robot.get("dry_run") or not robot.get("tracking_enabled"):
        raise TrialRejected("the selected config is not the validated live D3 profile")
    if robot["startup_trajectory"]["waypoints"][-1]["name"] != "P3_ready":
        raise TrialRejected("the configured startup endpoint must be P3_ready")
    if not (checkpoint / "adapter_model.safetensors").is_file():
        raise TrialRejected("a saved LoRA adapter checkpoint is required")
    if not (checkpoint / "policy_preprocessor.json").is_file():
        raise TrialRejected("checkpoint preprocessing assets are missing")
    if not (dataset_root / "meta/info.json").is_file():
        raise TrialRejected("dataset metadata is missing")
    if args.max_steps <= 0 or not (0 < args.max_step_deg <= 1.0):
        raise TrialRejected("max-steps must be positive and max-step-deg must be in (0, 1]")
    if not (0.01 <= args.extra_table_margin_m <= 0.05):
        raise TrialRejected("extra table margin must be in [0.01, 0.05] m")
    return cfg, checkpoint, dataset_root


def _load_policy(checkpoint: Path, dataset_root: Path):
    """Load the exact saved adapter and its saved normalization/tokenizer pipeline."""
    import torch
    from lerobot.configs import PreTrainedConfig
    from lerobot.datasets import LeRobotDatasetMetadata
    from lerobot.policies import make_policy, make_pre_post_processors
    from lerobot.policies.utils import prepare_observation_for_inference

    policy_cfg = PreTrainedConfig.from_pretrained(checkpoint)
    if policy_cfg.type != "pi05" or not policy_cfg.use_peft or policy_cfg.use_relative_actions:
        raise TrialRejected("checkpoint must be the absolute-action pi0.5 LoRA used for this dataset")
    policy_cfg.pretrained_path = checkpoint
    # One fresh observation per decision; never execute the default 50-step
    # open-loop queue in a scene with a nearby physical table.
    policy_cfg.n_action_steps = 1
    meta = LeRobotDatasetMetadata(repo_id="Wutronics/data129_2_annotated_2cam", root=dataset_root)
    expected_images = {"observation.images.first_person", "observation.images.right_wrist"}
    actual_images = {key for key in policy_cfg.input_features if key.startswith("observation.images.")}
    if actual_images != expected_images or policy_cfg.output_features["action"].shape != (8,):
        raise TrialRejected("checkpoint camera/action schema differs from the D3 trial contract")
    policy = make_policy(policy_cfg, ds_meta=meta)
    preprocessor, postprocessor = make_pre_post_processors(
        policy_cfg, pretrained_path=checkpoint,
        preprocessor_overrides={"device_processor": {"device": policy_cfg.device}},
    )
    policy.eval()
    policy.reset()

    def predict(state: np.ndarray, images: dict[str, np.ndarray], task: str) -> np.ndarray:
        # The saved preprocessor also lists joystick/buttons from collection.
        # Pi0.5 consumes only state, image and language; provide neutral values
        # so the saved preprocessing contract remains reproducible.
        observation = {
            "observation.state": state.astype(np.float32),
            "observation.joystick": np.zeros(6, dtype=np.float32),
            "observation.button": np.zeros(8, dtype=np.int64),
            **images,
        }
        with torch.inference_mode():
            batch = prepare_observation_for_inference(observation, torch.device(policy_cfg.device), task)
            action = postprocessor(policy.select_action(preprocessor(batch)))
        return np.asarray(action.squeeze(0).detach().cpu(), dtype=np.float64)

    return predict


def _early_guard(cfg: dict, adapter, limits: np.ndarray, extra_margin_m: float) -> EarlyWorkspaceGate:
    workspace = cfg["robot"]["workspace_guard"]
    table = workspace["table_block"]
    base_margin = float(table.get("safety_margin_m", 0.02))
    guard = D3TableCollisionGuard(TableCollisionConfig(
        near_x_m=float(table["near_x_m"]),
        top_z_m=float(table["top_z_m"]),
        safety_margin_m=base_margin + extra_margin_m,
        path_samples=int(table.get("path_samples", 5)),
        max_joint_sample_step_rad=math.radians(float(table.get("max_path_joint_step_deg", 2.0))),
    ))
    return EarlyWorkspaceGate(
        guard,
        lambda q: adapter.forward_kinematics_right(q, tool_index=int(workspace.get("flange_tool_index", 0))),
        float(workspace["min_flange_x_m"]),
        limits,
        math.radians(float(cfg["robot"].get("soft_limit_margin_deg", 2.0))),
    )


def _fresh_images(broker, names: tuple[str, ...]) -> dict[str, np.ndarray]:
    statuses = broker.status()
    images = {}
    for name in names:
        status = statuses[name]
        if not status["healthy"] or status["age_ms"] is None or status["age_ms"] > 150:
            raise TrialRejected(f"{name} camera frame is stale")
        frame = broker.get_rgb(name)
        if frame is None:
            raise TrialRejected(f"{name} camera has no frame")
        images[f"observation.images.{name}"] = frame
    return images


def _boundary_response(controller, gate: EarlyWorkspaceGate, ready: np.ndarray, reason: str) -> None:
    """Return only if the measured whole route and released gripper are safe."""
    print(f"[边界] {reason}；策略动作已截断", flush=True)
    adapter = controller._adapter
    assert adapter is not None
    try:
        snapshot = adapter.read_snapshot()
        current = np.asarray(snapshot.right_joint_position_rad, dtype=np.float64)
        gate.check_path(current, ready)
        controller.assert_return_release_ready()
        controller.return_to_collection_ready()
        print("[边界] 已沿预检路径低速返回 P3_ready；本次测试结束", flush=True)
    except Exception as exc:
        print(f"[边界] 自动回位条件不成立，保持静止：{exc}", flush=True)
        controller.stop_motion("pi05_boundary_hold")


def main() -> int:
    args = _arguments()
    cfg, checkpoint, dataset_root = _config_preflight(args)
    if args.mode == "check":
        print("PASS: 配置、P3 路点、数据元信息与 LoRA 检查点存在；未连接相机/机器人")
        return 0
    if args.mode == "execute" and os.environ.get("D3_POLICY_EXECUTE") != LIVE_CONFIRMATION:
        raise TrialRejected(f"live policy execution requires D3_POLICY_EXECUTE={LIVE_CONFIRMATION}")
    if args.mode == "execute" and "last" in checkpoint.parts:
        raise TrialRejected("live trial requires a numbered, immutable checkpoint, not checkpoints/last")
    predict = _load_policy(checkpoint, dataset_root)
    from teleoperator.dashboard.camera_broker import CameraBroker, CameraSpec
    from teleoperator.robot_impl.d3_right_robot import D3RightArmController

    names = ("first_person", "right_wrist")
    specs = [CameraSpec(**item) for item in cfg["cameras"] if item["name"] in names]
    if {spec.name for spec in specs} != set(names):
        raise TrialRejected("both trained camera viewpoints must be configured")
    broker = CameraBroker(specs)
    controller = D3RightArmController(cfg["robot"])
    try:
        shapes = broker.start()
        if set(shapes) != set(names):
            raise TrialRejected("trained camera viewpoints are unavailable")
        if args.mode == "execute":
            # Reuse the operator-verified P0->P3 startup and resume logic.
            # open() requires the existing explicit startup/teleop confirmations.
            controller.open()
            if not controller.is_at_collection_ready():
                raise TrialRejected("measured arm did not reach P3_ready")
            adapter = controller._adapter
            assert adapter is not None
            snapshot = adapter.arm_motion()
            limits = np.asarray(snapshot.right_joint_limits_rad, dtype=np.float64)
            gate = _early_guard(cfg, adapter, limits, args.extra_table_margin_m)
            ready = controller._startup_trajectory[-1][1]
            gate.check_path(np.asarray(snapshot.right_joint_position_rad), ready)
            print("[真机] 已到 P3_ready；策略仅控制右臂，实体急停须在操作员手边", flush=True)
        else:
            print("[影子] 只读两路相机；不连接 D3、不执行初始化或策略动作", flush=True)
        last_gripper_time = 0.0
        for step in range(args.max_steps):
            images = _fresh_images(broker, names)
            if args.mode == "execute":
                snapshot = adapter.read_snapshot()
                current = np.asarray(snapshot.right_joint_position_rad, dtype=np.float64)
                state = np.r_[current, adapter.read_right_gripper()]
            else:
                # Shadow mode checks model plumbing only; no robot proprioception
                # exists here. Use the recorded P3 pose, not a fabricated claim
                # that this is a live closed-loop observation.
                state = np.r_[np.asarray(cfg["robot"]["startup_trajectory"]["waypoints"][-1]["joint_rad"]),
                              float(cfg["robot"]["gripper"]["max_opening_m"])]
            action = predict(state, images, args.task)
            if action.shape != (8,) or not np.isfinite(action).all():
                raise TrialRejected("model returned a malformed or non-finite action")
            if args.mode == "shadow":
                print(f"[影子 {step + 1}] target={np.round(action, 4).tolist()}", flush=True)
                continue
            try:
                # Inspect the complete proposed move as well as the bounded
                # next step. This stops before the arm enters the early zone.
                gate.check_path(current, action[:7])
                limit = math.radians(args.max_step_deg)
                next_target = current + np.clip(action[:7] - current, -limit, limit)
                gate.check_path(current, next_target)
            except TrialRejected as exc:
                _boundary_response(controller, gate, ready, str(exc))
                return 2
            # Deliberately use the adapter's blocking point-to-point path for
            # this first policy trial. It checks fresh feedback before each
            # small move and does not require a high-rate model/track stream.
            after = adapter.move_joint(
                next_target.tolist(),
                duration_s=float(cfg["robot"].get("minimum_move_duration_s", 3.0)),
            )
            controller._latest_command = np.asarray(after.right_joint_position_rad, dtype=np.float64)
            if args.allow_gripper:
                opening = float(action[7])
                gripper_cfg = cfg["robot"]["gripper"]
                if not float(gripper_cfg["min_opening_m"]) <= opening <= float(gripper_cfg["max_opening_m"]):
                    raise TrialRejected("gripper action is outside its physical opening range")
                now = time.monotonic()
                if now - last_gripper_time >= float(gripper_cfg["min_command_interval_s"]):
                    adapter.set_right_gripper(opening, force_n=float(gripper_cfg["force_n"]))
                    controller._latest_gripper_command_m = opening
                    last_gripper_time = now
            print(f"[真机 {step + 1}] target={np.round(action, 4).tolist()}", flush=True)
        return 0
    finally:
        try:
            if controller._adapter is not None:
                controller.stop_motion("pi05_trial_exit")
        finally:
            controller.close()
            broker.close()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (TrialRejected, KeyboardInterrupt) as exc:
        print(f"[安全停止] {exc}", file=sys.stderr)
        raise SystemExit(2)
