"""CVTE D3 right-arm-only adapter for the exoskeleton recorder.

The old recorder emits absolute targets for two arms.  This controller ignores
the left target and maps only the right exoskeleton *delta* around a captured
reference onto the current D3 right-arm pose.  Capturing the reference never
moves the robot.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import sys
import time
from typing import Iterable

import numpy as np

try:
    from ..robot_base import BaseRobotController
except ImportError:  # direct execution through teleoperator/main.py
    from robot_base import BaseRobotController

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from src.robots.d3 import (
    D3TableCollisionGuard,
    D3RightArmSafetyAdapter,
    LatchedTableHazard,
    RecoverableTargetViolation,
    RightArmSafetyConfig,
    SafetyViolation,
    TableCollisionConfig,
)
from teleoperator.kinematics import (
    CartesianRetargeter,
    QnbotRightArmKinematics,
    RightArmGeometry,
    matrix_to_quaternion_xyzw,
    quaternion_angle_rad,
    quaternion_xyzw_to_matrix,
    rotation_matrix_power,
)


def _vector7(values: Iterable[float], label: str) -> np.ndarray:
    vector = np.asarray(list(values), dtype=np.float64)
    if vector.shape != (7,):
        raise ValueError(f"{label} must contain exactly 7 values")
    if not np.isfinite(vector).all():
        raise ValueError(f"{label} contains NaN or infinity")
    return vector


def _positive_vector7(value: float | Iterable[float], label: str) -> np.ndarray:
    """Accept one positive scalar or seven positive per-joint values."""
    if np.isscalar(value):
        vector = np.full(7, float(value), dtype=np.float64)
    else:
        vector = _vector7(value, label)
    if not np.isfinite(vector).all() or (vector <= 0).any():
        raise ValueError(f"{label} values must be finite and positive")
    return vector


def _nonnegative_vector7(value: float | Iterable[float], label: str) -> np.ndarray:
    """Accept one non-negative scalar or seven non-negative values."""
    if np.isscalar(value):
        vector = np.full(7, float(value), dtype=np.float64)
    else:
        vector = _vector7(value, label)
    if not np.isfinite(vector).all() or (vector < 0).any():
        raise ValueError(f"{label} values must be finite and non-negative")
    return vector


def _shortest_angular_delta(current: np.ndarray, reference: np.ndarray) -> np.ndarray:
    """Return encoder deltas in [-pi, pi), avoiding wrap-around jumps."""
    return (current - reference + math.pi) % (2.0 * math.pi) - math.pi


def _pose7(values: Iterable[float], label: str) -> np.ndarray:
    pose = np.asarray(list(values), dtype=np.float64)
    if pose.shape != (7,) or not np.isfinite(pose).all():
        raise ValueError(f"{label} must contain finite xyz + xyzw values")
    norm = float(np.linalg.norm(pose[3:]))
    if norm <= 0.0:
        raise ValueError(f"{label} contains a zero quaternion")
    pose[3:] /= norm
    return pose


def _interpolate_pose(start: np.ndarray, end: np.ndarray, fraction: float) -> np.ndarray:
    start = _pose7(start, "start pose")
    end = _pose7(end, "end pose")
    start_rotation = quaternion_xyzw_to_matrix(start[3:])
    end_rotation = quaternion_xyzw_to_matrix(end[3:])
    rotation = rotation_matrix_power(end_rotation @ start_rotation.T, fraction) @ start_rotation
    return np.concatenate(
        (start[:3] + fraction * (end[:3] - start[:3]), matrix_to_quaternion_xyzw(rotation))
    )


class D3RightArmController(BaseRobotController):
    """Right-arm-only controller with dry-run as the default mode."""

    requires_home = False
    alignment_moves_robot = False
    EXECUTE_CONFIRMATION = "I_UNDERSTAND_D3_RIGHT_ARM_ONLY"
    STARTUP_POSE_CONFIRMATION = "I_CONFIRM_D3_RIGHT_STARTUP_POSE"
    STARTUP_TRAJECTORY_CONFIRMATION = "I_CONFIRM_D3_RIGHT_STARTUP_TRAJECTORY"
    CARTESIAN_TEST_CONFIRMATION = "I_CONFIRM_D3_CARTESIAN_SIM_VALIDATED"

    def __init__(self, robot_cfg: dict):
        self.cfg = dict(robot_cfg)
        self.dry_run = bool(self.cfg.get("dry_run", True))
        legacy_step_deg = float(self.cfg.get("max_joint_step_deg", 1.0))
        self._max_command_step_rad = math.radians(
            float(self.cfg.get("max_command_step_deg", legacy_step_deg))
        )
        self._max_feedback_error_rad = np.deg2rad(
            _positive_vector7(
                self.cfg.get("max_feedback_error_deg", legacy_step_deg),
                "max_feedback_error_deg",
            )
        )
        if (
            not math.isfinite(self._max_command_step_rad)
            or self._max_command_step_rad <= 0
        ):
            raise ValueError("max_command_step_deg must be finite and positive")
        if (
            not np.isfinite(self._max_feedback_error_rad).all()
            or (self._max_feedback_error_rad <= 0).any()
        ):
            raise ValueError("max_feedback_error_deg must be finite and positive")
        configured_soft_lead = self.cfg.get("feedback_lead_soft_deg")
        if configured_soft_lead is None:
            self._feedback_lead_soft_rad = self._max_feedback_error_rad * 0.65
        else:
            self._feedback_lead_soft_rad = np.deg2rad(
                _positive_vector7(
                    configured_soft_lead, "feedback_lead_soft_deg"
                )
            )
        if (self._feedback_lead_soft_rad >= self._max_feedback_error_rad).any():
            raise ValueError(
                "feedback_lead_soft_deg must be smaller than max_feedback_error_deg"
            )
        self._max_velocity_rad_s = np.deg2rad(
            _positive_vector7(self.cfg.get("max_velocity_deg_s", 5.0), "max_velocity_deg_s")
        )
        self._max_acceleration_rad_s2 = np.deg2rad(
            _positive_vector7(
                self.cfg.get("max_acceleration_deg_s2", 20.0),
                "max_acceleration_deg_s2",
            )
        )
        configured_excursion = self.cfg.get("max_reference_delta_deg")
        self._max_reference_delta_rad: np.ndarray | None = None
        if configured_excursion is not None:
            self._max_reference_delta_rad = np.deg2rad(
                _positive_vector7(configured_excursion, "max_reference_delta_deg")
            )
        mapping = self.cfg.get("relative_mapping", {})
        self._indices = np.asarray(mapping.get("exo_indices", list(range(7))), dtype=int)
        self._sign = _vector7(mapping.get("sign", [1.0] * 7), "relative_mapping.sign")
        self._gain = _vector7(mapping.get("gain", [1.0] * 7), "relative_mapping.gain")
        if self._indices.shape != (7,) or sorted(self._indices.tolist()) != list(range(7)):
            raise ValueError("relative_mapping.exo_indices must be a permutation of 0..6")
        if (self._gain <= 0).any():
            raise ValueError("relative_mapping.gain values must be positive")
        if not np.isin(self._sign, [-1.0, 1.0]).all():
            raise ValueError("relative_mapping.sign values must be +1 or -1")

        cartesian = dict(self.cfg.get("cartesian_mapping_candidate", {}))
        self.uses_raw_right_exoskeleton = bool(cartesian.get("control_enabled", False))
        self._cartesian_retargeter: CartesianRetargeter | None = None
        self._cartesian_pose_target: np.ndarray | None = None
        self._cartesian_robot_reference_pose: np.ndarray | None = None
        self._cartesian_last_rejection_report = 0.0
        if self.uses_raw_right_exoskeleton:
            geometry = RightArmGeometry.from_config(self.cfg.get("exo_kinematics", {}))
            self._cartesian_retargeter = CartesianRetargeter(
                QnbotRightArmKinematics(geometry),
                translation_gain=cartesian.get("translation_gain", 1.0),
                orientation_gain=float(cartesian.get("orientation_gain", 1.0)),
                shoulder_to_robot_rotation=np.asarray(
                    cartesian.get("shoulder_to_robot_rotation", np.eye(3)),
                    dtype=np.float64,
                ),
            )
        runtime = dict(cartesian.get("runtime", {}))
        self._cartesian_max_translation_speed_m_s = float(
            runtime.get("maximum_translation_speed_m_s", 0.15)
        )
        self._cartesian_max_orientation_speed_rad_s = math.radians(
            float(runtime.get("maximum_orientation_speed_deg_s", 30.0))
        )
        self._cartesian_line_search_fractions = tuple(
            float(value)
            for value in runtime.get(
                "line_search_fractions", [1.0, 0.5, 0.25, 0.125, 0.0625]
            )
        )
        reference_translation_limit = runtime.get("maximum_reference_translation_m")
        self._cartesian_max_reference_translation_m = (
            None
            if reference_translation_limit is None
            else float(reference_translation_limit)
        )
        reference_orientation_limit = runtime.get("maximum_reference_orientation_deg")
        self._cartesian_max_reference_orientation_rad = (
            None
            if reference_orientation_limit is None
            else math.radians(float(reference_orientation_limit))
        )
        acceptance = dict(cartesian.get("acceptance", {}))
        self._cartesian_max_ik_step_rad = math.radians(
            float(acceptance.get("maximum_joint_step_deg", 6.0))
        )
        self._cartesian_max_position_error_m = float(
            acceptance.get("maximum_position_reconstruction_error_m", 0.035)
        )
        self._cartesian_max_orientation_error_rad = math.radians(
            float(acceptance.get("maximum_orientation_reconstruction_error_deg", 2.0))
        )
        if self.uses_raw_right_exoskeleton and (
            self._cartesian_max_translation_speed_m_s <= 0.0
            or self._cartesian_max_orientation_speed_rad_s <= 0.0
            or (
                self._cartesian_max_reference_translation_m is not None
                and self._cartesian_max_reference_translation_m <= 0.0
            )
            or (
                self._cartesian_max_reference_orientation_rad is not None
                and self._cartesian_max_reference_orientation_rad <= 0.0
            )
            or not self._cartesian_line_search_fractions
            or any(
                not 0.0 < fraction <= 1.0
                for fraction in self._cartesian_line_search_fractions
            )
        ):
            raise ValueError("Cartesian runtime limits must be positive and fractions in (0, 1]")

        configured_limits = self.cfg.get("joint_limits_rad")
        self._joint_limits: np.ndarray | None = None
        self._soft_joint_limits: np.ndarray | None = None
        self._soft_limit_margin_rad = np.deg2rad(
            _nonnegative_vector7(
                self.cfg.get("soft_limit_margin_deg", 0.0),
                "soft_limit_margin_deg",
            )
        )
        if configured_limits is not None:
            limits = np.asarray(configured_limits, dtype=np.float64)
            if limits.shape != (7, 2) or not np.isfinite(limits).all():
                raise ValueError("joint_limits_rad must contain seven finite [min, max] pairs")
            if (limits[:, 0] >= limits[:, 1]).any():
                raise ValueError("joint_limits_rad contains an invalid interval")
            self._joint_limits = limits
            soft_limits = limits.copy()
            soft_limits[:, 0] += self._soft_limit_margin_rad
            soft_limits[:, 1] -= self._soft_limit_margin_rad
            if (soft_limits[:, 0] >= soft_limits[:, 1]).any():
                raise ValueError("soft_limit_margin_deg collapses a joint interval")
            self._soft_joint_limits = soft_limits

        startup_pose = dict(self.cfg.get("startup_pose", {}))
        self._startup_pose_enabled = bool(startup_pose.get("enabled", False))
        self._startup_pose_target: np.ndarray | None = None
        if self._startup_pose_enabled:
            self._startup_pose_target = _vector7(
                startup_pose.get("target_joint_rad", ()), "startup_pose.target_joint_rad"
            )
            if self._joint_limits is not None and (
                (self._startup_pose_target < self._joint_limits[:, 0])
                | (self._startup_pose_target > self._joint_limits[:, 1])
            ).any():
                raise ValueError("startup_pose.target_joint_rad is outside joint_limits_rad")
        self._startup_pose_frequency_hz = float(startup_pose.get("frequency_hz", 30.0))
        self._startup_pose_timeout_s = float(startup_pose.get("timeout_s", 20.0))
        self._startup_pose_tolerance_rad = math.radians(
            float(startup_pose.get("tolerance_deg", 3.0))
        )
        self._startup_pose_max_step_rad = math.radians(
            float(startup_pose.get("max_command_step_deg", 1.0))
        )
        self._startup_pose_max_velocity_rad_s = np.deg2rad(
            _positive_vector7(
                startup_pose.get("max_velocity_deg_s", 15.0),
                "startup_pose.max_velocity_deg_s",
            )
        )
        self._startup_pose_max_acceleration_rad_s2 = np.deg2rad(
            _positive_vector7(
                startup_pose.get("max_acceleration_deg_s2", 45.0),
                "startup_pose.max_acceleration_deg_s2",
            )
        )
        if (
            not math.isfinite(self._startup_pose_frequency_hz)
            or self._startup_pose_frequency_hz <= 0
            or not math.isfinite(self._startup_pose_timeout_s)
            or self._startup_pose_timeout_s <= 0
            or not math.isfinite(self._startup_pose_tolerance_rad)
            or self._startup_pose_tolerance_rad <= 0
            or not math.isfinite(self._startup_pose_max_step_rad)
            or self._startup_pose_max_step_rad <= 0
        ):
            raise ValueError("startup_pose timing and limits must be finite and positive")

        workspace_guard = dict(self.cfg.get("workspace_guard", {}))
        self._workspace_guard_enabled = bool(workspace_guard.get("enabled", False))
        self._min_flange_x_m: float | None = None
        if self._workspace_guard_enabled:
            self._min_flange_x_m = float(workspace_guard.get("min_flange_x_m", 0.0))
            if not math.isfinite(self._min_flange_x_m):
                raise ValueError("workspace_guard.min_flange_x_m must be finite")
        self._flange_tool_index = int(workspace_guard.get("flange_tool_index", 0))
        if self._flange_tool_index < 0:
            raise ValueError("workspace_guard.flange_tool_index must be non-negative")
        table_block = dict(workspace_guard.get("table_block", {}))
        self._table_collision_config: TableCollisionConfig | None = None
        if self._workspace_guard_enabled and bool(table_block.get("enabled", False)):
            self._table_collision_config = TableCollisionConfig(
                near_x_m=float(table_block["near_x_m"]),
                top_z_m=float(table_block["top_z_m"]),
                safety_margin_m=float(table_block.get("safety_margin_m", 0.02)),
                path_samples=int(table_block.get("path_samples", 5)),
                max_joint_sample_step_rad=math.radians(
                    float(table_block.get("max_path_joint_step_deg", 2.0))
                ),
            )

        startup_trajectory = dict(self.cfg.get("startup_trajectory", {}))
        self._startup_trajectory_enabled = bool(startup_trajectory.get("enabled", False))
        self._startup_trajectory: list[tuple[str, np.ndarray]] = []
        if self._startup_pose_enabled and self._startup_trajectory_enabled:
            raise ValueError("enable only one of startup_pose or startup_trajectory")
        if self._startup_trajectory_enabled:
            raw_waypoints = startup_trajectory.get("waypoints", [])
            if not isinstance(raw_waypoints, list) or len(raw_waypoints) < 2:
                raise ValueError("startup_trajectory.waypoints must contain at least start and end")
            names: set[str] = set()
            for index, raw_waypoint in enumerate(raw_waypoints):
                if not isinstance(raw_waypoint, dict):
                    raise ValueError("each startup trajectory waypoint must be a mapping")
                name = str(raw_waypoint.get("name", f"P{index}"))
                if not name or name in names:
                    raise ValueError("startup trajectory waypoint names must be unique")
                names.add(name)
                target = _vector7(
                    raw_waypoint.get("joint_rad", ()),
                    f"startup_trajectory.waypoints[{index}].joint_rad",
                )
                if self._joint_limits is not None and (
                    (target < self._joint_limits[:, 0]) | (target > self._joint_limits[:, 1])
                ).any():
                    raise ValueError(f"startup trajectory waypoint {name} is outside joint_limits_rad")
                self._startup_trajectory.append((name, target))
        self._startup_trajectory_frequency_hz = float(
            startup_trajectory.get("frequency_hz", 30.0)
        )
        self._startup_trajectory_timeout_s = float(
            startup_trajectory.get("segment_timeout_s", 15.0)
        )
        self._startup_trajectory_tolerance_rad = math.radians(
            float(startup_trajectory.get("waypoint_tolerance_deg", 3.0))
        )
        self._startup_trajectory_start_tolerance_rad = math.radians(
            float(startup_trajectory.get("start_tolerance_deg", 3.0))
        )
        resume_j1_percent_range = np.asarray(
            startup_trajectory.get("resume_j1_percent_range", [40.0, 60.0]),
            dtype=np.float64,
        )
        if resume_j1_percent_range.shape != (2,) or not np.isfinite(resume_j1_percent_range).all():
            raise ValueError("startup_trajectory.resume_j1_percent_range must be [min, max]")
        if not 0.0 <= resume_j1_percent_range[0] <= resume_j1_percent_range[1] <= 100.0:
            raise ValueError("startup_trajectory.resume_j1_percent_range must be within 0..100")
        self._startup_trajectory_resume_j1_percent_range = resume_j1_percent_range
        self._startup_trajectory_resume_j4_max_percent = float(
            startup_trajectory.get("resume_j4_max_percent", 20.0)
        )
        self._startup_trajectory_max_step_rad = math.radians(
            float(startup_trajectory.get("max_command_step_deg", 1.0))
        )
        self._startup_trajectory_max_velocity_rad_s = np.deg2rad(
            _positive_vector7(
                startup_trajectory.get("max_velocity_deg_s", 10.0),
                "startup_trajectory.max_velocity_deg_s",
            )
        )
        self._startup_trajectory_max_acceleration_rad_s2 = np.deg2rad(
            _positive_vector7(
                startup_trajectory.get("max_acceleration_deg_s2", 30.0),
                "startup_trajectory.max_acceleration_deg_s2",
            )
        )
        if self._startup_trajectory_enabled and (
            not math.isfinite(self._startup_trajectory_frequency_hz)
            or self._startup_trajectory_frequency_hz <= 0
            or not math.isfinite(self._startup_trajectory_timeout_s)
            or self._startup_trajectory_timeout_s <= 0
            or not math.isfinite(self._startup_trajectory_tolerance_rad)
            or self._startup_trajectory_tolerance_rad <= 0
            or not math.isfinite(self._startup_trajectory_start_tolerance_rad)
            or self._startup_trajectory_start_tolerance_rad <= 0
            or not math.isfinite(self._startup_trajectory_resume_j4_max_percent)
            or not 0.0 <= self._startup_trajectory_resume_j4_max_percent <= 100.0
            or not math.isfinite(self._startup_trajectory_max_step_rad)
            or self._startup_trajectory_max_step_rad <= 0
        ):
            raise ValueError(
                "startup trajectory timing and limits must be finite and positive; "
                "resume gate values must be within their configured ranges"
            )

        self._adapter: D3RightArmSafetyAdapter | None = None
        self._exo_reference: np.ndarray | None = None
        self._robot_reference: np.ndarray | None = None
        self._latest_command = np.zeros(7, dtype=np.float64)
        self._dry_state = np.zeros(7, dtype=np.float64)
        self._latest_velocity = np.zeros(7, dtype=np.float64)
        self._last_command_time: float | None = None
        self._last_limit_dt_s = 1.0 / float(
            self.cfg.get("stream_frequency_hz", 10.0)
        )
        self._last_rate_limit_report = 0.0
        self._last_soft_limit_report = 0.0
        self._last_recoverable_rejection_report = 0.0
        self._soft_limit_active_joints: tuple[int, ...] = ()
        self._recoverable_target_hold = False

        gripper = dict(self.cfg.get("gripper", {}))
        self._gripper_enabled = bool(gripper.get("enabled", False))
        self._gripper_input_index = int(gripper.get("joystick_index", 5))
        self._gripper_input_min = float(gripper.get("input_min", 512.0))
        self._gripper_input_max = float(gripper.get("input_max", 3584.0))
        self._gripper_min_m = float(gripper.get("min_opening_m", 0.0))
        self._gripper_max_m = float(gripper.get("max_opening_m", 0.077))
        self._gripper_feedback_tolerance_m = float(
            gripper.get("feedback_tolerance_m", 0.0001)
        )
        self._gripper_max_delta_m = float(gripper.get("max_delta_m", 0.060))
        self._gripper_force_n = float(gripper.get("force_n", 3.0))
        self._gripper_max_force_n = float(gripper.get("max_force_n", 10.0))
        self._gripper_min_delta_m = float(gripper.get("min_command_delta_m", 0.0005))
        self._gripper_min_interval_s = float(gripper.get("min_command_interval_s", 0.10))
        self._gripper_close_on_trigger = bool(gripper.get("close_on_trigger", True))
        if self._gripper_enabled:
            if self._gripper_input_index < 0:
                raise ValueError("gripper.joystick_index must be non-negative")
            if not self._gripper_input_min < self._gripper_input_max:
                raise ValueError("gripper input_min must be smaller than input_max")
            if not 0.0 <= self._gripper_min_m < self._gripper_max_m <= 0.077:
                raise ValueError("gripper opening bounds must be within [0, 0.077] m")
            if (
                not math.isfinite(self._gripper_feedback_tolerance_m)
                or not 0.0 <= self._gripper_feedback_tolerance_m <= 0.001
            ):
                raise ValueError("gripper feedback_tolerance_m must be within [0, 0.001]")
            if not 0.0 < self._gripper_max_delta_m <= self._gripper_max_m - self._gripper_min_m:
                raise ValueError("gripper max_delta_m must fit within opening bounds")
            if not 0.0 < self._gripper_force_n <= self._gripper_max_force_n:
                raise ValueError("gripper force_n must be within (0, max_force_n]")
            if not math.isfinite(self._gripper_max_force_n) or self._gripper_max_force_n <= 0.0:
                raise ValueError("gripper max_force_n must be finite and positive")
            if self._gripper_min_delta_m < 0.0 or self._gripper_min_interval_s <= 0.0:
                raise ValueError("gripper command thresholds must be non-negative/positive")
        self._gripper_reference_input: float | None = None
        self._gripper_reference_m: float | None = None
        self._latest_gripper_command_m = float(
            gripper.get("dry_run_initial_opening_m", self._gripper_max_m)
        )
        self._last_gripper_command_time: float | None = None

    def _selected_exo(self, right_target: Iterable[float]) -> np.ndarray:
        return _vector7(right_target, "right exoskeleton target")[self._indices]

    def open(self, speed=10) -> bool:
        del speed  # D3 speed is configured and verified on the pendant.
        if self.dry_run:
            print("[D3] DRY RUN：不连接控制器、不发送运动命令")
            if self._startup_trajectory_enabled:
                self._dry_state = self._startup_trajectory[-1][1].copy()
                self._latest_command = self._dry_state.copy()
                print("[D3] DRY RUN：已设置右臂示教初始化轨迹终点，不发送运动命令")
            elif self._startup_pose_enabled and self._startup_pose_target is not None:
                self._dry_state = self._startup_pose_target.copy()
                self._latest_command = self._startup_pose_target.copy()
                print("[D3] DRY RUN：已设置右臂启动预备位姿，不发送运动命令")
            return True

        if not self.cfg.get("mapping_verified", False):
            raise SafetyViolation("D3 joint mapping has not been marked as verified")
        if not self.cfg.get("tracking_enabled", False):
            raise SafetyViolation("D3 tracking is disabled in config")
        if not self.cfg.get("global_task_stop_verified", False):
            raise SafetyViolation("D3 task_stop path has not been marked as verified")
        if os.environ.get("D3_TELEOP_EXECUTE") != self.EXECUTE_CONFIRMATION:
            raise SafetyViolation(
                "set D3_TELEOP_EXECUTE=I_UNDERSTAND_D3_RIGHT_ARM_ONLY for live teleoperation"
            )
        if (
            self.uses_raw_right_exoskeleton
            and os.environ.get("D3_CARTESIAN_TEST_EXECUTE")
            != self.CARTESIAN_TEST_CONFIRMATION
        ):
            raise SafetyViolation(
                "Cartesian hardware test is selected; set "
                "D3_CARTESIAN_TEST_EXECUTE=I_CONFIRM_D3_CARTESIAN_SIM_VALIDATED"
            )
        address_env = self.cfg.get("address_env", "D3_CONTROLLER_ADDRESS")
        address = os.environ.get(address_env)
        if not address:
            raise SafetyViolation(f"controller address environment variable {address_env} is unset")

        table_collision_guard = (
            D3TableCollisionGuard(self._table_collision_config)
            if self._table_collision_config is not None
            else None
        )
        latch_path = Path(
            self.cfg.get("table_hazard_latch_path", "artifacts/safety/d3_right_table_lockout.json")
        )
        if not latch_path.is_absolute():
            latch_path = REPO_ROOT / latch_path
        if table_collision_guard is not None and latch_path.exists():
            raise LatchedTableHazard(
                f"D3 table hazard lockout is active at {latch_path}; "
                "this collector will not connect or move until supervised recovery is complete"
            )
        safety = RightArmSafetyConfig(
            max_joint_step_rad=tuple(self._max_feedback_error_rad.tolist()),
            soft_joint_step_rad=tuple(self._feedback_lead_soft_rad.tolist()),
            minimum_move_duration_s=float(self.cfg.get("minimum_move_duration_s", 3.0)),
            tracking_enabled=True,
            stale_command_timeout_s=float(self.cfg.get("stale_command_timeout_ms", 250)) / 1000.0,
            tracking_status_interval_s=float(
                self.cfg.get("tracking_status_interval_ms", 200)
            ) / 1000.0,
            global_task_stop_verified=True,
            max_gripper_force_n=self._gripper_max_force_n,
            min_flange_x_m=self._min_flange_x_m,
            flange_tool_index=self._flange_tool_index,
            table_collision_guard=table_collision_guard,
            table_hazard_latch_path=latch_path if table_collision_guard is not None else None,
            log_path=Path(self.cfg.get("command_log_path", "artifacts/evaluation/d3-teleop.jsonl")),
        )
        self._adapter = D3RightArmSafetyAdapter.from_carm(
            address,
            port=int(self.cfg.get("port", 8090)),
            timeout=float(self.cfg.get("timeout_s", 1.0)),
            config=safety,
        )
        snapshot = self._adapter.arm_motion()
        self._latest_command = np.asarray(snapshot.right_joint_position_rad, dtype=np.float64)
        self._latest_velocity.fill(0.0)
        self._last_command_time = None
        if self._gripper_enabled:
            opening_m = self._adapter.read_right_gripper()
            if not self._gripper_feedback_in_bounds(opening_m):
                raise SafetyViolation("right gripper feedback is outside configured opening bounds")
            # The controller reports a fully-open 77 mm gripper as
            # 0.077000439 m.  Accept this measurement-scale rounding, then
            # retain a command that lies exactly in the configured interval.
            self._latest_gripper_command_m = float(
                np.clip(opening_m, self._gripper_min_m, self._gripper_max_m)
            )
        if self._startup_pose_enabled:
            self._move_to_startup_pose()
        elif self._startup_trajectory_enabled:
            self._move_along_startup_trajectory()
        return True

    def close(self):
        if self._adapter is not None:
            self._adapter.close()
            self._adapter = None

    def _gripper_feedback_in_bounds(self, opening_m: float) -> bool:
        return (
            math.isfinite(opening_m)
            and self._gripper_min_m - self._gripper_feedback_tolerance_m
            <= opening_m
            <= self._gripper_max_m + self._gripper_feedback_tolerance_m
        )

    def align_for_teleop(self, left_target, right_target, duration, frequency):
        del left_target, duration, frequency
        self._exo_reference = self._selected_exo(right_target)
        if self._adapter is None:
            self._robot_reference = self._dry_state.copy()
        else:
            # A previous red-button stop disarms the adapter.  Re-entering
            # teleoperation must therefore repeat the live state preflight.
            snapshot = self._adapter.arm_motion()
            self._robot_reference = np.asarray(snapshot.right_joint_position_rad, dtype=np.float64)
        self._latest_command = self._robot_reference.copy()
        self._latest_velocity.fill(0.0)
        self._last_command_time = None
        self._soft_limit_active_joints = ()
        self._recoverable_target_hold = False
        self._gripper_reference_input = None
        self._gripper_reference_m = None
        self._last_gripper_command_time = None
        if self.uses_raw_right_exoskeleton:
            if self._adapter is None or self._cartesian_retargeter is None:
                raise SafetyViolation("Cartesian live mapping requires a connected D3 adapter")
            robot_pose = np.asarray(
                self._adapter.forward_kinematics_right(
                    self._robot_reference, tool_index=self._flange_tool_index
                ),
                dtype=np.float64,
            )
            self._cartesian_retargeter.capture(self._exo_reference, robot_pose)
            self._cartesian_pose_target = robot_pose.copy()
            self._cartesian_robot_reference_pose = robot_pose.copy()
            if (
                self._cartesian_max_reference_translation_m is None
                and self._cartesian_max_reference_orientation_rad is None
            ):
                print(
                    "[D3] 已捕获笛卡尔参考姿态；未设置参考点局部幅度限制，"
                    "实体禁区/关节软限位继续生效；机器人未运动"
                )
            else:
                translation_text = (
                    "不限"
                    if self._cartesian_max_reference_translation_m is None
                    else f"{self._cartesian_max_reference_translation_m * 100:.0f} cm"
                )
                orientation_text = (
                    "不限"
                    if self._cartesian_max_reference_orientation_rad is None
                    else f"{math.degrees(self._cartesian_max_reference_orientation_rad):.0f}°"
                )
                print(
                    "[D3] 已捕获笛卡尔参考姿态；真机试验范围限制为 "
                    f"{translation_text} / {orientation_text}；机器人未运动"
                )
        else:
            print("[D3] 已捕获相对映射参考姿态；机器人未运动")

    def _gripper_trigger_normalized(self, joystick: Iterable[float]) -> float:
        values = np.asarray(list(joystick), dtype=np.float64)
        if values.ndim != 1 or len(values) <= self._gripper_input_index:
            raise SafetyViolation("gripper joystick input is unavailable")
        raw = float(values[self._gripper_input_index])
        if not math.isfinite(raw):
            raise SafetyViolation("gripper joystick input is not finite")
        return float(np.clip(
            (raw - self._gripper_input_min)
            / (self._gripper_input_max - self._gripper_input_min),
            0.0,
            1.0,
        ))

    def capture_gripper_reference(self, joystick: np.ndarray) -> None:
        """Record the trigger state at teleoperation entry without moving the gripper."""
        if not self._gripper_enabled:
            return
        trigger = self._gripper_trigger_normalized(joystick)
        if self._adapter is None:
            opening_m = self._latest_gripper_command_m
        else:
            opening_m = self._adapter.read_right_gripper()
        self._gripper_reference_input = trigger
        self._gripper_reference_m = float(opening_m)
        self._latest_gripper_command_m = float(opening_m)
        self._last_gripper_command_time = None
        print("[D3] 已捕获右夹爪/扳机参考值；夹爪未运动")

    def set_gripper_input(self, joystick: np.ndarray) -> None:
        """Map right-trigger travel directly to a bounded gripper opening.

        A released trigger always maps to ``max_opening_m`` and a fully
        pressed trigger to ``min_opening_m`` when ``close_on_trigger`` is
        enabled.  This must not depend on the opening present when teleop was
        entered: otherwise entering while the gripper is closed makes a
        released trigger keep commanding it closed.
        """
        if not self._gripper_enabled:
            return
        if self._gripper_reference_input is None or self._gripper_reference_m is None:
            self.capture_gripper_reference(joystick)
            return
        trigger = self._gripper_trigger_normalized(joystick)
        close_fraction = trigger if self._gripper_close_on_trigger else 1.0 - trigger
        target_m = float(np.clip(
            self._gripper_max_m
            - close_fraction * (self._gripper_max_m - self._gripper_min_m),
            self._gripper_min_m,
            self._gripper_max_m,
        ))
        now = time.monotonic()
        recently_sent = (
            self._last_gripper_command_time is not None
            and now - self._last_gripper_command_time < self._gripper_min_interval_s
        )
        if (
            abs(target_m - self._latest_gripper_command_m) < self._gripper_min_delta_m
            or recently_sent
        ):
            return
        if self._adapter is not None:
            self._adapter.set_right_gripper(target_m, force_n=self._gripper_force_n)
        self._latest_gripper_command_m = target_m
        self._last_gripper_command_time = now

    def _map_target(self, right_target: Iterable[float]) -> np.ndarray:
        if self._exo_reference is None or self._robot_reference is None:
            raise SafetyViolation("capture a D3/exoskeleton reference before teleoperation")
        exo = self._selected_exo(right_target)
        if self.uses_raw_right_exoskeleton:
            return self._map_cartesian_target(exo)
        delta = _shortest_angular_delta(exo, self._exo_reference)
        mapped_delta = delta * self._sign * self._gain
        if self._max_reference_delta_rad is not None:
            mapped_delta = np.clip(
                mapped_delta,
                -self._max_reference_delta_rad,
                self._max_reference_delta_rad,
            )
        requested = self._robot_reference + mapped_delta
        self._soft_limit_active_joints = ()
        if self._soft_joint_limits is not None:
            limited = np.clip(
                requested,
                self._soft_joint_limits[:, 0],
                self._soft_joint_limits[:, 1],
            )
            active = np.flatnonzero(np.abs(limited - requested) > 1e-12)
            self._soft_limit_active_joints = tuple(int(joint) for joint in active)
            if len(active):
                now = time.monotonic()
                if now - self._last_soft_limit_report >= 1.0:
                    joints = ", ".join(f"J{joint + 1}" for joint in active)
                    print(f"[D3] 软限位已生效：{joints}；保持在厂商硬限位内")
                    self._last_soft_limit_report = now
            requested = limited
        return requested

    def _map_cartesian_target(self, exo: np.ndarray) -> np.ndarray:
        """Return the longest locally safe IK step, or hold the last command."""
        if (
            self._adapter is None
            or self._cartesian_retargeter is None
            or self._cartesian_pose_target is None
            or self._cartesian_robot_reference_pose is None
        ):
            raise SafetyViolation("capture a Cartesian D3/exoskeleton reference first")

        desired = _pose7(self._cartesian_retargeter.map(exo), "Cartesian target")
        reference_pose = self._cartesian_robot_reference_pose
        translation = desired[:3] - reference_pose[:3]
        distance = float(np.linalg.norm(translation))
        if (
            self._cartesian_max_reference_translation_m is not None
            and distance > self._cartesian_max_reference_translation_m
        ):
            desired[:3] = reference_pose[:3] + translation * (
                self._cartesian_max_reference_translation_m / distance
            )
        reference_rotation = quaternion_xyzw_to_matrix(reference_pose[3:])
        desired_rotation = quaternion_xyzw_to_matrix(desired[3:])
        orientation_distance = quaternion_angle_rad(reference_pose[3:], desired[3:])
        if (
            self._cartesian_max_reference_orientation_rad is not None
            and orientation_distance > self._cartesian_max_reference_orientation_rad
        ):
            desired_rotation = (
                rotation_matrix_power(
                    desired_rotation @ reference_rotation.T,
                    self._cartesian_max_reference_orientation_rad / orientation_distance,
                )
                @ reference_rotation
            )
            desired[3:] = matrix_to_quaternion_xyzw(desired_rotation)

        dt_s = min(max(self._last_limit_dt_s, 0.001), 0.05)
        current_pose = self._cartesian_pose_target
        position_delta = desired[:3] - current_pose[:3]
        position_distance = float(np.linalg.norm(position_delta))
        position_fraction = 1.0 if position_distance <= 0.0 else min(
            1.0,
            self._cartesian_max_translation_speed_m_s * dt_s / position_distance,
        )
        orientation_distance = quaternion_angle_rad(current_pose[3:], desired[3:])
        orientation_fraction = 1.0 if orientation_distance <= 0.0 else min(
            1.0,
            self._cartesian_max_orientation_speed_rad_s * dt_s / orientation_distance,
        )
        stepped = current_pose.copy()
        stepped[:3] += position_fraction * position_delta
        stepped_rotation = (
            rotation_matrix_power(
                quaternion_xyzw_to_matrix(desired[3:])
                @ quaternion_xyzw_to_matrix(current_pose[3:]).T,
                orientation_fraction,
            )
            @ quaternion_xyzw_to_matrix(current_pose[3:])
        )
        stepped[3:] = matrix_to_quaternion_xyzw(stepped_rotation)

        last_reason = "no IK candidate"
        for fraction in self._cartesian_line_search_fractions:
            candidate_pose = _interpolate_pose(current_pose, stepped, fraction)
            try:
                candidate = np.asarray(
                    self._adapter.inverse_kinematics_right(
                        candidate_pose,
                        self._latest_command,
                        tool_index=self._flange_tool_index,
                    ),
                    dtype=np.float64,
                )
                maximum_step = float(np.max(np.abs(candidate - self._latest_command)))
                if maximum_step > self._cartesian_max_ik_step_rad:
                    raise RecoverableTargetViolation(
                        f"IK branch step {math.degrees(maximum_step):.2f}° exceeds "
                        f"{math.degrees(self._cartesian_max_ik_step_rad):.2f}°"
                    )
                if self._soft_joint_limits is not None:
                    outside = np.flatnonzero(
                        (candidate < self._soft_joint_limits[:, 0])
                        | (candidate > self._soft_joint_limits[:, 1])
                    )
                    if outside.size:
                        raise RecoverableTargetViolation(
                            f"IK candidate entered J{int(outside[0])} soft limit"
                        )
                solved_pose = np.asarray(
                    self._adapter.forward_kinematics_right(
                        candidate, tool_index=self._flange_tool_index
                    ),
                    dtype=np.float64,
                )
                position_error = float(np.linalg.norm(solved_pose[:3] - candidate_pose[:3]))
                orientation_error = quaternion_angle_rad(solved_pose[3:], candidate_pose[3:])
                if position_error > self._cartesian_max_position_error_m:
                    raise RecoverableTargetViolation(
                        f"IK FK position residual {position_error * 1000:.1f} mm"
                    )
                if orientation_error > self._cartesian_max_orientation_error_rad:
                    raise RecoverableTargetViolation(
                        f"IK FK orientation residual {math.degrees(orientation_error):.2f}°"
                    )
                # Do not duplicate the expensive full-mesh path check here.
                # The acceleration/velocity limiter below can change the
                # joint-space path anyway, so D3RightArmSafetyAdapter checks
                # the final limited target immediately before transmission.
                self._cartesian_pose_target = candidate_pose
                self._soft_limit_active_joints = ()
                self._recoverable_target_hold = False
                return candidate
            except RecoverableTargetViolation as exc:
                last_reason = str(exc)

        now = time.monotonic()
        if now - self._cartesian_last_rejection_report >= 1.0:
            print(f"[D3] 笛卡尔目标到达安全边界，保持最后位置：{last_reason}")
            self._cartesian_last_rejection_report = now
        self._recoverable_target_hold = True
        return self._latest_command.copy()

    def _limit_target(
        self,
        requested: np.ndarray,
        now: float,
        *,
        max_command_step_rad: float | None = None,
        max_velocity_rad_s: np.ndarray | None = None,
        max_acceleration_rad_s2: np.ndarray | None = None,
        initial_frequency_hz: float | None = None,
    ) -> np.ndarray:
        """Apply acceleration, velocity, and per-command displacement limits."""
        if self._last_command_time is None:
            # Use the configured stream period for the first command instead
            # of an arbitrarily small wall-clock interval.
            dt_s = 1.0 / float(
                initial_frequency_hz or self.cfg.get("stream_frequency_hz", 10.0)
            )
        else:
            dt_s = min(max(now - self._last_command_time, 0.001), 0.25)
        self._last_limit_dt_s = dt_s

        error = requested - self._latest_command
        velocity_limit = self._max_velocity_rad_s if max_velocity_rad_s is None else max_velocity_rad_s
        acceleration_limit = (
            self._max_acceleration_rad_s2
            if max_acceleration_rad_s2 is None
            else max_acceleration_rad_s2
        )
        step_limit = self._max_command_step_rad if max_command_step_rad is None else max_command_step_rad
        desired_velocity = np.clip(
            error / dt_s,
            -velocity_limit,
            velocity_limit,
        )
        max_velocity_change = acceleration_limit * dt_s
        velocity = self._latest_velocity + np.clip(
            desired_velocity - self._latest_velocity,
            -max_velocity_change,
            max_velocity_change,
        )
        step = np.clip(
            velocity * dt_s,
            -step_limit,
            step_limit,
        )

        # Snap only when the proposed step approaches the target from the
        # correct direction.  This avoids an acceleration-bypassing snap when
        # a target reverses while the arm is still decelerating.
        same_direction = step * error >= 0.0
        reached = same_direction & (np.abs(step) >= np.abs(error))
        step[reached] = error[reached]
        velocity[reached] = 0.0

        self._latest_velocity = velocity
        self._last_command_time = now
        return self._latest_command + step

    def _stream_to_startup_target(
        self,
        target: np.ndarray,
        *,
        label: str,
        frequency_hz: float,
        timeout_s: float,
        tolerance_rad: float,
        max_step_rad: float,
        max_velocity_rad_s: np.ndarray,
        max_acceleration_rad_s2: np.ndarray,
    ) -> None:
        """Reach one already-approved initialization waypoint safely."""
        assert self._adapter is not None
        self._adapter.validate_workspace_target(target.tolist())
        self._latest_velocity.fill(0.0)
        self._last_command_time = None
        self._latest_command = np.asarray(
            self._adapter.read_snapshot().right_joint_position_rad, dtype=np.float64
        )
        print(f"[D3] 正在低速进入初始化路点 {label}")
        started = time.monotonic()
        next_feedback_check = started
        period_s = 1.0 / frequency_hz
        while True:
            now = time.monotonic()
            if now - started > timeout_s:
                self._adapter.stop_motion(f"startup_waypoint_{label}_timeout")
                raise SafetyViolation(f"startup waypoint {label} timed out; task_stop was sent")
            limited = self._limit_target(
                target,
                now,
                max_command_step_rad=max_step_rad,
                max_velocity_rad_s=max_velocity_rad_s,
                max_acceleration_rad_s2=max_acceleration_rad_s2,
                initial_frequency_hz=frequency_hz,
            )
            self._latest_command = np.asarray(
                self._adapter.track_joint(limited.tolist()), dtype=np.float64
            )
            if now >= next_feedback_check:
                feedback = np.asarray(
                    self._adapter.read_snapshot().right_joint_position_rad, dtype=np.float64
                )
                max_error = float(np.max(np.abs(target - feedback)))
                if max_error <= tolerance_rad:
                    self._latest_command = target.copy()
                    self._latest_velocity.fill(0.0)
                    self._last_command_time = None
                    return
                next_feedback_check = now + 0.10
            elapsed = time.monotonic() - now
            if elapsed < period_s:
                time.sleep(period_s - elapsed)

    def _move_to_startup_pose(self) -> None:
        """Move to the configured forward-ready pose via a bounded stream."""
        if self._adapter is None or self._startup_pose_target is None:
            raise SafetyViolation("startup pose requires an armed live D3 adapter")
        if os.environ.get("D3_STARTUP_POSE_EXECUTE") != self.STARTUP_POSE_CONFIRMATION:
            raise SafetyViolation(
                "startup pose is configured; set "
                "D3_STARTUP_POSE_EXECUTE=I_CONFIRM_D3_RIGHT_STARTUP_POSE to run it"
            )
        self._stream_to_startup_target(
            self._startup_pose_target,
            label="forward_90",
            frequency_hz=self._startup_pose_frequency_hz,
            timeout_s=self._startup_pose_timeout_s,
            tolerance_rad=self._startup_pose_tolerance_rad,
            max_step_rad=self._startup_pose_max_step_rad,
            max_velocity_rad_s=self._startup_pose_max_velocity_rad_s,
            max_acceleration_rad_s2=self._startup_pose_max_acceleration_rad_s2,
        )
        self._adapter.disarm_motion("startup_pose_completed")
        print("[D3] 右臂已到达前向启动位姿，等待红键捕获遥操作参考姿态")

    def _move_along_startup_trajectory(self) -> None:
        """Replay only the operator-verified joint-space initialization path."""
        if self._adapter is None or not self._startup_trajectory:
            raise SafetyViolation("startup trajectory requires an armed live D3 adapter")
        if os.environ.get("D3_STARTUP_TRAJECTORY_EXECUTE") != self.STARTUP_TRAJECTORY_CONFIRMATION:
            raise SafetyViolation(
                "startup trajectory is configured; set "
                "D3_STARTUP_TRAJECTORY_EXECUTE=I_CONFIRM_D3_RIGHT_STARTUP_TRAJECTORY "
                "to run it"
            )
        start_name, start_target = self._startup_trajectory[0]
        snapshot = self._adapter.read_snapshot()
        current = np.asarray(snapshot.right_joint_position_rad, dtype=np.float64)
        final_name, final_target = self._startup_trajectory[-1]
        limits = np.asarray(snapshot.right_joint_limits_rad, dtype=np.float64)
        if limits.shape != (7, 2):
            raise SafetyViolation("startup trajectory received invalid right-arm joint limits")
        span = limits[:, 1] - limits[:, 0]
        if not np.all(np.isfinite(span)) or np.any(span <= 0):
            raise SafetyViolation("startup trajectory received invalid right-arm joint-limit spans")
        percent = (current - limits[:, 0]) / span * 100.0
        j1_percent = float(percent[0])
        j4_percent = float(percent[3])
        # This is deliberately the complete resume predicate.  It uses the
        # pendant's normalized slider display, so the interrupted P2/P3
        # corridor can be recognized without requiring the operator to
        # reproduce every remaining joint exactly.
        in_resume_corridor = (
            self._startup_trajectory_resume_j1_percent_range[0]
            <= j1_percent
            <= self._startup_trajectory_resume_j1_percent_range[1]
            and j4_percent < self._startup_trajectory_resume_j4_max_percent
        )
        if in_resume_corridor:
            # Do not issue one large point-to-point command: the operator may
            # have interrupted while a non-gating joint was still displaced.
            # Reuse the bounded tracking stream so every command is a small
            # increment, while still avoiding P0->P2 and its rearward sweep.
            print(
                f"[D3] 当前姿态在恢复走廊内（J1={j1_percent:.1f}%，"
                f"J4={j4_percent:.1f}%），跳过初始化路径并小步跟随到 {final_name}"
            )
            self._stream_to_startup_target(
                final_target,
                label=f"resume_{final_name}",
                frequency_hz=self._startup_trajectory_frequency_hz,
                timeout_s=self._startup_trajectory_timeout_s,
                tolerance_rad=self._startup_trajectory_tolerance_rad,
                max_step_rad=self._startup_trajectory_max_step_rad,
                max_velocity_rad_s=self._startup_trajectory_max_velocity_rad_s,
                max_acceleration_rad_s2=self._startup_trajectory_max_acceleration_rad_s2,
            )
            self._adapter.disarm_motion("startup_trajectory_resume_completed")
            print("[D3] 已回到初始化终点，等待红键捕获遥操作参考姿态")
            return

        self._adapter.validate_workspace_target(start_target.tolist())
        start_error = float(np.max(np.abs(current - start_target)))
        if start_error > self._startup_trajectory_start_tolerance_rad:
            raise SafetyViolation(
                f"startup trajectory requires the robot at {start_name}: "
                f"maximum joint error is {math.degrees(start_error):.2f} deg, "
                f"limit is {math.degrees(self._startup_trajectory_start_tolerance_rad):.2f} deg."
            )
        print(f"[D3] 已确认初始化起点 {start_name}，开始回放人工验证路点")
        for name, target in self._startup_trajectory[1:]:
            self._stream_to_startup_target(
                target,
                label=name,
                frequency_hz=self._startup_trajectory_frequency_hz,
                timeout_s=self._startup_trajectory_timeout_s,
                tolerance_rad=self._startup_trajectory_tolerance_rad,
                max_step_rad=self._startup_trajectory_max_step_rad,
                max_velocity_rad_s=self._startup_trajectory_max_velocity_rad_s,
                max_acceleration_rad_s2=self._startup_trajectory_max_acceleration_rad_s2,
            )
        self._adapter.disarm_motion("startup_trajectory_completed")
        print("[D3] 初始化示教轨迹完成，等待红键捕获遥操作参考姿态")

    def is_at_collection_ready(self) -> bool:
        """Check the measured arm, not the last commanded target."""
        if not self._startup_trajectory:
            raise SafetyViolation("collection cycle requires a configured startup trajectory")
        current = np.asarray(self.get_joint_state()[:7], dtype=np.float64)
        target = self._startup_trajectory[-1][1]
        return bool(np.max(np.abs(current - target)) <= self._startup_trajectory_tolerance_rad)

    def assert_return_release_ready(self) -> None:
        """Reject the blue-key end edge until the gripper is stably open."""
        if not self._gripper_enabled or self._adapter is None:
            return
        minimum = float(self.cfg.get("episode_return_min_gripper_opening_m", 0.070))
        margin = float(self.cfg.get("episode_return_gripper_opening_margin_m", 0.002))
        if (
            not math.isfinite(minimum) or not math.isfinite(margin)
            or minimum < 0 or margin < 0 or minimum + margin > self._gripper_max_m
        ):
            raise SafetyViolation("episode return gripper opening gate is invalid")
        feedback = self._adapter.read_right_gripper()
        required = minimum + margin
        if self._latest_gripper_command_m < required or feedback < required:
            raise SafetyViolation(
                "release the object and wait for the gripper to open before ending the episode: "
                f"command={self._latest_gripper_command_m:.4f} m, "
                f"feedback={feedback:.4f} m, required={required:.4f} m"
            )

    @staticmethod
    def _synchronized_return_waypoints(
        current: np.ndarray,
        target: np.ndarray,
        *,
        frequency_hz: float,
        max_step_rad: float,
        max_velocity_rad_s: np.ndarray,
        max_acceleration_rad_s2: np.ndarray,
    ) -> list[np.ndarray]:
        """Keep every return joint on one preflighted straight-line path."""
        delta = target - current
        distance = np.abs(delta)
        period = 1.0 / frequency_hz
        # Smoothstep has max first derivative 1.5 and max second
        # derivative 6.  The sample count bounds speed, acceleration and
        # individual command step even if the loop runs slower than nominal.
        count = max(1, math.ceil(max(
            float(np.max(1.5 * distance / (max_velocity_rad_s * period))),
            float(np.max(np.sqrt(6.0 * distance / max_acceleration_rad_s2) / period)),
            float(np.max(1.5 * distance / max_step_rad)),
        )))
        return [
            current + delta * (3.0 * (index / count) ** 2 - 2.0 * (index / count) ** 3)
            for index in range(1, count + 1)
        ]

    def return_to_collection_ready(self) -> None:
        """Return to P3 along the same synchronized path preflighted above."""
        if not self._startup_trajectory:
            raise SafetyViolation("collection cycle requires a configured startup trajectory")
        target = self._startup_trajectory[-1][1]
        if self._adapter is None:
            if not self.dry_run:
                raise SafetyViolation("live D3 adapter is unavailable")
            self._dry_state = target.copy()
            self._latest_command = target.copy()
            return
        try:
            if self._gripper_enabled:
                opening_m = self._adapter.read_right_gripper()
                minimum_opening_m = float(self.cfg.get("episode_return_min_gripper_opening_m", 0.070))
                if not math.isfinite(minimum_opening_m) or minimum_opening_m < 0.0 or minimum_opening_m > self._gripper_max_m:
                    raise SafetyViolation("episode return gripper opening threshold is invalid")
                if not math.isfinite(opening_m) or opening_m < minimum_opening_m:
                    raise SafetyViolation(
                        f"release the object before auto-return: gripper opening "
                        f"{opening_m:.3f} m < {minimum_opening_m:.3f} m"
                    )
            snapshot = self._adapter.arm_motion()
            current = np.asarray(snapshot.right_joint_position_rad, dtype=np.float64)
            # Preflight the *whole* return path before issuing even one step.
            # Validate intermediate flange X as well as every mesh/table
            # segment; validating only the endpoint misses a rearward arc.
            samples = max(1, math.ceil(
                float(np.max(np.abs(target - current))) / math.radians(2.0)
            ))
            previous = current
            for index in range(1, samples + 1):
                waypoint = current + (target - current) * (index / samples)
                self._adapter.validate_workspace_target(
                    waypoint.tolist(), reference_rad=previous.tolist()
                )
                previous = waypoint
            # A per-axis limiter bends a straight joint path and can bring
            # the gripper into the table despite a clear straight preflight.
            # Stream one common progress scalar for all seven joints instead.
            if np.max(np.abs(current - target)) > self._startup_trajectory_tolerance_rad:
                waypoints = self._synchronized_return_waypoints(
                    current, target,
                    frequency_hz=self._startup_trajectory_frequency_hz,
                    max_step_rad=self._startup_trajectory_max_step_rad,
                    max_velocity_rad_s=self._startup_trajectory_max_velocity_rad_s,
                    max_acceleration_rad_s2=self._startup_trajectory_max_acceleration_rad_s2,
                )
                timeout_s = float(self.cfg.get("episode_return_timeout_s", 45.0))
                period_s = 1.0 / self._startup_trajectory_frequency_hz
                if len(waypoints) * period_s >= timeout_s:
                    raise SafetyViolation("episode return cannot finish within its configured timeout")
                print("[D3] 正在沿已预检的同步关节路径低速回到 P3_ready")
                started = time.monotonic()
                for waypoint in waypoints:
                    if time.monotonic() - started > timeout_s:
                        raise SafetyViolation("episode return timed out")
                    sent = self._adapter.track_joint(
                        waypoint.tolist(), synchronized_path=True
                    )
                    self._latest_command = np.asarray(sent, dtype=np.float64)
                    time.sleep(period_s)
                while True:
                    if time.monotonic() - started > timeout_s:
                        raise SafetyViolation("episode return timed out waiting for feedback")
                    feedback = np.asarray(
                        self._adapter.read_snapshot().right_joint_position_rad,
                        dtype=np.float64,
                    )
                    if np.max(np.abs(feedback - target)) <= self._startup_trajectory_tolerance_rad:
                        break
                    sent = self._adapter.track_joint(
                        target.tolist(), synchronized_path=True
                    )
                    self._latest_command = np.asarray(sent, dtype=np.float64)
                    time.sleep(period_s)
                self._latest_command = target.copy()
                self._latest_velocity.fill(0.0)
                self._last_command_time = None
        except Exception as exc:
            try:
                if not isinstance(exc, LatchedTableHazard):
                    self._adapter.stop_motion("episode_return_failed")
            finally:
                # Disk/log failure must never prevent task_stop.
                try:
                    self._adapter.record_event("episode_return_failed", error=str(exc))
                except Exception:
                    pass
            raise
        self._adapter.disarm_motion("episode_return_completed")

    def set_joint_target(self, left_target, right_target, duration, frequency):
        del left_target, duration, frequency
        requested = self._map_target(right_target)
        cartesian_boundary_hold = (
            self.uses_raw_right_exoskeleton and self._recoverable_target_hold
        )
        if not np.isfinite(requested).all():
            raise SafetyViolation("mapped D3 target contains NaN or infinity")
        if self._joint_limits is not None:
            if (
                (requested < self._joint_limits[:, 0])
                | (requested > self._joint_limits[:, 1])
            ).any():
                # This is an internal invariant: operator excursions have
                # already been projected into the configured soft interval.
                raise SafetyViolation("soft-limited D3 target is outside configured hard limits")

        delta = requested - self._latest_command
        previous_command = self._latest_command.copy()
        previous_velocity = self._latest_velocity.copy()
        previous_command_time = self._last_command_time
        target = self._limit_target(requested, time.monotonic())
        if not np.allclose(target, requested, atol=1e-12):
            now = time.monotonic()
            if now - self._last_rate_limit_report >= 1.0:
                largest_requested_deg = math.degrees(float(np.max(np.abs(delta))))
                print(
                    "[D3] 目标变化已限速："
                    f"请求最大 {largest_requested_deg:.2f}°，"
                    f"速度上限 {math.degrees(float(np.max(self._max_velocity_rad_s))):.1f}°/s"
                )
                self._last_rate_limit_report = now
        if self._adapter is not None:
            try:
                target = np.asarray(
                    self._adapter.track_joint(target.tolist()), dtype=np.float64
                )
                # Reconcile the planner state to the increment that actually
                # reached the controller.  The safety governor can reduce an
                # increment near the feedback-lead boundary; retaining the
                # original planned velocity causes accelerate/clamp cycles.
                self._latest_velocity = (
                    target - previous_command
                ) / max(self._last_limit_dt_s, 0.001)
                self._recoverable_target_hold = cartesian_boundary_hold
                if self.uses_raw_right_exoskeleton:
                    self._cartesian_pose_target = np.asarray(
                        self._adapter.forward_kinematics_right(
                            target, tool_index=self._flange_tool_index
                        ),
                        dtype=np.float64,
                    )
            except RecoverableTargetViolation as exc:
                # A workspace request can be corrected by the operator.  Hold
                # the last safe command so the controller watchdog remains
                # fed, reset the rate limiter, and let the session continue.
                self._latest_velocity = previous_velocity
                self._last_command_time = previous_command_time
                self._adapter.track_joint(self._latest_command.tolist())
                if self.uses_raw_right_exoskeleton:
                    self._cartesian_pose_target = np.asarray(
                        self._adapter.forward_kinematics_right(
                            self._latest_command,
                            tool_index=self._flange_tool_index,
                        ),
                        dtype=np.float64,
                    )
                self._latest_velocity.fill(0.0)
                self._last_command_time = None
                self._recoverable_target_hold = True
                now = time.monotonic()
                if now - self._last_recoverable_rejection_report >= 1.0:
                    print(f"[D3] 目标被工作空间保护拒绝，保持最后安全位置：{exc}")
                    self._last_recoverable_rejection_report = now
                return
        self._latest_command = target.copy()

    def get_joint_state(self) -> np.ndarray:
        if self._adapter is None:
            state = self._dry_state.astype(np.float32, copy=True)
            if self._gripper_enabled:
                state = np.concatenate((state, [self._latest_gripper_command_m])).astype(np.float32)
            return state
        snapshot = self._adapter.read_snapshot()
        state = np.asarray(snapshot.right_joint_position_rad, dtype=np.float32)
        if self._gripper_enabled:
            state = np.concatenate((state, [self._adapter.read_right_gripper()])).astype(np.float32)
        return state

    def action_for_dataset(self, exo_action: np.ndarray) -> np.ndarray:
        del exo_action
        action = self._latest_command.astype(np.float32, copy=True)
        if self._gripper_enabled:
            action = np.concatenate((action, [self._latest_gripper_command_m])).astype(np.float32)
        return action

    def telemetry_snapshot(self) -> dict[str, object]:
        """Return a read-only health snapshot for the local dashboard.

        This is called by the collector at the configured dashboard rate, never
        by the browser.  It intentionally does not call any motion API.
        """
        command = self._latest_command.astype(float).tolist()
        result: dict[str, object] = {
            "connection": "dry_run" if self._adapter is None else "connected",
            "dry_run": self.dry_run,
            "command_joint_rad": command,
            "feedback_joint_rad": self._dry_state.astype(float).tolist(),
            "limit_margin_rad": [],
            "tracking_reference_captured": (
                self._exo_reference is not None and self._robot_reference is not None
            ),
            "soft_limit_active_joints": list(self._soft_limit_active_joints),
            "recoverable_target_hold": self._recoverable_target_hold,
            "table_collision_guard_enabled": self._table_collision_config is not None,
        }
        if self._gripper_enabled:
            result["gripper_command_m"] = self._latest_gripper_command_m
            result["gripper_reference_captured"] = self._gripper_reference_m is not None
        if self._adapter is None:
            return result
        try:
            snapshot = self._adapter.read_snapshot()
            feedback = np.asarray(snapshot.right_joint_position_rad, dtype=np.float64)
            result["feedback_joint_rad"] = feedback.tolist()
            result["right_status"] = snapshot.right_status
            result["left_status"] = snapshot.left_status
            if self._gripper_enabled:
                result["gripper_feedback_m"] = self._adapter.read_right_gripper()
            if self._joint_limits is not None:
                margin = np.minimum(
                    feedback - self._joint_limits[:, 0],
                    self._joint_limits[:, 1] - feedback,
                )
                result["limit_margin_rad"] = margin.astype(float).tolist()
        except Exception as exc:
            # Surface diagnostic state without allowing dashboard polling to
            # interrupt teleoperation.  The safety adapter remains authority.
            result["connection"] = "error"
            result["error"] = str(exc)
        return result

    def stop_motion(self, reason: str = "operator_requested"):
        if self._adapter is not None:
            self._adapter.stop_motion(reason)
        self._exo_reference = None
        self._robot_reference = None
        self._cartesian_pose_target = None
        self._cartesian_robot_reference_pose = None
        self._latest_velocity.fill(0.0)
        self._last_command_time = None
        self._soft_limit_active_joints = ()
        self._recoverable_target_hold = False
        self._gripper_reference_input = None
        self._gripper_reference_m = None
        self._last_gripper_command_time = None

    def tick(self):
        if self._adapter is not None:
            self._adapter.enforce_watchdog()

    def set_speed(self, v, w):
        del v, w  # D3 fixed-base platform has no mobile-base command.
