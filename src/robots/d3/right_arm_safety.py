"""Right-arm-only safety boundary for the CVTE D3 Python SDK.

The vendor ``CArmDualBot`` exposes both arms and global controller methods.
This adapter deliberately exposes only right-arm motion and bounded right
gripper commands. It never calls ``set_ready``, ``set_servo_enable``,
``set_control_mode``, reset, or any left-arm command. A caller must establish
controller state on the teach pendant before explicitly arming motion here.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Any, Iterable, Protocol, TextIO

from .table_collision import D3TableCollisionGuard


class D3Client(Protocol):
    """Subset of the delivered SDK used by this right-arm safety boundary."""

    def get_left_config(self) -> dict[str, Any]: ...
    def get_right_config(self) -> dict[str, Any]: ...
    def get_left_status(self) -> dict[str, Any]: ...
    def get_right_status(self) -> dict[str, Any]: ...
    def get_left_joint_pos(self) -> list[float]: ...
    def get_right_joint_pos(self) -> list[float]: ...
    def get_right_joint_vel(self) -> list[float]: ...
    def forward_kine_right(
        self, tool_index: int, jnt_value: list[float], quat_pose: list[float]
    ) -> int: ...
    def inverse_kine_right(
        self,
        tool_index: int,
        quat_pose: list[float],
        ref_joint: list[float],
        jnt_value: list[float],
    ) -> int: ...
    def move_right_joint(
        self, targets: list[float], desire_time: float, is_sync: bool
    ) -> int: ...
    def track_right_joint(self, targets: list[float], eeff_pos: float = -1.0) -> int: ...
    def get_right_eeff_connect(self) -> bool: ...
    def get_right_eeff_state(self) -> int: ...
    def get_right_gripper_pos(self) -> float: ...
    def set_right_gripper(self, pos: float, tau: float = 10.0) -> int: ...
    def task_stop(self) -> int: ...
    def disconnect(self) -> int: ...


class SafetyViolation(RuntimeError):
    """Raised before an unsafe or unauthorised vendor command is sent."""


class RecoverableTargetViolation(SafetyViolation):
    """A valid operator target that must be held at the last safe command.

    Unlike a controller-state or data-integrity failure, this condition can be
    cleared by moving the teleoperator back into the permitted workspace.
    """


class LatchedTableHazard(SafetyViolation):
    """Table risk stopped the task; this process cannot resume motion."""


@dataclass(frozen=True)
class RightArmSafetyConfig:
    """Conservative limits for the initial right-arm software baseline."""

    max_joint_step_rad: float | tuple[float, ...] = math.radians(2.0)
    # Optional inner feedback-lead boundary.  Once a sent target leads the
    # measured joint farther than this value, new target increments are
    # progressively reduced before reaching ``max_joint_step_rad``.
    soft_joint_step_rad: float | tuple[float, ...] | None = None
    minimum_move_duration_s: float = 3.0
    require_servo_enabled: bool = True
    require_position_mode: bool = True
    tracking_enabled: bool = False
    stale_command_timeout_s: float = 0.25
    tracking_status_interval_s: float = 0.2
    global_task_stop_verified: bool = False
    # The delivered SDK documents ``tau`` as force in N for a linear gripper,
    # but provides no software-side maximum.  Keep a per-session explicit
    # ceiling instead of assuming the legacy SDK default (10 N) is a limit.
    max_gripper_force_n: float = 10.0
    # D3 base frame: +X is forward.  ``None`` leaves the Cartesian guard
    # disabled; any finite value rejects a target whose right-wrist flange is
    # behind that plane.  Tool 0 deliberately means the wrist flange rather
    # than a removable end-effector, because the protected cable is attached
    # at the wrist.
    min_flange_x_m: float | None = None
    flange_tool_index: int = 0
    # Optional full-mesh guard for the measured table.  The checker is
    # kinematic-only and rejects the entire interpolated command path before
    # any vendor motion method is called.
    table_collision_guard: D3TableCollisionGuard | None = None
    table_hazard_latch_path: Path | None = None
    log_path: Path | None = None


@dataclass(frozen=True)
class RightArmSnapshot:
    """Minimal state used for safety gating and experiment logging."""

    timestamp_utc: str
    left_joint_position_rad: tuple[float, ...]
    right_joint_position_rad: tuple[float, ...]
    right_joint_velocity_rad_s: tuple[float, ...]
    left_status: dict[str, Any]
    right_status: dict[str, Any]
    left_joint_limits_rad: tuple[tuple[float, float], ...]
    right_joint_limits_rad: tuple[tuple[float, float], ...]


def _finite_vector(values: Iterable[float], label: str) -> tuple[float, ...]:
    vector = tuple(float(value) for value in values)
    if len(vector) != 7:
        raise SafetyViolation(f"{label} must contain exactly 7 values.")
    if not all(math.isfinite(value) for value in vector):
        raise SafetyViolation(f"{label} contains NaN or infinity.")
    return vector


def _joint_limits(config: dict[str, Any], label: str) -> tuple[tuple[float, float], ...]:
    lower = _finite_vector(config.get("limit_lower", ()), f"{label} lower limits")
    upper = _finite_vector(config.get("limit_upper", ()), f"{label} upper limits")
    limits = tuple(zip(lower, upper))
    if any(low >= high for low, high in limits):
        raise SafetyViolation(f"{label} contains an invalid joint-limit interval.")
    return limits


def _within_limits(values: Iterable[float], limits: tuple[tuple[float, float], ...]) -> bool:
    return all(low <= value <= high for value, (low, high) in zip(values, limits))


def _positive_joint_window(
    value: float | tuple[float, ...], label: str
) -> tuple[float, ...]:
    if isinstance(value, (int, float)):
        window = (float(value),) * 7
    else:
        window = _finite_vector(value, label)
    if any(not math.isfinite(item) or item <= 0.0 for item in window):
        raise ValueError(f"{label} must contain finite positive values")
    return window


class D3RightArmSafetyAdapter:
    """Explicitly armed, right-arm-only command boundary for a D3 controller.

    The constructor has no SDK or network side effect.  Construct the vendor
    client outside the adapter or use :meth:`from_carm` only after the operator
    has selected the correct physical controller.
    """

    DOF = 7

    def __init__(self, client: D3Client, config: RightArmSafetyConfig | None = None):
        self._client = client
        self._config = config or RightArmSafetyConfig()
        self._max_joint_step_rad = _positive_joint_window(
            self._config.max_joint_step_rad, "max_joint_step_rad"
        )
        self._soft_joint_step_rad: tuple[float, ...] | None = None
        if self._config.soft_joint_step_rad is not None:
            self._soft_joint_step_rad = _positive_joint_window(
                self._config.soft_joint_step_rad, "soft_joint_step_rad"
            )
            if any(
                soft >= hard
                for soft, hard in zip(
                    self._soft_joint_step_rad, self._max_joint_step_rad
                )
            ):
                raise ValueError(
                    "soft_joint_step_rad must be smaller than max_joint_step_rad"
                )
        if (
            not math.isfinite(self._config.max_gripper_force_n)
            or self._config.max_gripper_force_n <= 0
        ):
            raise ValueError("max_gripper_force_n must be finite and positive")
        self._motion_armed = False
        self._tracking_active = False
        self._last_tracking_command_monotonic: float | None = None
        self._last_tracking_status_check_monotonic: float | None = None
        self._last_tracking_target: tuple[float, ...] | None = None
        self._right_joint_limits: tuple[tuple[float, float], ...] | None = None
        self._closed = False
        self._table_hazard_latched = False
        self._log_lock = threading.Lock()
        self._log_stream: TextIO | None = None
        self._log_last_flush_monotonic = time.monotonic()

    @classmethod
    def from_carm(
        cls,
        address: str,
        *,
        port: int = 8090,
        timeout: float = 1.0,
        config: RightArmSafetyConfig | None = None,
    ) -> "D3RightArmSafetyAdapter":
        """Create the delivered SDK client only on this explicit call."""
        try:
            from carm import CArmDualBot
        except ImportError as exc:  # pragma: no cover - depends on delivered SDK
            raise RuntimeError("Install the delivered `carm` Python SDK first.") from exc
        return cls(
            CArmDualBot(address, port=port, timeout=timeout, left_index=0, right_index=1),
            config=config,
        )

    def _log(self, event: str, **payload: Any) -> None:
        if self._config.log_path is None:
            return
        record = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "event": event,
            **payload,
        }
        # Tracking can produce tens of thousands of records.  Reopening and
        # closing the file for every command adds avoidable jitter to the
        # control loop, so keep one buffered stream and flush hot-path
        # records at most once per second.  Non-tracking events are flushed
        # immediately because they are sparse and operationally important.
        with self._log_lock:
            if self._log_stream is None:
                self._config.log_path.parent.mkdir(parents=True, exist_ok=True)
                self._log_stream = self._config.log_path.open(
                    "a", encoding="utf-8", buffering=64 * 1024
                )
            self._log_stream.write(json.dumps(record, ensure_ascii=False) + "\n")
            now = time.monotonic()
            hot_path = event in {
                "right_track_joint_sent",
                "right_track_joint_feedback_governed",
                "right_track_joint_feedback_clamped",
            }
            if not hot_path or now - self._log_last_flush_monotonic >= 1.0:
                self._log_stream.flush()
                self._log_last_flush_monotonic = now

    def record_event(self, event: str, **payload: Any) -> None:
        """Persist a low-rate diagnostic event without sending a command."""
        self._log(event, **payload)

    def _assert_table_not_latched(self) -> None:
        path = self._config.table_hazard_latch_path
        if self._table_hazard_latched or (path is not None and path.exists()):
            self._table_hazard_latched = True
            raise LatchedTableHazard(
                f"D3 table hazard lockout is active ({path}); no motion is allowed. "
                "A trained operator must secure the brake-free arm, power down, "
                "recover it manually and inspect the scene before clearing the latch."
            )

    def _latch_table_hazard(self, collision: Any, target: tuple[float, ...]) -> None:
        """Persist a fail-closed software lockout before stopping the task."""
        self._table_hazard_latched = True
        path = self._config.table_hazard_latch_path
        latch_error: Exception | None = None
        try:
            if path is not None:
                path.parent.mkdir(parents=True, exist_ok=True)
                record = {
                    "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                    "reason": "predicted_table_collision",
                    "target_joint_rad": list(target),
                    "collision_joint_rad": list(collision.joint_position_rad),
                    "collision_bodies": list(collision.body_names),
                    "recovery": "Secure arm before power-off; manually restore a clear pose; inspect before removing this latch.",
                }
                try:
                    with path.open("x", encoding="utf-8") as stream:
                        json.dump(record, stream, ensure_ascii=False, indent=2)
                        stream.write("\n")
                        stream.flush()
                        os.fsync(stream.fileno())
                except FileExistsError:
                    pass
        except Exception as exc:
            latch_error = exc
        finally:
            # D3 has no joint brakes.  Stop the controller task but never cut
            # servo power automatically: loss of torque can cause a fall.
            self._motion_armed = False
            self._tracking_active = False
            if self._config.global_task_stop_verified:
                try:
                    result = self._client.task_stop()
                    self._log("table_hazard_task_stop", result=result)
                    if result != 1:
                        raise SafetyViolation(f"vendor task_stop returned {result!r}")
                except Exception as exc:
                    if latch_error is None:
                        latch_error = exc
        if latch_error is not None:
            raise LatchedTableHazard(
                f"table hazard stopped motion, but lockout persistence or task_stop failed: {latch_error}"
            ) from latch_error
        raise LatchedTableHazard(
            f"predicted collision with inflated table block ({', '.join(collision.body_names)}); "
            f"task stopped and motion locked at {path}"
        )

    def read_snapshot(self) -> RightArmSnapshot:
        """Read feedback for diagnostics; this method never sends a command.

        Left-arm feedback is diagnostic-only.  It is included in the log so a
        later dual-arm extension has a synchronized baseline, but the adapter
        exposes no left-arm command and never evaluates a left target.
        """
        left_config = self._client.get_left_config()
        right_config = self._client.get_right_config()
        left_position = _finite_vector(self._client.get_left_joint_pos(), "left positions")
        right_position = _finite_vector(self._client.get_right_joint_pos(), "right positions")
        right_velocity = _finite_vector(self._client.get_right_joint_vel(), "right velocities")
        snapshot = RightArmSnapshot(
            timestamp_utc=datetime.now(timezone.utc).isoformat(),
            left_joint_position_rad=left_position,
            right_joint_position_rad=right_position,
            right_joint_velocity_rad_s=right_velocity,
            left_status=dict(self._client.get_left_status()),
            right_status=dict(self._client.get_right_status()),
            left_joint_limits_rad=_joint_limits(left_config, "left config"),
            right_joint_limits_rad=_joint_limits(right_config, "right config"),
        )
        self._validate_snapshot(snapshot)
        return snapshot

    def forward_kinematics_right(
        self, joint_rad: Iterable[float], *, tool_index: int = 0
    ) -> tuple[float, ...]:
        """Compute right-arm FK without sending an actuator command."""
        joint = _finite_vector(joint_rad, "right-arm FK joints")
        if not isinstance(tool_index, int) or tool_index < 0:
            raise SafetyViolation("FK tool index must be a non-negative integer.")
        pose: list[float] = []
        result = self._client.forward_kine_right(tool_index, list(joint), pose)
        if result != 1:
            raise SafetyViolation(f"vendor forward_kine_right returned {result!r}.")
        if len(pose) != 7 or not all(math.isfinite(float(value)) for value in pose):
            raise SafetyViolation("vendor forward_kine_right returned an invalid pose.")
        quaternion_norm = math.sqrt(sum(float(value) ** 2 for value in pose[3:]))
        if quaternion_norm <= 0.0:
            raise SafetyViolation("vendor forward_kine_right returned a zero quaternion.")
        return tuple(float(value) for value in pose)

    def inverse_kinematics_right(
        self,
        pose_xyz_xyzw: Iterable[float],
        reference_joint_rad: Iterable[float],
        *,
        tool_index: int = 0,
    ) -> tuple[float, ...]:
        """Compute reference-seeded right-arm IK without moving the robot."""
        pose = tuple(float(value) for value in pose_xyz_xyzw)
        if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
            raise SafetyViolation("right-arm IK pose must contain seven finite values.")
        quaternion_norm = math.sqrt(sum(value * value for value in pose[3:]))
        if quaternion_norm <= 0.0:
            raise SafetyViolation("right-arm IK pose contains a zero quaternion.")
        normalized_pose = list(pose[:3]) + [value / quaternion_norm for value in pose[3:]]
        reference = _finite_vector(reference_joint_rad, "right-arm IK reference")
        if not isinstance(tool_index, int) or tool_index < 0:
            raise SafetyViolation("IK tool index must be a non-negative integer.")
        joint: list[float] = []
        result = self._client.inverse_kine_right(
            tool_index, normalized_pose, list(reference), joint
        )
        if result != 1:
            raise RecoverableTargetViolation(
                f"vendor inverse_kine_right returned {result!r}."
            )
        return _finite_vector(joint, "right-arm IK result")

    def _validate_snapshot(self, snapshot: RightArmSnapshot) -> None:
        if not _within_limits(snapshot.left_joint_position_rad, snapshot.left_joint_limits_rad):
            raise SafetyViolation("left-arm feedback is outside delivered SDK limits.")
        if not _within_limits(snapshot.right_joint_position_rad, snapshot.right_joint_limits_rad):
            raise SafetyViolation("right-arm feedback is outside delivered SDK limits.")
        if self._config.require_servo_enabled and snapshot.right_status.get("servo") != 1:
            raise SafetyViolation("right-arm servo is not enabled.")
        if self._config.require_position_mode and snapshot.right_status.get("fsm_state") != "POSITION":
            raise SafetyViolation("right arm is not in POSITION mode.")
        if snapshot.right_status.get("motion_state") != 1:
            raise SafetyViolation("right arm is not motion-ready.")

    def arm_motion(self) -> RightArmSnapshot:
        """Run live preflight and explicitly permit one or more right-arm commands."""
        self._assert_table_not_latched()
        if self._closed:
            raise SafetyViolation("adapter is closed.")
        snapshot = self.read_snapshot()
        self._right_joint_limits = snapshot.right_joint_limits_rad
        self._last_tracking_status_check_monotonic = time.monotonic()
        self._last_tracking_target = snapshot.right_joint_position_rad
        self._motion_armed = True
        self._log("motion_armed", right_joint_position_rad=snapshot.right_joint_position_rad)
        return snapshot

    def disarm_motion(self, reason: str) -> None:
        self._motion_armed = False
        self._tracking_active = False
        self._last_tracking_command_monotonic = None
        self._last_tracking_status_check_monotonic = None
        self._last_tracking_target = None
        self._log("motion_disarmed", reason=reason)

    def _validate_target(self, target_rad: Iterable[float], snapshot: RightArmSnapshot) -> tuple[float, ...]:
        target = _finite_vector(target_rad, "right-arm target")
        if not _within_limits(target, snapshot.right_joint_limits_rad):
            raise SafetyViolation("right-arm target is outside delivered SDK limits.")
        step_errors = tuple(
            abs(target_value - current_value)
            for target_value, current_value in zip(target, snapshot.right_joint_position_rad)
        )
        ratios = tuple(
            error / tolerance
            for error, tolerance in zip(step_errors, self._max_joint_step_rad)
        )
        largest_ratio = max(ratios)
        if largest_ratio > 1.0:
            joint = ratios.index(largest_ratio)
            raise SafetyViolation(
                "right-arm target exceeds the configured feedback-error limit: "
                f"J{joint}={math.degrees(step_errors[joint]):.3f} deg > "
                f"{math.degrees(self._max_joint_step_rad[joint]):.3f} deg."
            )
        return target

    def validate_workspace_target(
        self,
        target_rad: Iterable[float],
        *,
        reference_rad: Iterable[float] | None = None,
    ) -> tuple[float, ...]:
        """Reject targets behind the torso or intersecting the table.

        The vendor FK is used for every commanded target while this guard is
        enabled.  This is intentionally a rejection rather than clipping: a
        clipped Cartesian boundary can produce an arbitrary joint motion near
        the boundary and is unsuitable for protecting a short wrist-camera
        USB cable.
        """
        self._assert_table_not_latched()
        target = _finite_vector(target_rad, "right-arm target")
        min_x = self._config.min_flange_x_m
        if min_x is not None:
            if not math.isfinite(min_x):
                raise SafetyViolation("workspace minimum flange X must be finite.")
            if (
                not isinstance(self._config.flange_tool_index, int)
                or self._config.flange_tool_index < 0
            ):
                raise SafetyViolation(
                    "workspace flange tool index must be a non-negative integer."
                )

            pose: list[float] = []
            try:
                result = self._client.forward_kine_right(
                    self._config.flange_tool_index, list(target), pose
                )
            except (AttributeError, TypeError) as exc:
                raise SafetyViolation(
                    "workspace guard requires SDK forward_kine_right(tool_index, joints, pose)."
                ) from exc
            if result != 1:
                raise SafetyViolation(f"vendor forward_kine_right returned {result!r}.")
            if len(pose) < 3 or not all(
                math.isfinite(float(value)) for value in pose[:3]
            ):
                raise SafetyViolation(
                    "vendor forward_kine_right returned an invalid flange position."
                )
            flange_x = float(pose[0])
            if flange_x < min_x:
                self._log(
                    "right_workspace_target_rejected",
                    target_rad=target,
                    flange_xyz_m=[float(value) for value in pose[:3]],
                    min_flange_x_m=min_x,
                )
                raise RecoverableTargetViolation(
                    "right-arm target would place the wrist flange behind the configured "
                    f"torso safety plane: x={flange_x:.4f} m < {min_x:.4f} m."
                )

        table_guard = self._config.table_collision_guard
        if table_guard is not None:
            reference = (
                target
                if reference_rad is None
                else _finite_vector(reference_rad, "workspace reference")
            )
            collision = table_guard.first_path_collision(reference, target)
            if collision is not None:
                try:
                    self._log(
                        "right_table_collision_target_rejected",
                        target_rad=target,
                        collision_path_fraction=collision.path_fraction,
                        collision_bodies=collision.body_names,
                        collision_joint_position_rad=collision.joint_position_rad,
                        table_near_x_m=table_guard.config.near_x_m,
                        table_top_z_m=table_guard.config.top_z_m,
                        table_safety_margin_m=table_guard.config.safety_margin_m,
                    )
                finally:
                    # Logging failure must not bypass the stop and latch.
                    self._latch_table_hazard(collision, target)
        return target

    def move_joint(self, target_rad: Iterable[float], *, duration_s: float) -> RightArmSnapshot:
        """Send one right-arm point-to-point command after a fresh safety check."""
        self._assert_table_not_latched()
        if not self._motion_armed:
            raise SafetyViolation("motion is not armed; call arm_motion() after preflight.")
        if not math.isfinite(duration_s) or duration_s < self._config.minimum_move_duration_s:
            raise SafetyViolation(
                f"duration must be at least {self._config.minimum_move_duration_s:.1f} seconds."
            )
        before = self.read_snapshot()
        target = self._validate_target(target_rad, before)
        self.validate_workspace_target(
            target, reference_rad=before.right_joint_position_rad
        )
        self._log("right_move_joint_requested", target_rad=target, duration_s=duration_s)
        result = self._client.move_right_joint(list(target), duration_s, True)
        if result != 1:
            self.disarm_motion("vendor_move_right_joint_rejected")
            raise SafetyViolation(f"vendor move_right_joint returned {result!r}.")
        after = self.read_snapshot()
        self._log(
            "right_move_joint_completed",
            target_rad=target,
            duration_s=duration_s,
            right_joint_position_rad=after.right_joint_position_rad,
        )
        return after

    def track_joint(
        self, target_rad: Iterable[float], *, synchronized_path: bool = False
    ) -> tuple[float, ...]:
        """Transmit one right-arm tracking target when continuous control is enabled."""
        self._assert_table_not_latched()
        if not self._config.tracking_enabled:
            raise SafetyViolation("tracking is disabled in the safety configuration.")
        if not self._config.global_task_stop_verified:
            raise SafetyViolation("tracking requires a verified global task_stop path.")
        if not self._motion_armed:
            raise SafetyViolation("motion is not armed; call arm_motion() after preflight.")
        if self._right_joint_limits is None:
            raise SafetyViolation("right-arm limits are unavailable; repeat arm_motion().")

        # A full snapshot performs several independent SDK round trips.  That
        # is appropriate for preflight but makes a tracking loop unnecessarily
        # slow.  During tracking, read the right-arm feedback every cycle and
        # re-check its controller state at a slower bounded interval.
        now = time.monotonic()
        status_interval = self._config.tracking_status_interval_s
        if not math.isfinite(status_interval) or status_interval <= 0:
            raise SafetyViolation("tracking status interval must be finite and positive.")
        if (
            self._last_tracking_status_check_monotonic is None
            or now - self._last_tracking_status_check_monotonic >= status_interval
        ):
            status = dict(self._client.get_right_status())
            if self._config.require_servo_enabled and status.get("servo") != 1:
                raise SafetyViolation("right-arm servo is not enabled.")
            if self._config.require_position_mode and status.get("fsm_state") != "POSITION":
                raise SafetyViolation("right arm is not in POSITION mode.")
            if status.get("motion_state") != 1:
                raise SafetyViolation("right arm is not motion-ready.")
            self._last_tracking_status_check_monotonic = now

        requested_target = _finite_vector(target_rad, "right-arm target")
        if not _within_limits(requested_target, self._right_joint_limits):
            raise SafetyViolation("right-arm target is outside delivered SDK limits.")
        # Validate the operator/policy request before feedback-lead clipping.
        # Otherwise a target behind the torso could be approached over many
        # individually valid clipped commands.
        self.validate_workspace_target(
            requested_target, reference_rad=self._last_tracking_target
        )
        feedback = _finite_vector(
            self._client.get_right_joint_pos(), "right positions"
        )
        step_errors = tuple(
            abs(target_value - current_value)
            for target_value, current_value in zip(requested_target, feedback)
        )
        largest_step = max(step_errors)
        target = requested_target
        if self._soft_joint_step_rad is not None and self._last_tracking_target is not None:
            scales: list[float] = []
            governed: list[float] = []
            for requested, previous, current, soft, hard in zip(
                requested_target,
                self._last_tracking_target,
                feedback,
                self._soft_joint_step_rad,
                self._max_joint_step_rad,
            ):
                increment = requested - previous
                if abs(increment) <= 1e-12:
                    scale = 1.0
                else:
                    direction = 1.0 if increment > 0.0 else -1.0
                    directional_lead = max(0.0, direction * (previous - current))
                    if directional_lead <= soft:
                        scale = 1.0
                    elif directional_lead >= hard:
                        scale = 0.0
                    else:
                        scale = (hard - directional_lead) / (hard - soft)
                scales.append(scale)
                governed.append(previous + increment * scale)
            if synchronized_path:
                common_scale = min(scales)
                target = tuple(
                    previous + (requested - previous) * common_scale
                    for requested, previous in zip(requested_target, self._last_tracking_target)
                )
            else:
                target = tuple(governed)
            if min(scales) < 1.0 - 1e-9:
                self._log(
                    "right_track_joint_feedback_governed",
                    requested_target_rad=requested_target,
                    governed_target_rad=target,
                    feedback_rad=feedback,
                    scale=scales,
                )

        governed_errors = tuple(
            abs(target_value - current_value)
            for target_value, current_value in zip(target, feedback)
        )
        if any(
            error > tolerance
            for error, tolerance in zip(governed_errors, self._max_joint_step_rad)
        ):
            if synchronized_path:
                raise SafetyViolation(
                    "synchronized return exceeded the feedback-lead window; "
                    "stopping instead of bending the preflighted path"
                )
            # In a continuous stream, a fast operator target can legitimately
            # lead physical feedback.  Saturate that lead instead of dropping
            # the whole control session; malformed and out-of-limit targets
            # are still rejected above.
            target = tuple(
                current + max(-tolerance, min(tolerance, requested - current))
                for requested, current, tolerance in zip(
                    target, feedback, self._max_joint_step_rad
                )
            )
            self._log(
                "right_track_joint_feedback_clamped",
                requested_target_rad=requested_target,
                sent_target_rad=target,
                feedback_rad=feedback,
                largest_error_rad=largest_step,
            )
        # Per-joint feedback governing can bend a prevalidated joint path.
        # Recheck the exact command that will be sent to the vendor SDK.
        if target != requested_target:
            self.validate_workspace_target(target, reference_rad=self._last_tracking_target)
        self.validate_workspace_target(target, reference_rad=feedback)
        result = self._client.track_right_joint(list(target), -1.0)
        if result != 1:
            self.disarm_motion("vendor_track_right_joint_rejected")
            raise SafetyViolation(f"vendor track_right_joint returned {result!r}.")
        self._tracking_active = True
        self._last_tracking_target = target
        self._last_tracking_command_monotonic = time.monotonic()
        self._log(
            "right_track_joint_sent",
            target_rad=target,
            requested_target_rad=requested_target,
        )
        return target

    def read_right_gripper(self) -> float:
        """Read the right gripper opening after validating its online state.

        This is deliberately separate from arm state: a powered but
        unrecognised end-effector must not silently become part of a recorded
        demonstration.
        """
        if not bool(self._client.get_right_eeff_connect()):
            raise SafetyViolation("right gripper is not connected.")
        if int(self._client.get_right_eeff_state()) != 1:
            raise SafetyViolation("right gripper is not in normal state.")
        opening_m = float(self._client.get_right_gripper_pos())
        if not math.isfinite(opening_m):
            raise SafetyViolation("right gripper opening is not finite.")
        return opening_m

    def set_right_gripper(self, opening_m: float, *, force_n: float) -> float:
        """Send one bounded right-gripper command after arm preflight.

        The caller owns application-level rate limiting.  This boundary only
        permits a command while the same explicit live-session preflight that
        arms right-arm tracking remains valid.
        """
        self._assert_table_not_latched()
        if not self._motion_armed:
            raise SafetyViolation("motion is not armed; call arm_motion() after preflight.")
        if not math.isfinite(opening_m) or not math.isfinite(force_n):
            raise SafetyViolation("right gripper command contains NaN or infinity.")
        if opening_m < 0.0 or opening_m > 0.077:
            raise SafetyViolation("right gripper opening must be within [0, 0.077] m.")
        if force_n <= 0.0 or force_n > self._config.max_gripper_force_n:
            raise SafetyViolation(
                "right gripper force must be within (0, "
                f"{self._config.max_gripper_force_n:g}] N."
            )
        self.read_right_gripper()
        result = self._client.set_right_gripper(float(opening_m), float(force_n))
        if result != 1:
            raise SafetyViolation(f"vendor set_right_gripper returned {result!r}.")
        self._log(
            "right_gripper_command_sent",
            opening_m=float(opening_m),
            force_n=float(force_n),
        )
        return float(opening_m)

    def enforce_watchdog(self) -> None:
        """Stop a stale tracking stream only after global stop has been verified."""
        if not self._tracking_active or self._last_tracking_command_monotonic is None:
            return
        elapsed = time.monotonic() - self._last_tracking_command_monotonic
        if elapsed <= self._config.stale_command_timeout_s:
            return
        self._client.task_stop()
        self.disarm_motion("tracking_command_timeout")
        raise SafetyViolation("stale tracking command caused task_stop.")

    def stop_motion(self, reason: str = "operator_requested") -> None:
        """Stop the controller task and revoke this process' motion authority.

        ``task_stop`` is a controller-wide operation, so this method is only
        exposed after that path has been independently verified on the target
        robot.  It is used when teleoperation is toggled off; servo disable is
        intentionally not used because the D3 has no joint brakes.
        """
        if not self._config.global_task_stop_verified:
            raise SafetyViolation("task_stop has not been independently verified.")
        result = self._client.task_stop()
        self.disarm_motion(reason)
        self._log("task_stop_completed", reason=reason, result=result)
        if result != 1:
            raise SafetyViolation(f"vendor task_stop returned {result!r}.")

    def close(self) -> None:
        """Disconnect without enabling, resetting, or moving either arm."""
        if self._closed:
            return
        if self._tracking_active and self._config.global_task_stop_verified:
            self._client.task_stop()
            self.disarm_motion("tracking_stopped_on_close")
        self._client.disconnect()
        self._closed = True
        self._log("disconnected")
        with self._log_lock:
            if self._log_stream is not None:
                self._log_stream.close()
                self._log_stream = None

    def __enter__(self) -> "D3RightArmSafetyAdapter":
        return self

    def __exit__(self, exc_type: object, exc_value: object, traceback: object) -> None:
        self.close()
