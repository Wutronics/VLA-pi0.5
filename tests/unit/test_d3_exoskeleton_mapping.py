from __future__ import annotations

import os
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from src.robots.d3 import RecoverableTargetViolation
from teleoperator.robot_impl.d3_right_robot import D3RightArmController


class _StartupAdapter:
    """No-network double for startup trajectory branch tests."""

    def __init__(self, current: list[float]) -> None:
        self.current = list(current)
        self.move_calls: list[tuple[list[float], float]] = []
        self.track_calls: list[list[float]] = []
        self.workspace_targets: list[list[float]] = []
        self.disarm_reasons: list[str] = []
        self.settle_target: list[float] | None = None

    def read_snapshot(self):
        return SimpleNamespace(
            right_joint_position_rad=tuple(self.current),
            right_joint_limits_rad=(
                (-2.7925, 2.7925),
                (-3.1416, 0.2618),
                (-2.7925, 2.7925),
                (-2.0944, 2.0944),
                (-2.7925, 2.7925),
                (-1.5708, 1.5708),
                (-1.5708, 1.5708),
            ),
        )

    def validate_workspace_target(self, target: list[float]) -> None:
        self.workspace_targets.append(list(target))

    def move_joint(self, target: list[float], *, duration_s: float):
        self.move_calls.append((list(target), duration_s))
        self.current = list(target)

    def track_joint(self, target: list[float]):
        self.track_calls.append(list(target))
        self.current = list(self.settle_target if self.settle_target is not None else target)
        return tuple(target)

    def disarm_motion(self, reason: str) -> None:
        self.disarm_reasons.append(reason)


class _RecoverableRejectingAdapter:
    """Reject one requested target, then accept the controller's safe hold."""

    def __init__(self) -> None:
        self.calls: list[list[float]] = []
        self.rejected = False

    def track_joint(self, target: list[float]):
        self.calls.append(list(target))
        if not self.rejected and any(abs(value) > 1e-9 for value in target):
            self.rejected = True
            raise RecoverableTargetViolation("test workspace boundary")
        return tuple(target)


class _ScalingAdapter:
    """Model a safety governor that transmits half of the planned increment."""

    def track_joint(self, target: list[float]):
        return tuple(value * 0.5 for value in target)


def _config() -> dict:
    return {
        "dry_run": True,
        "max_joint_step_deg": 180.0,
        "max_velocity_deg_s": 1000.0,
        "max_acceleration_deg_s2": 100000.0,
        "relative_mapping": {
            "exo_indices": [1, 0, 2, 3, 4, 5, 6],
            "sign": [1, -1, 1, 1, 1, 1, 1],
            "gain": [0.5] * 7,
        },
    }


class D3ExoskeletonMappingTest(unittest.TestCase):
    def test_dry_run_never_constructs_hardware_and_maps_only_right_delta(self) -> None:
        controller = D3RightArmController(_config())
        self.assertTrue(controller.open())
        controller.align_for_teleop(
            left_target=[50.0] * 7,
            right_target=[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0],
            duration=2.0,
            frequency=100,
        )
        controller.set_joint_target(
            left_target=[-50.0] * 7,
            right_target=[1.2, 2.4, 3.6, 4.8, 6.0, 7.2, 8.4],
            duration=0.1,
            frequency=10,
        )

        action = controller.action_for_dataset(np.zeros(14, dtype=np.float32))
        expected = np.array([0.2, -0.1, 0.3, 0.4, 0.5, 0.6, 0.7], dtype=np.float32)
        np.testing.assert_allclose(action, expected, atol=1e-6)
        np.testing.assert_array_equal(controller.get_joint_state(), np.zeros(7, dtype=np.float32))

    def test_mapping_requires_reference_capture(self) -> None:
        controller = D3RightArmController(_config())
        controller.open()
        with self.assertRaisesRegex(RuntimeError, "capture a D3/exoskeleton reference"):
            controller.set_joint_target([0.0] * 7, [0.0] * 7, 0.1, 10)

    def test_invalid_joint_permutation_is_rejected(self) -> None:
        config = _config()
        config["relative_mapping"]["exo_indices"] = [0] * 7
        with self.assertRaisesRegex(ValueError, "permutation"):
            D3RightArmController(config)

    def test_dry_run_rate_limits_per_command_jump(self) -> None:
        config = _config()
        config["max_joint_step_deg"] = 1.0
        config["max_velocity_deg_s"] = 5.0
        config["max_acceleration_deg_s2"] = 20.0
        controller = D3RightArmController(config)
        controller.open()
        controller.align_for_teleop([0.0] * 7, [0.0] * 7, 2.0, 10)
        controller.set_joint_target([0.0] * 7, [0.1] + [0.0] * 6, 0.1, 10)

        action = controller.action_for_dataset(np.zeros(14, dtype=np.float32))
        # The acceleration limiter is stricter than the legacy per-command
        # step limit on the first 10 Hz command: 20 deg/s^2 * 0.1 s^2.
        self.assertAlmostEqual(float(np.max(np.abs(action))), np.radians(0.2), places=6)

    def test_mapping_uses_shortest_delta_across_encoder_wrap(self) -> None:
        config = _config()
        config["relative_mapping"]["exo_indices"] = list(range(7))
        config["relative_mapping"]["sign"] = [1] * 7
        config["relative_mapping"]["gain"] = [1] * 7
        config["max_velocity_deg_s"] = 1000.0
        config["max_acceleration_deg_s2"] = 100000.0
        controller = D3RightArmController(config)
        controller.open()
        controller.align_for_teleop(
            [0.0] * 7,
            [np.pi - 0.1] + [0.0] * 6,
            2.0,
            10,
        )
        controller.set_joint_target(
            [0.0] * 7,
            [-np.pi + 0.1] + [0.0] * 6,
            0.1,
            10,
        )
        self.assertAlmostEqual(
            float(controller.action_for_dataset(np.zeros(14))[0]),
            0.2,
            places=6,
        )

    def test_first_live_profile_clamps_excursion_from_reference(self) -> None:
        config = _config()
        config["relative_mapping"]["exo_indices"] = list(range(7))
        config["relative_mapping"]["sign"] = [1] * 7
        config["relative_mapping"]["gain"] = [1] * 7
        config["max_reference_delta_deg"] = 5.0
        config["max_velocity_deg_s"] = 1000.0
        config["max_acceleration_deg_s2"] = 100000.0
        controller = D3RightArmController(config)
        controller.open()
        controller.align_for_teleop([0.0] * 7, [0.0] * 7, 2.0, 10)
        controller.set_joint_target([0.0] * 7, [1.0] + [0.0] * 6, 0.1, 10)
        self.assertAlmostEqual(
            float(controller.action_for_dataset(np.zeros(14))[0]),
            np.radians(5.0),
            places=6,
        )

    def test_operator_excursion_saturates_at_soft_limit_without_raising(self) -> None:
        config = _config()
        config["joint_limits_rad"] = [[-1.0, 1.0]] * 7
        config["soft_limit_margin_deg"] = 5.0
        config["relative_mapping"]["exo_indices"] = list(range(7))
        config["relative_mapping"]["sign"] = [1] * 7
        config["relative_mapping"]["gain"] = [1.0] * 7
        controller = D3RightArmController(config)
        controller.open()
        controller.align_for_teleop([0.0] * 7, [0.0] * 7, 2.0, 10)

        controller.set_joint_target([0.0] * 7, [2.0] + [0.0] * 6, 0.1, 10)

        expected = 1.0 - np.radians(5.0)
        self.assertAlmostEqual(
            float(controller.action_for_dataset(np.zeros(14))[0]), expected, places=6
        )
        self.assertEqual(controller._soft_limit_active_joints, (0,))

    def test_recoverable_workspace_rejection_holds_last_safe_command(self) -> None:
        config = _config()
        config["relative_mapping"]["exo_indices"] = list(range(7))
        config["relative_mapping"]["sign"] = [1] * 7
        config["relative_mapping"]["gain"] = [1.0] * 7
        controller = D3RightArmController(config)
        controller.open()
        controller.align_for_teleop([0.0] * 7, [0.0] * 7, 2.0, 10)
        adapter = _RecoverableRejectingAdapter()
        controller._adapter = adapter  # type: ignore[assignment]

        controller.set_joint_target([0.0] * 7, [0.2] + [0.0] * 6, 0.1, 10)

        np.testing.assert_allclose(
            controller.action_for_dataset(np.zeros(14)), np.zeros(7), atol=1e-9
        )
        self.assertEqual(len(adapter.calls), 2)
        np.testing.assert_allclose(adapter.calls[-1], np.zeros(7), atol=1e-9)
        self.assertTrue(controller._recoverable_target_hold)

    def test_planner_velocity_reconciles_to_governed_target(self) -> None:
        controller = D3RightArmController(_config())
        controller.open()
        controller.align_for_teleop([0.0] * 7, [0.0] * 7, 2.0, 10)
        controller._adapter = _ScalingAdapter()  # type: ignore[assignment]

        # Mapping gain is 0.5 and the adapter transmits another 0.5, so a
        # 0.4-rad exoskeleton delta becomes a 0.1-rad sent increment at 10 Hz.
        controller.set_joint_target(
            [0.0] * 7, [0.0, 0.4] + [0.0] * 5, 0.1, 10
        )

        self.assertAlmostEqual(controller._latest_command[0], 0.1, places=6)
        self.assertAlmostEqual(controller._latest_velocity[0], 1.0, places=6)

    def test_dry_run_gripper_maps_pressed_closed_and_released_open(self) -> None:
        config = _config()
        config["gripper"] = {
            "enabled": True,
            "input_min": 512,
            "input_max": 3584,
            "min_opening_m": 0.0,
            "max_opening_m": 0.077,
            "max_delta_m": 0.060,
            "force_n": 3.0,
        }
        controller = D3RightArmController(config)
        controller.open()
        controller.align_for_teleop([0.0] * 7, [0.0] * 7, 2.0, 10)
        controller.capture_gripper_reference(np.array([0, 0, 0, 0, 0, 512]))
        controller.set_gripper_input(np.array([0, 0, 0, 0, 0, 3584]))
        self.assertEqual(controller.get_joint_state().shape, (8,))
        action = controller.action_for_dataset(np.zeros(14, dtype=np.float32))
        self.assertEqual(action.shape, (8,))
        self.assertAlmostEqual(float(action[-1]), 0.0, places=6)

    def test_dry_run_gripper_releases_open_even_if_teleop_began_closed(self) -> None:
        config = _config()
        config["gripper"] = {
            "enabled": True,
            "input_min": 512,
            "input_max": 3584,
            "min_opening_m": 0.0,
            "max_opening_m": 0.077,
            "max_delta_m": 0.060,
            "force_n": 3.0,
        }
        controller = D3RightArmController(config)
        controller._latest_gripper_command_m = 0.0
        controller.open()
        controller.capture_gripper_reference(np.array([0, 0, 0, 0, 0, 3584]))
        controller.set_gripper_input(np.array([0, 0, 0, 0, 0, 512]))

        action = controller.action_for_dataset(np.zeros(14, dtype=np.float32))
        self.assertAlmostEqual(float(action[-1]), 0.077, places=6)

    def test_gripper_feedback_tolerance_accepts_controller_open_rounding(self) -> None:
        config = _config()
        config["gripper"] = {
            "enabled": True,
            "min_opening_m": 0.0,
            "max_opening_m": 0.077,
            "feedback_tolerance_m": 0.0001,
            "max_delta_m": 0.060,
            "force_n": 3.0,
        }
        controller = D3RightArmController(config)
        self.assertTrue(controller._gripper_feedback_in_bounds(0.07700043904852821))
        self.assertFalse(controller._gripper_feedback_in_bounds(0.0772))

    def test_dry_run_startup_pose_sets_forward_ready_state_without_hardware(self) -> None:
        config = _config()
        config["startup_pose"] = {
            "enabled": True,
            "target_joint_rad": [-1.5708, 0, 0, 0, 0, 0, 0],
        }
        controller = D3RightArmController(config)
        controller.open()
        np.testing.assert_allclose(
            controller.get_joint_state(),
            np.array([-1.5708, 0, 0, 0, 0, 0, 0], dtype=np.float32),
        )

    def test_dry_run_startup_trajectory_uses_verified_final_waypoint(self) -> None:
        config = _config()
        config["startup_trajectory"] = {
            "enabled": True,
            "waypoints": [
                {"name": "P0", "joint_rad": [0.0] * 7},
                {"name": "P1", "joint_rad": [0.1] + [0.0] * 6},
            ],
        }
        controller = D3RightArmController(config)
        controller.open()
        np.testing.assert_allclose(
            controller.get_joint_state(),
            np.array([0.1, 0, 0, 0, 0, 0, 0], dtype=np.float32),
        )

    def test_startup_pose_and_trajectory_cannot_be_enabled_together(self) -> None:
        config = _config()
        config["startup_pose"] = {
            "enabled": True,
            "target_joint_rad": [0.0] * 7,
        }
        config["startup_trajectory"] = {
            "enabled": True,
            "waypoints": [
                {"name": "P0", "joint_rad": [0.0] * 7},
                {"name": "P1", "joint_rad": [0.1] + [0.0] * 6},
            ],
        }
        with self.assertRaisesRegex(ValueError, "only one"):
            D3RightArmController(config)

    def test_resume_corridor_uses_small_step_tracking_without_other_joint_gate(self) -> None:
        config = _config()
        config["startup_trajectory"] = {
            "enabled": True,
            "resume_j1_percent_range": [40.0, 60.0],
            "resume_j4_max_percent": 20.0,
            "waypoints": [
                {"name": "P0", "joint_rad": [0.0] * 7},
                {"name": "P3", "joint_rad": [0.01, 0.0, 0.0, -1.54, 0.0, 0.0, 0.0]},
            ],
        }
        controller = D3RightArmController(config)
        # J1 is near the middle of its pendant slider and J4 is below 20%.
        # The remaining joints are deliberately far from P3: they must not
        # affect the resume decision.
        adapter = _StartupAdapter([0.5, 0.2, -0.8, -1.54, 0.6, -0.5, 0.7])
        adapter.settle_target = [0.01, 0.0, 0.0, -1.54, 0.0, 0.0, 0.0]
        controller._adapter = adapter  # type: ignore[assignment]

        with patch.dict(
            os.environ,
            {"D3_STARTUP_TRAJECTORY_EXECUTE": controller.STARTUP_TRAJECTORY_CONFIRMATION},
            clear=False,
        ):
            controller._move_along_startup_trajectory()

        self.assertEqual(adapter.move_calls, [])
        self.assertGreaterEqual(len(adapter.track_calls), 1)
        self.assertEqual(adapter.disarm_reasons, ["startup_trajectory_resume_completed"])


if __name__ == "__main__":
    unittest.main()
