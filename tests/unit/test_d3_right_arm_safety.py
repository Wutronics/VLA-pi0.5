from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from src.robots.d3 import (
    D3TableCollisionGuard,
    D3RightArmSafetyAdapter,
    LatchedTableHazard,
    RightArmSafetyConfig,
    SafetyViolation,
    TableCollisionConfig,
)


class _FakeD3Client:
    """In-memory SDK double; no test in this module contacts a controller."""

    def __init__(self) -> None:
        self.left_position = [0.0] * 7
        self.right_position = [0.0] * 7
        self.calls: list[tuple[str, object]] = []

    @staticmethod
    def _config() -> dict[str, object]:
        return {"dof": 7, "limit_lower": [-1.0] * 7, "limit_upper": [1.0] * 7}

    def get_left_config(self) -> dict[str, object]:
        self.calls.append(("get_left_config", None))
        return self._config()

    def get_right_config(self) -> dict[str, object]:
        self.calls.append(("get_right_config", None))
        return self._config()

    def get_left_status(self) -> dict[str, object]:
        self.calls.append(("get_left_status", None))
        return {"arm_is_connected": True}

    def get_right_status(self) -> dict[str, object]:
        self.calls.append(("get_right_status", None))
        return {"servo": 1, "fsm_state": "POSITION", "motion_state": 1}

    def get_left_joint_pos(self) -> list[float]:
        self.calls.append(("get_left_joint_pos", None))
        return self.left_position.copy()

    def get_right_joint_pos(self) -> list[float]:
        self.calls.append(("get_right_joint_pos", None))
        return self.right_position.copy()

    def get_right_joint_vel(self) -> list[float]:
        self.calls.append(("get_right_joint_vel", None))
        return [0.0] * 7

    def forward_kine_right(
        self, tool_index: int, jnt_value: list[float], quat_pose: list[float]
    ) -> int:
        self.calls.append(("forward_kine_right", (tool_index, jnt_value.copy())))
        # Minimal deterministic FK double: joint 0 negative is in front,
        # matching the validated D3 model convention used by this project.
        quat_pose.extend([-float(jnt_value[0]), -0.202, 0.0, 0.0, 0.0, 0.0, 1.0])
        return 1

    def inverse_kine_right(
        self,
        tool_index: int,
        quat_pose: list[float],
        ref_joint: list[float],
        jnt_value: list[float],
    ) -> int:
        self.calls.append(
            (
                "inverse_kine_right",
                (tool_index, quat_pose.copy(), ref_joint.copy()),
            )
        )
        jnt_value.extend(ref_joint)
        return 1

    def move_right_joint(self, targets: list[float], desire_time: float, is_sync: bool) -> int:
        self.calls.append(("move_right_joint", (targets, desire_time, is_sync)))
        self.right_position = targets.copy()
        return 1

    def track_right_joint(self, targets: list[float], eeff_pos: float = -1.0) -> int:
        self.calls.append(("track_right_joint", (targets, eeff_pos)))
        return 1

    def get_right_eeff_connect(self) -> bool:
        self.calls.append(("get_right_eeff_connect", None))
        return True

    def get_right_eeff_state(self) -> int:
        self.calls.append(("get_right_eeff_state", None))
        return 1

    def get_right_gripper_pos(self) -> float:
        self.calls.append(("get_right_gripper_pos", None))
        return 0.04

    def set_right_gripper(self, pos: float, tau: float = 10.0) -> int:
        self.calls.append(("set_right_gripper", (pos, tau)))
        return 1

    def task_stop(self) -> int:
        self.calls.append(("task_stop", None))
        return 1

    def disconnect(self) -> int:
        self.calls.append(("disconnect", None))
        return 1


class D3RightArmSafetyAdapterTest(unittest.TestCase):
    def setUp(self) -> None:
        self.client = _FakeD3Client()
        self.adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(max_joint_step_rad=0.05, minimum_move_duration_s=3.0),
        )

    def test_constructor_has_no_sdk_side_effect(self) -> None:
        self.assertEqual(self.client.calls, [])

    def test_fk_and_reference_seeded_ik_are_computational_only(self) -> None:
        pose = self.adapter.forward_kinematics_right([0.0] * 7)
        solved = self.adapter.inverse_kinematics_right(pose, [0.0] * 7)

        self.assertEqual(len(pose), 7)
        self.assertEqual(solved, (0.0,) * 7)
        call_names = [name for name, _ in self.client.calls]
        self.assertEqual(call_names, ["forward_kine_right", "inverse_kine_right"])
        self.assertNotIn("move_right_joint", call_names)
        self.assertNotIn("track_right_joint", call_names)

    def test_move_requires_explicit_preflight_and_arm(self) -> None:
        with self.assertRaisesRegex(SafetyViolation, "motion is not armed"):
            self.adapter.move_joint([0.01] + [0.0] * 6, duration_s=3.0)
        self.assertFalse(any(name == "move_right_joint" for name, _ in self.client.calls))

    def test_move_is_right_only_and_writes_audit_log(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            log_path = Path(directory) / "right-arm.jsonl"
            adapter = D3RightArmSafetyAdapter(
                self.client,
                RightArmSafetyConfig(
                    max_joint_step_rad=0.05,
                    minimum_move_duration_s=3.0,
                    log_path=log_path,
                ),
            )
            adapter.arm_motion()
            after = adapter.move_joint([0.02] + [0.0] * 6, duration_s=3.0)

            self.assertEqual(after.right_joint_position_rad[0], 0.02)
            move_calls = [payload for name, payload in self.client.calls if name == "move_right_joint"]
            self.assertEqual(move_calls, [([0.02] + [0.0] * 6, 3.0, True)])
            self.assertFalse(any(name.startswith("move_left") for name, _ in self.client.calls))
            self.assertIn("right_move_joint_completed", log_path.read_text(encoding="utf-8"))

    def test_rejects_target_above_step_limit_without_sending_motion(self) -> None:
        self.adapter.arm_motion()
        with self.assertRaisesRegex(SafetyViolation, "feedback-error limit"):
            self.adapter.move_joint([0.06] + [0.0] * 6, duration_s=3.0)
        self.assertFalse(any(name == "move_right_joint" for name, _ in self.client.calls))

    def test_tracking_is_disabled_by_default(self) -> None:
        self.adapter.arm_motion()
        with self.assertRaisesRegex(SafetyViolation, "tracking is disabled"):
            self.adapter.track_joint([0.01] + [0.0] * 6)
        self.assertFalse(any(name == "track_right_joint" for name, _ in self.client.calls))

    def test_close_only_disconnects_when_tracking_is_not_active(self) -> None:
        self.adapter.close()
        self.assertEqual(self.client.calls, [("disconnect", None)])

    def test_stop_motion_calls_verified_global_stop_and_disarms(self) -> None:
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=0.05,
            ),
        )
        adapter.arm_motion()
        adapter.track_joint([0.01] + [0.0] * 6)
        adapter.stop_motion("test_stop")

        self.assertTrue(any(name == "task_stop" for name, _ in self.client.calls))
        with self.assertRaisesRegex(SafetyViolation, "motion is not armed"):
            adapter.track_joint([0.02] + [0.0] * 6)

    def test_tracking_hot_path_reads_only_right_feedback(self) -> None:
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=0.05,
            ),
        )
        adapter.arm_motion()
        self.client.calls.clear()

        adapter.track_joint([0.01] + [0.0] * 6)

        call_names = [name for name, _ in self.client.calls]
        self.assertIn("get_right_joint_pos", call_names)
        self.assertIn("track_right_joint", call_names)
        self.assertNotIn("get_left_config", call_names)
        self.assertNotIn("get_right_config", call_names)
        self.assertNotIn("get_left_status", call_names)
        self.assertNotIn("get_left_joint_pos", call_names)
        self.assertNotIn("get_right_joint_vel", call_names)

    def test_tracking_clamps_feedback_lead_without_stopping(self) -> None:
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=0.05,
            ),
        )
        adapter.arm_motion()

        sent = adapter.track_joint([0.20] + [0.0] * 6)

        self.assertAlmostEqual(sent[0], 0.05)
        track_calls = [
            payload for name, payload in self.client.calls if name == "track_right_joint"
        ]
        self.assertEqual(track_calls[-1], ([0.05] + [0.0] * 6, -1.0))

    def test_tracking_uses_per_joint_feedback_windows(self) -> None:
        hard = (0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35)
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=hard,
            ),
        )
        adapter.arm_motion()

        sent = adapter.track_joint([0.5] * 7)

        for actual, expected in zip(sent, hard):
            self.assertAlmostEqual(actual, expected)

    def test_tracking_soft_governor_reduces_increment_before_hard_window(self) -> None:
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=0.20,
                soft_joint_step_rad=0.10,
            ),
        )
        adapter.arm_motion()
        first = adapter.track_joint([0.08] + [0.0] * 6)
        second = adapter.track_joint([0.16] + [0.0] * 6)
        third = adapter.track_joint([0.24] + [0.0] * 6)

        self.assertAlmostEqual(first[0], 0.08)
        self.assertAlmostEqual(second[0], 0.16)
        # Previous lead is 0.16: the next 0.08 increment is scaled by 0.4.
        self.assertAlmostEqual(third[0], 0.192)
        self.assertLess(third[0], 0.20)

    def test_synchronized_return_governs_all_joints_by_one_scale(self) -> None:
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=0.05,
                soft_joint_step_rad=0.02,
            ),
        )
        adapter.arm_motion()
        first = adapter.track_joint([0.03, 0.01] + [0.0] * 5, synchronized_path=True)
        second = adapter.track_joint([0.04, 0.04] + [0.0] * 5, synchronized_path=True)
        ratio_j0 = (second[0] - first[0]) / (0.04 - first[0])
        ratio_j1 = (second[1] - first[1]) / (0.04 - first[1])
        self.assertAlmostEqual(ratio_j0, ratio_j1)
        self.assertLess(ratio_j0, 1.0)

    def test_soft_feedback_window_must_be_inside_hard_window(self) -> None:
        with self.assertRaisesRegex(ValueError, "soft_joint_step_rad"):
            D3RightArmSafetyAdapter(
                self.client,
                RightArmSafetyConfig(
                    max_joint_step_rad=0.10,
                    soft_joint_step_rad=0.10,
                ),
            )

    def test_workspace_guard_rejects_rear_wrist_target_before_tracking(self) -> None:
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=0.05,
                min_flange_x_m=0.03,
                flange_tool_index=0,
            ),
        )
        adapter.arm_motion()
        with self.assertRaisesRegex(SafetyViolation, "behind the configured torso"):
            adapter.track_joint([0.10] + [0.0] * 6)
        self.assertTrue(any(name == "forward_kine_right" for name, _ in self.client.calls))
        self.assertFalse(any(name == "track_right_joint" for name, _ in self.client.calls))

    def test_workspace_guard_allows_forward_wrist_target(self) -> None:
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=0.05,
                min_flange_x_m=0.03,
            ),
        )
        adapter.arm_motion()
        adapter.track_joint([-0.04] + [0.0] * 6)
        self.assertTrue(any(name == "track_right_joint" for name, _ in self.client.calls))

    def test_table_guard_rejects_full_arm_collision_before_tracking(self) -> None:
        table_guard = D3TableCollisionGuard(
            TableCollisionConfig(
                near_x_m=0.29578,
                top_z_m=-0.43940,
                safety_margin_m=0.020,
                path_samples=5,
            )
        )
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=1.0,
                table_collision_guard=table_guard,
            ),
        )
        adapter.arm_motion()
        with self.assertRaisesRegex(SafetyViolation, "inflated table block"):
            adapter.track_joint([-0.8] + [0.0] * 6)
        self.assertFalse(any(name == "track_right_joint" for name, _ in self.client.calls))
        self.assertTrue(any(name == "task_stop" for name, _ in self.client.calls))
        with self.assertRaises(LatchedTableHazard):
            adapter.arm_motion()
        with self.assertRaises(LatchedTableHazard):
            adapter.track_joint([0.0] * 7)
        with self.assertRaises(LatchedTableHazard):
            adapter.set_right_gripper(0.04, force_n=3.0)
        self.assertFalse(any(name == "set_right_gripper" for name, _ in self.client.calls))

    def test_table_hazard_persists_across_adapter_restart(self) -> None:
        guard = D3TableCollisionGuard(TableCollisionConfig(0.29578, -0.43940))
        with tempfile.TemporaryDirectory() as directory:
            latch_path = Path(directory) / "table_lockout.json"
            config = RightArmSafetyConfig(
                tracking_enabled=True,
                global_task_stop_verified=True,
                max_joint_step_rad=1.0,
                table_collision_guard=guard,
                table_hazard_latch_path=latch_path,
            )
            adapter = D3RightArmSafetyAdapter(self.client, config)
            adapter.arm_motion()
            with self.assertRaises(LatchedTableHazard):
                adapter.track_joint([-0.8] + [0.0] * 6)
            self.assertTrue(latch_path.exists())
            assert "predicted_table_collision" in latch_path.read_text()
            restarted = D3RightArmSafetyAdapter(self.client, config)
            self.client.calls.clear()
            with self.assertRaises(LatchedTableHazard):
                restarted.arm_motion()
            self.assertEqual(self.client.calls, [])

    def test_gripper_requires_arm_preflight_then_uses_right_endpoint_only(self) -> None:
        with self.assertRaisesRegex(SafetyViolation, "motion is not armed"):
            self.adapter.set_right_gripper(0.03, force_n=3.0)
        self.adapter.arm_motion()
        self.assertEqual(self.adapter.read_right_gripper(), 0.04)
        self.assertEqual(self.adapter.set_right_gripper(0.03, force_n=3.0), 0.03)
        calls = [payload for name, payload in self.client.calls if name == "set_right_gripper"]
        self.assertEqual(calls, [(0.03, 3.0)])

    def test_gripper_force_ceiling_is_configurable(self) -> None:
        adapter = D3RightArmSafetyAdapter(
            self.client,
            RightArmSafetyConfig(max_gripper_force_n=15.0),
        )
        adapter.arm_motion()
        self.assertEqual(adapter.set_right_gripper(0.03, force_n=15.0), 0.03)
        with self.assertRaisesRegex(SafetyViolation, "15] N"):
            adapter.set_right_gripper(0.03, force_n=15.1)


if __name__ == "__main__":
    unittest.main()
