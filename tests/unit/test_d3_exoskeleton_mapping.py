from __future__ import annotations

import unittest

import numpy as np

from teleoperator.robot_impl.d3_right_robot import D3RightArmController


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

    def test_dry_run_gripper_records_eight_dimensional_state_and_action(self) -> None:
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
        self.assertAlmostEqual(float(action[-1]), 0.017, places=6)


if __name__ == "__main__":
    unittest.main()
