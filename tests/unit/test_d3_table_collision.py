from __future__ import annotations

import math
import unittest

from src.robots.d3 import D3TableCollisionGuard, TableCollisionConfig


MEASURED_TABLE = TableCollisionConfig(
    near_x_m=0.29578,
    top_z_m=-0.43940,
    safety_margin_m=0.020,
    path_samples=5,
)

STARTUP_WAYPOINTS = {
    "P0_park": [-0.000161, -0.000782, -0.000644, -0.000552, -0.000023, -0.000015, 0.0],
    "P1_rear_clear": [0.536188, 0.000729, -0.000422, -0.000207, -0.000023, -0.000031, -0.000023],
    "P2_raise_forward": [0.537423, 0.000721, -0.000422, -1.540071, -0.000031, 0.000031, -0.000023],
    "P2a_lower_clearance": [0.537423, 0.000721, -0.000422, -1.610000, -0.000031, 0.000031, -0.000023],
    "P2b_rear_clearance": [0.610000, 0.000721, -0.000422, -1.610000, -0.000031, 0.000031, -0.000023],
    "P2c_lower_clearance": [0.610000, 0.000721, -0.000422, -1.760000, -0.000031, 0.000031, -0.000023],
    "P2d_rear_clearance": [0.680000, 0.000721, -0.000422, -1.760000, -0.000031, 0.000031, -0.000023],
    "P2e_raise_over_edge": [0.680000, 0.000721, -0.000422, -1.970000, -0.000031, 0.000031, -0.000023],
    "P2f_move_forward_above_table": [0.010132, 0.000721, -0.000422, -1.970000, -0.000031, 0.000031, -0.000023],
    "P3_ready": [0.010132, 0.000690, -0.000407, -1.539902, -0.000038, 0.000038, -0.000023],
}


class D3TableCollisionGuardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.guard = D3TableCollisionGuard(MEASURED_TABLE)

    def test_validated_startup_waypoints_clear_inflated_table(self) -> None:
        for name, joint in STARTUP_WAYPOINTS.items():
            with self.subTest(name=name):
                self.assertEqual(self.guard.colliding_bodies(joint), ())

    def test_pose_under_forward_table_is_rejected(self) -> None:
        collision = self.guard.colliding_bodies([-0.8, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.assertIn("link7-RIGHT", collision)
        self.assertIn("gripper_right-RIGHT", collision)

    def test_interpolated_path_reports_first_collision(self) -> None:
        result = self.guard.first_path_collision(
            STARTUP_WAYPOINTS["P3_ready"],
            [-0.8, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        self.assertIsNotNone(result)
        assert result is not None
        self.assertGreater(result.path_fraction, 0.0)
        self.assertLessEqual(result.path_fraction, 1.0)

    def test_large_move_uses_adaptive_samples(self) -> None:
        sparse_guard = D3TableCollisionGuard(
            TableCollisionConfig(
                near_x_m=MEASURED_TABLE.near_x_m,
                top_z_m=MEASURED_TABLE.top_z_m,
                safety_margin_m=MEASURED_TABLE.safety_margin_m,
                path_samples=2,
                max_joint_sample_step_rad=math.radians(2.0),
            )
        )
        result = sparse_guard.first_path_collision(
            STARTUP_WAYPOINTS["P2_raise_forward"],
            STARTUP_WAYPOINTS["P3_ready"],
        )
        self.assertIsNotNone(result)

    def test_existing_p2_to_p3_startup_arc_is_rejected(self) -> None:
        result = self.guard.first_path_collision(
            STARTUP_WAYPOINTS["P2_raise_forward"],
            STARTUP_WAYPOINTS["P3_ready"],
        )
        self.assertIsNotNone(result)
        assert result is not None
        self.assertIn("gripper_right-RIGHT", result.body_names)

    def test_detoured_startup_path_clears_inflated_table(self) -> None:
        names = list(STARTUP_WAYPOINTS)
        for start_name, target_name in zip(names, names[1:]):
            with self.subTest(start=start_name, target=target_name):
                result = self.guard.first_path_collision(
                    STARTUP_WAYPOINTS[start_name],
                    STARTUP_WAYPOINTS[target_name],
                )
                self.assertIsNone(result)

    def test_invalid_margin_is_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, "safety_margin_m"):
            TableCollisionConfig(0.3, -0.4, safety_margin_m=-0.01)

    def test_invalid_joint_sampling_step_is_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, "max_joint_sample_step_rad"):
            TableCollisionConfig(0.3, -0.4, max_joint_sample_step_rad=0.0)


if __name__ == "__main__":
    unittest.main()
