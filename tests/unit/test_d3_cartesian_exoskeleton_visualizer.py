from __future__ import annotations

import importlib.util
from pathlib import Path
import unittest

import numpy as np


SCRIPT = (
    Path(__file__).resolve().parents[2]
    / "scripts/simulation/d3_cartesian_exoskeleton_visualizer.py"
)
SPEC = importlib.util.spec_from_file_location(
    "d3_cartesian_exoskeleton_visualizer", SCRIPT
)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


class JointVelocityAccelerationLimiterTest(unittest.TestCase):
    def test_velocity_and_acceleration_are_bounded(self) -> None:
        limiter = MODULE.JointVelocityAccelerationLimiter(
            [0.0] * 7, [1.0] * 7, [2.0] * 7
        )
        first = limiter.update([10.0] * 7, 0.1)
        second = limiter.update([10.0] * 7, 0.1)
        np.testing.assert_allclose(first, [0.02] * 7)
        np.testing.assert_allclose(second, [0.06] * 7)

    def test_small_target_does_not_overshoot(self) -> None:
        limiter = MODULE.JointVelocityAccelerationLimiter(
            [0.0] * 7, [10.0] * 7, [100.0] * 7
        )
        np.testing.assert_allclose(
            limiter.update([0.001] * 7, 0.1), [0.001] * 7
        )
        np.testing.assert_allclose(limiter.velocity, [0.0] * 7)

    def test_reset_clears_velocity(self) -> None:
        limiter = MODULE.JointVelocityAccelerationLimiter(
            [0.0] * 7, [1.0] * 7, [2.0] * 7
        )
        limiter.update([1.0] * 7, 0.1)
        limiter.reset([0.5] * 7)
        np.testing.assert_allclose(limiter.position, [0.5] * 7)
        np.testing.assert_allclose(limiter.velocity, [0.0] * 7)


class CartesianPoseStepperTest(unittest.TestCase):
    def test_translation_is_bounded_without_advancing_until_accepted(self) -> None:
        stepper = MODULE.CartesianPoseStepper(
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            maximum_translation_speed_m_s=0.5,
            maximum_orientation_speed_rad_s=np.deg2rad(90.0),
        )
        proposed = stepper.propose(
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], 0.02
        )

        self.assertAlmostEqual(proposed[0], 0.01)
        self.assertAlmostEqual(stepper.pose[0], 0.0)
        stepper.accept(proposed)
        self.assertAlmostEqual(stepper.pose[0], 0.01)

    def test_orientation_is_bounded(self) -> None:
        stepper = MODULE.CartesianPoseStepper(
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            maximum_translation_speed_m_s=0.5,
            maximum_orientation_speed_rad_s=np.deg2rad(90.0),
        )
        desired = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            np.sin(np.deg2rad(45.0)),
            np.cos(np.deg2rad(45.0)),
        ]

        proposed = stepper.propose(desired, 0.02)

        angle = MODULE.quaternion_angle_rad(stepper.pose[3:], proposed[3:])
        self.assertAlmostEqual(np.rad2deg(angle), 1.8, places=6)

    def test_fractional_retry_stays_between_last_safe_and_bounded_pose(self) -> None:
        start = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        end = [0.04, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

        halfway = MODULE._interpolate_pose(start, end, 0.5)

        self.assertAlmostEqual(halfway[0], 0.02)
        np.testing.assert_allclose(halfway[3:], [0.0, 0.0, 0.0, 1.0])


class ValidatedInverseKinematicsTest(unittest.TestCase):
    class FakeSimulation:
        def __init__(self, candidate: list[float], solved_pose: list[float]) -> None:
            self.candidate = candidate
            self.solved_pose = solved_pose

        def inverse_kinematics(self, pose, *, reference_joint_rad):
            return self.candidate

        def forward_kinematics(self, joint_position_rad):
            return self.solved_pose

    def test_accepts_continuous_solution_with_small_fk_residual(self) -> None:
        target = [0.2, -0.1, -0.3, 0.0, 0.0, 0.0, 1.0]
        candidate = np.deg2rad([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        sim = self.FakeSimulation(candidate.tolist(), target)

        solved, maximum_step, position_error, orientation_error = (
            MODULE._validated_inverse_kinematics(
                sim,
                target,
                [0.0] * 7,
                maximum_joint_step_rad=np.deg2rad(6.0),
                maximum_position_error_m=0.01,
                maximum_orientation_error_rad=np.deg2rad(2.0),
            )
        )

        np.testing.assert_allclose(solved, candidate)
        self.assertAlmostEqual(np.rad2deg(maximum_step), 1.0)
        self.assertAlmostEqual(position_error, 0.0)
        self.assertAlmostEqual(orientation_error, 0.0)

    def test_rejects_distant_ik_branch(self) -> None:
        target = [0.2, -0.1, -0.3, 0.0, 0.0, 0.0, 1.0]
        candidate = np.deg2rad([25.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        sim = self.FakeSimulation(candidate.tolist(), target)

        with self.assertRaisesRegex(MODULE.IKSolutionRejected, "25.00 deg") as ctx:
            MODULE._validated_inverse_kinematics(
                sim,
                target,
                [0.0] * 7,
                maximum_joint_step_rad=np.deg2rad(6.0),
                maximum_position_error_m=0.01,
                maximum_orientation_error_rad=np.deg2rad(2.0),
            )

        self.assertEqual(ctx.exception.reason, "joint_branch_jump")

    def test_rejects_false_success_with_large_fk_residual(self) -> None:
        target = [0.2, -0.1, -0.3, 0.0, 0.0, 0.0, 1.0]
        solved_pose = [0.25, -0.1, -0.3, 0.0, 0.0, 0.0, 1.0]
        sim = self.FakeSimulation([0.0] * 7, solved_pose)

        with self.assertRaises(MODULE.IKSolutionRejected) as ctx:
            MODULE._validated_inverse_kinematics(
                sim,
                target,
                [0.0] * 7,
                maximum_joint_step_rad=np.deg2rad(6.0),
                maximum_position_error_m=0.01,
                maximum_orientation_error_rad=np.deg2rad(2.0),
            )

        self.assertEqual(ctx.exception.reason, "position_residual")

    def test_rejects_candidate_inside_joint_soft_limit_margin(self) -> None:
        target = [0.2, -0.1, -0.3, 0.0, 0.0, 0.0, 1.0]
        candidate = np.deg2rad([-119.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        sim = self.FakeSimulation(candidate.tolist(), target)
        limits = np.deg2rad([[-120.0, 120.0]] * 7)

        with self.assertRaises(MODULE.IKSolutionRejected) as ctx:
            MODULE._validated_inverse_kinematics(
                sim,
                target,
                np.deg2rad([-118.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                maximum_joint_step_rad=np.deg2rad(6.0),
                maximum_position_error_m=0.01,
                maximum_orientation_error_rad=np.deg2rad(2.0),
                joint_limits_rad=limits,
                joint_limit_margin_rad=np.deg2rad(2.0),
            )

        self.assertEqual(ctx.exception.reason, "joint_soft_limit")


class StartupWaypointTest(unittest.TestCase):
    def test_extracts_operator_verified_ready_path(self) -> None:
        config = {
            "robot": {
                "startup_trajectory": {
                    "enabled": True,
                    "waypoints": [
                        {"name": "P0", "joint_rad": [0.0] * 7},
                        {"name": "P3_ready", "joint_rad": [0.1] * 7},
                    ],
                }
            }
        }
        waypoints = MODULE._configured_startup_waypoints(config)
        self.assertEqual([name for name, _ in waypoints], ["P0", "P3_ready"])
        np.testing.assert_allclose(waypoints[-1][1], [0.1] * 7)

    def test_rejects_disabled_startup_path(self) -> None:
        with self.assertRaisesRegex(ValueError, "must be enabled"):
            MODULE._configured_startup_waypoints(
                {"robot": {"startup_trajectory": {"enabled": False}}}
            )

if __name__ == "__main__":
    unittest.main()
