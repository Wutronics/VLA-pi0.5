from __future__ import annotations

import math
import unittest

import numpy as np

from teleoperator.kinematics import (
    CartesianRetargeter,
    QnbotRightArmKinematics,
    RightArmGeometry,
    matrix_to_quaternion_xyzw,
    quaternion_xyzw_to_matrix,
    rotation_matrix_power,
)


class QnbotRightArmKinematicsTest(unittest.TestCase):
    def setUp(self) -> None:
        self.geometry = RightArmGeometry(
            upper_arm_m=0.315,
            forearm_m=0.230,
            handle_offset_m=0.065,
        )
        self.model = QnbotRightArmKinematics(self.geometry)

    def test_measured_neutral_reach_is_610_mm(self) -> None:
        pose = self.model.forward_pose([0.0] * 7)
        np.testing.assert_allclose(pose[:3], [0.0, 0.0, -0.610], atol=1e-12)
        np.testing.assert_allclose(pose[3:], [0.0, 0.0, 0.0, 1.0], atol=1e-12)

    def test_shoulder_pitch_rotates_full_chain(self) -> None:
        pose = self.model.forward_pose([math.pi / 2.0] + [0.0] * 6)
        np.testing.assert_allclose(pose[:3], [-0.610, 0.0, 0.0], atol=1e-12)

    def test_elbow_flexes_only_distal_links(self) -> None:
        joint = [0.0, 0.0, 0.0, math.pi / 2.0, 0.0, 0.0, 0.0]
        pose = self.model.forward_pose(joint)
        np.testing.assert_allclose(pose[:3], [-0.295, 0.0, -0.315], atol=1e-12)

    def test_forearm_roll_changes_orientation_not_straight_arm_position(self) -> None:
        reference = self.model.forward_pose([0.0] * 7)
        rolled = self.model.forward_pose([0.0] * 4 + [math.pi / 3.0, 0.0, 0.0])
        np.testing.assert_allclose(rolled[:3], reference[:3], atol=1e-12)
        self.assertFalse(np.allclose(rolled[3:], reference[3:]))

    def test_wrist_flex_moves_only_handle_offset(self) -> None:
        joint = [0.0] * 5 + [math.pi / 2.0, 0.0]
        pose = self.model.forward_pose(joint)
        np.testing.assert_allclose(pose[:3], [-0.065, 0.0, -0.545], atol=1e-12)

    def test_config_rejects_unphysical_geometry(self) -> None:
        with self.assertRaisesRegex(ValueError, "upper_arm_m"):
            RightArmGeometry(0.0, 0.230, 0.065)

    def test_encoder_zero_and_sign_are_explicit(self) -> None:
        geometry = RightArmGeometry(
            0.315,
            0.230,
            0.065,
            encoder_zero_rad=(0.1,) * 7,
            joint_sign=(-1.0,) * 7,
        )
        model = QnbotRightArmKinematics(geometry)
        np.testing.assert_allclose(model.calibrated_joint_rad([0.2] * 7), [-0.1] * 7)

    def test_rotation_matrix_quaternion_round_trip(self) -> None:
        _, rotation = self.model.forward_matrix([0.2, -0.3, 0.4, 0.5, -0.6, 0.7, -0.8])
        quaternion = matrix_to_quaternion_xyzw(rotation)
        np.testing.assert_allclose(quaternion_xyzw_to_matrix(quaternion), rotation, atol=1e-12)

    def test_rotation_power_scales_angle(self) -> None:
        _, rotation = self.model.forward_matrix([math.pi / 2.0] + [0.0] * 6)
        half = rotation_matrix_power(rotation, 0.5)
        expected = quaternion_xyzw_to_matrix(
            self.model.forward_pose([math.pi / 4.0] + [0.0] * 6)[3:]
        )
        np.testing.assert_allclose(half, expected, atol=1e-12)

    def test_cartesian_retargeter_applies_bounded_gains(self) -> None:
        retargeter = CartesianRetargeter(
            self.model, translation_gain=0.5, orientation_gain=0.0
        )
        retargeter.capture([0.0] * 7, [0.4, -0.2, 0.1, 0.0, 0.0, 0.0, 1.0])
        target = retargeter.map([0.0, 0.0, 0.0, math.pi / 2.0, 0.0, 0.0, 0.0])
        # Elbow flexion moves the distal 295 mm from -Z to -X. At 0.5 gain,
        # the target shifts -147.5 mm in X and +147.5 mm in Z.
        np.testing.assert_allclose(target[:3], [0.2525, -0.2, 0.2475], atol=1e-12)
        np.testing.assert_allclose(target[3:], [0.0, 0.0, 0.0, 1.0], atol=1e-12)

    def test_cartesian_retargeter_requires_reference_capture(self) -> None:
        retargeter = CartesianRetargeter(self.model)
        with self.assertRaisesRegex(RuntimeError, "capture Cartesian"):
            retargeter.map([0.0] * 7)


if __name__ == "__main__":
    unittest.main()
