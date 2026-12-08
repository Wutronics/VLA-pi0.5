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
            upper_arm_extension_m=0.012,
            forearm_extension_m=0.012,
        )
        self.model = QnbotRightArmKinematics(self.geometry)

    def test_official_zero_pose_includes_mount_and_structural_offsets(self) -> None:
        pose = self.model.forward_pose([0.0] * 7)
        np.testing.assert_allclose(
            pose[:3], [0.000072, -0.652100, 0.343249], atol=1e-12
        )
        np.testing.assert_allclose(
            pose[3:], [math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)], atol=1e-12
        )

    def test_j1_uses_official_positive_z_axis_before_mount_rotation(self) -> None:
        pose = self.model.forward_pose([math.pi / 2.0] + [0.0] * 6)
        np.testing.assert_allclose(
            pose[:3], [-0.343228, -0.652100, -0.000051], atol=1e-12
        )

    def test_j4_follows_vendor_negative_x_axis(self) -> None:
        joint = [0.0, 0.0, 0.0, math.pi / 2.0, 0.0, 0.0, 0.0]
        pose = self.model.forward_pose(joint)
        np.testing.assert_allclose(
            pose[:3], [0.000072, -0.273800, 0.034949], atol=1e-12
        )

    def test_extensions_modify_only_the_two_vendor_telescopic_segments(self) -> None:
        origins = self.geometry.joint_origins_m
        self.assertAlmostEqual(origins[3, 2], 0.294)
        self.assertAlmostEqual(origins[5, 1], 0.2064)
        self.assertAlmostEqual(self.geometry.nominal_upper_arm_m, 0.294)
        self.assertAlmostEqual(self.geometry.nominal_forearm_m, 0.2064)

    def test_config_rejects_unphysical_geometry(self) -> None:
        with self.assertRaisesRegex(ValueError, "upper_arm_extension_m"):
            RightArmGeometry(-0.001, 0.012)

    def test_encoder_zero_and_sign_are_explicit(self) -> None:
        geometry = RightArmGeometry(
            0.012,
            0.012,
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
        rotation = quaternion_xyzw_to_matrix(
            [0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0)]
        )
        half = rotation_matrix_power(rotation, 0.5)
        expected = quaternion_xyzw_to_matrix(
            [0.0, 0.0, math.sin(math.pi / 8.0), math.cos(math.pi / 8.0)]
        )
        np.testing.assert_allclose(half, expected, atol=1e-12)

    def test_cartesian_retargeter_applies_bounded_gains(self) -> None:
        retargeter = CartesianRetargeter(
            self.model, translation_gain=0.5, orientation_gain=0.0
        )
        retargeter.capture([0.0] * 7, [0.4, -0.2, 0.1, 0.0, 0.0, 0.0, 1.0])
        target = retargeter.map([0.0, 0.0, 0.0, math.pi / 2.0, 0.0, 0.0, 0.0])
        # The full vendor chain includes the elbow and wrist structural
        # offsets. At 0.5 gain the measured delta is applied in torso frame.
        np.testing.assert_allclose(
            target[:3], [0.4, -0.01085, -0.05415], atol=1e-12
        )
        np.testing.assert_allclose(target[3:], [0.0, 0.0, 0.0, 1.0], atol=1e-12)

    def test_cartesian_retargeter_requires_reference_capture(self) -> None:
        retargeter = CartesianRetargeter(self.model)
        with self.assertRaisesRegex(RuntimeError, "capture Cartesian"):
            retargeter.map([0.0] * 7)


if __name__ == "__main__":
    unittest.main()
