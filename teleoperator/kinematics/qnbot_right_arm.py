"""Qnbot Exo Std right-arm kinematics and Cartesian retargeting.

The chain below is transcribed from Qnbot's public ``qnbot-exo-std-demo``
Xacro instead of approximating the wearable as three collinear links.  The
official model contains non-coincident shoulder, elbow, and wrist axes plus a
fixed right-arm mount transform.  Site configuration only supplies the two
telescopic extensions and encoder calibration.

Lengths and positions use metres; angles use radians.  The forward pose is
expressed in the exoskeleton torso/base frame.  Live robot motion remains
gated separately by ``encoder_frame_verified`` and ``control_enabled``.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Mapping

import numpy as np


# Qnbot Exo Std nominal right-arm model, copied from the vendor Xacro:
# https://github.com/Qnbot-QinengRobotics/qnbot-exo-std-demo
# Joint origins are parent-link to child-joint translations at the minimum
# telescopic setting.  Extensions are applied to J3->J4 (+Z) and J5->J6 (+Y).
EXO_STD_RIGHT_MOUNT_ORIGIN_M = np.array([0.0, -0.147, 0.0], dtype=np.float64)
EXO_STD_RIGHT_MOUNT_RPY_RAD = (math.pi / 2.0, 0.0, 0.0)
EXO_STD_RIGHT_JOINT_ORIGINS_M = np.array(
    [
        [0.000072, -0.000051, 0.024300],
        [0.0, -0.011000, 0.094500],
        [0.0, 0.011000, 0.057300],
        [0.011000, 0.0, 0.282000],
        [-0.011000, 0.066900, 0.035000],
        [-0.011000, 0.194400, 0.0],
        [0.011000, 0.0, -0.052300],
    ],
    dtype=np.float64,
)
EXO_STD_RIGHT_JOINT_AXES = np.array(
    [
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)
EXO_STD_RIGHT_HANDLER_ORIGIN_M = np.array([0.0, 0.070000, 0.052300])


def _vector(values: Iterable[float], length: int, label: str) -> np.ndarray:
    result = np.asarray(list(values), dtype=np.float64)
    if result.shape != (length,) or not np.isfinite(result).all():
        raise ValueError(f"{label} must contain {length} finite values")
    return result


def _rotation(axis: str, angle: float) -> np.ndarray:
    cosine = math.cos(angle)
    sine = math.sin(angle)
    if axis == "x":
        return np.array(
            [[1.0, 0.0, 0.0], [0.0, cosine, -sine], [0.0, sine, cosine]],
            dtype=np.float64,
        )
    if axis == "y":
        return np.array(
            [[cosine, 0.0, sine], [0.0, 1.0, 0.0], [-sine, 0.0, cosine]],
            dtype=np.float64,
        )
    if axis == "z":
        return np.array(
            [[cosine, -sine, 0.0], [sine, cosine, 0.0], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
    raise ValueError(f"unsupported joint axis {axis!r}; expected x, y, or z")


def _axis_angle_rotation(axis_xyz: Iterable[float], angle: float) -> np.ndarray:
    """Return a Rodrigues rotation for a finite unit axis."""
    axis = _vector(axis_xyz, 3, "joint axis")
    norm = float(np.linalg.norm(axis))
    if not math.isclose(norm, 1.0, rel_tol=0.0, abs_tol=1e-9):
        raise ValueError("joint axis must be a unit vector")
    x, y, z = axis
    skew = np.array(
        [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]], dtype=np.float64
    )
    return (
        np.eye(3, dtype=np.float64)
        + math.sin(angle) * skew
        + (1.0 - math.cos(angle)) * (skew @ skew)
    )


def _rpy_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis RPY rotation (Rz(yaw) @ Ry(pitch) @ Rx(roll))."""
    return _rotation("z", yaw) @ _rotation("y", pitch) @ _rotation("x", roll)


def matrix_to_quaternion_xyzw(matrix: np.ndarray) -> np.ndarray:
    """Convert a proper 3x3 rotation matrix to a normalized XYZW quaternion."""
    rotation = np.asarray(matrix, dtype=np.float64)
    if rotation.shape != (3, 3) or not np.isfinite(rotation).all():
        raise ValueError("rotation matrix must be finite and 3x3")
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        quaternion = np.array(
            [
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
                0.25 * scale,
            ]
        )
    else:
        diagonal = np.diag(rotation)
        index = int(np.argmax(diagonal))
        if index == 0:
            scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            quaternion = np.array(
                [
                    0.25 * scale,
                    (rotation[0, 1] + rotation[1, 0]) / scale,
                    (rotation[0, 2] + rotation[2, 0]) / scale,
                    (rotation[2, 1] - rotation[1, 2]) / scale,
                ]
            )
        elif index == 1:
            scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            quaternion = np.array(
                [
                    (rotation[0, 1] + rotation[1, 0]) / scale,
                    0.25 * scale,
                    (rotation[1, 2] + rotation[2, 1]) / scale,
                    (rotation[0, 2] - rotation[2, 0]) / scale,
                ]
            )
        else:
            scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            quaternion = np.array(
                [
                    (rotation[0, 2] + rotation[2, 0]) / scale,
                    (rotation[1, 2] + rotation[2, 1]) / scale,
                    0.25 * scale,
                    (rotation[1, 0] - rotation[0, 1]) / scale,
                ]
            )
    norm = float(np.linalg.norm(quaternion))
    if norm <= 0.0:
        raise ValueError("rotation matrix produced a zero quaternion")
    quaternion /= norm
    # q and -q describe the same rotation. A non-negative scalar component
    # makes offline output deterministic and avoids artificial sign flips.
    if quaternion[3] < 0.0:
        quaternion *= -1.0
    return quaternion


def quaternion_xyzw_to_matrix(quaternion_xyzw: Iterable[float]) -> np.ndarray:
    """Convert a finite XYZW quaternion to a 3x3 rotation matrix."""
    quaternion = _vector(quaternion_xyzw, 4, "quaternion")
    norm = float(np.linalg.norm(quaternion))
    if norm <= 0.0:
        raise ValueError("quaternion must have a non-zero norm")
    x, y, z, w = quaternion / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def quaternion_angle_rad(first_xyzw: Iterable[float], second_xyzw: Iterable[float]) -> float:
    """Return the unsigned shortest rotation angle between two quaternions."""
    first = _vector(first_xyzw, 4, "first quaternion")
    second = _vector(second_xyzw, 4, "second quaternion")
    first /= np.linalg.norm(first)
    second /= np.linalg.norm(second)
    dot = float(np.clip(abs(np.dot(first, second)), 0.0, 1.0))
    return 2.0 * math.acos(dot)


def rotation_matrix_power(matrix: np.ndarray, gain: float) -> np.ndarray:
    """Scale a 3-D rotation angle while preserving its axis."""
    rotation = np.asarray(matrix, dtype=np.float64)
    if rotation.shape != (3, 3) or not np.isfinite(rotation).all():
        raise ValueError("rotation matrix must be finite and 3x3")
    if not math.isfinite(gain) or gain < 0.0:
        raise ValueError("rotation gain must be finite and non-negative")
    cosine = float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0))
    angle = math.acos(cosine)
    if angle < 1e-10 or gain == 0.0:
        return np.eye(3, dtype=np.float64)
    sine = math.sin(angle)
    if abs(sine) > 1e-7:
        axis = np.array(
            [
                rotation[2, 1] - rotation[1, 2],
                rotation[0, 2] - rotation[2, 0],
                rotation[1, 0] - rotation[0, 1],
            ],
            dtype=np.float64,
        ) / (2.0 * sine)
    else:
        # At pi, the skew-symmetric part vanishes. The eigenvector belonging
        # to eigenvalue +1 is the rotation axis.
        eigenvalues, eigenvectors = np.linalg.eig(rotation)
        axis = np.real(eigenvectors[:, int(np.argmin(np.abs(eigenvalues - 1.0)))])
    axis /= np.linalg.norm(axis)
    scaled = angle * gain
    skew = np.array(
        [
            [0.0, -axis[2], axis[1]],
            [axis[2], 0.0, -axis[0]],
            [-axis[1], axis[0], 0.0],
        ],
        dtype=np.float64,
    )
    return np.eye(3) + math.sin(scaled) * skew + (1.0 - math.cos(scaled)) * (skew @ skew)


@dataclass(frozen=True)
class RightArmGeometry:
    """Official Exo Std geometry plus site-specific telescopic extension."""

    upper_arm_extension_m: float = 0.0
    forearm_extension_m: float = 0.0
    encoder_zero_rad: tuple[float, ...] = (0.0,) * 7
    joint_sign: tuple[float, ...] = (1.0,) * 7
    encoder_frame_verified: bool = False

    def __post_init__(self) -> None:
        for name in ("upper_arm_extension_m", "forearm_extension_m"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0 or value > 0.25:
                raise ValueError(f"{name} must be finite and in [0, 0.25] m")
        zero = _vector(self.encoder_zero_rad, 7, "encoder_zero_rad")
        sign = _vector(self.joint_sign, 7, "joint_sign")
        if not np.isin(sign, (-1.0, 1.0)).all():
            raise ValueError("joint_sign values must be +1 or -1")
        object.__setattr__(self, "encoder_zero_rad", tuple(zero.tolist()))
        object.__setattr__(self, "joint_sign", tuple(sign.tolist()))

    @property
    def joint_origins_m(self) -> np.ndarray:
        origins = EXO_STD_RIGHT_JOINT_ORIGINS_M.copy()
        origins[3, 2] += self.upper_arm_extension_m
        origins[5, 1] += self.forearm_extension_m
        return origins

    @property
    def nominal_upper_arm_m(self) -> float:
        return 0.282 + self.upper_arm_extension_m

    @property
    def nominal_forearm_m(self) -> float:
        return 0.1944 + self.forearm_extension_m

    @classmethod
    def from_config(cls, config: Mapping[str, object]) -> "RightArmGeometry":
        """Build geometry from an ``exo.kinematics`` YAML mapping."""
        return cls(
            upper_arm_extension_m=float(config["upper_arm_extension_m"]),
            forearm_extension_m=float(config["forearm_extension_m"]),
            encoder_zero_rad=tuple(config.get("encoder_zero_rad", (0.0,) * 7)),
            joint_sign=tuple(config.get("joint_sign", (1.0,) * 7)),
            encoder_frame_verified=bool(config.get("encoder_frame_verified", False)),
        )


class QnbotRightArmKinematics:
    """Forward kinematics for the official Exo Std right-arm chain."""

    def __init__(self, geometry: RightArmGeometry):
        self.geometry = geometry
        self._zero = np.asarray(geometry.encoder_zero_rad, dtype=np.float64)
        self._sign = np.asarray(geometry.joint_sign, dtype=np.float64)

    def calibrated_joint_rad(self, encoder_joint_rad: Iterable[float]) -> np.ndarray:
        raw = _vector(encoder_joint_rad, 7, "encoder_joint_rad")
        delta = (raw - self._zero + math.pi) % (2.0 * math.pi) - math.pi
        return delta * self._sign

    def forward_matrix(
        self, encoder_joint_rad: Iterable[float]
    ) -> tuple[np.ndarray, np.ndarray]:
        """Return handle pose in the exoskeleton torso/base frame."""
        joint = self.calibrated_joint_rad(encoder_joint_rad)
        rotation = _rpy_rotation(*EXO_STD_RIGHT_MOUNT_RPY_RAD)
        position = EXO_STD_RIGHT_MOUNT_ORIGIN_M.copy()
        for origin, axis, angle in zip(
            self.geometry.joint_origins_m, EXO_STD_RIGHT_JOINT_AXES, joint
        ):
            position += rotation @ origin
            rotation = rotation @ _axis_angle_rotation(axis, float(angle))
        position += rotation @ EXO_STD_RIGHT_HANDLER_ORIGIN_M
        return position, rotation

    def forward_pose(self, encoder_joint_rad: Iterable[float]) -> np.ndarray:
        """Return ``[x, y, z, qx, qy, qz, qw]`` at the handle center."""
        position, rotation = self.forward_matrix(encoder_joint_rad)
        return np.concatenate((position, matrix_to_quaternion_xyzw(rotation)))

    def relative_pose(
        self,
        reference_encoder_joint_rad: Iterable[float],
        current_encoder_joint_rad: Iterable[float],
    ) -> tuple[np.ndarray, np.ndarray]:
        """Return translation and orientation changes from a reference pose."""
        reference_position, reference_rotation = self.forward_matrix(
            reference_encoder_joint_rad
        )
        current_position, current_rotation = self.forward_matrix(current_encoder_joint_rad)
        translation = current_position - reference_position
        relative_rotation = reference_rotation.T @ current_rotation
        return translation, matrix_to_quaternion_xyzw(relative_rotation)


class CartesianRetargeter:
    """Map Qnbot handle deltas onto a captured D3 Cartesian reference.

    This class only computes targets. It has no controller or actuator API.
    The optional alignment matrix maps the exoskeleton shoulder frame into
    the D3 base frame and defaults to identity for the current bench setup.
    """

    def __init__(
        self,
        model: QnbotRightArmKinematics,
        *,
        translation_gain: float | Iterable[float] = 1.0,
        orientation_gain: float = 1.0,
        shoulder_to_robot_rotation: np.ndarray | None = None,
    ) -> None:
        self.model = model
        if np.isscalar(translation_gain):
            self.translation_gain = np.full(3, float(translation_gain), dtype=np.float64)
        else:
            self.translation_gain = _vector(translation_gain, 3, "translation_gain")
        if (self.translation_gain < 0.0).any():
            raise ValueError("translation_gain must be non-negative")
        if not math.isfinite(orientation_gain) or orientation_gain < 0.0:
            raise ValueError("orientation_gain must be finite and non-negative")
        self.orientation_gain = float(orientation_gain)
        alignment = (
            np.eye(3, dtype=np.float64)
            if shoulder_to_robot_rotation is None
            else np.asarray(shoulder_to_robot_rotation, dtype=np.float64)
        )
        if alignment.shape != (3, 3) or not np.isfinite(alignment).all():
            raise ValueError("shoulder_to_robot_rotation must be finite and 3x3")
        if not np.allclose(alignment.T @ alignment, np.eye(3), atol=1e-6) or not math.isclose(
            float(np.linalg.det(alignment)), 1.0, abs_tol=1e-6
        ):
            raise ValueError("shoulder_to_robot_rotation must be a proper rotation")
        self.alignment = alignment
        self._exo_position_reference: np.ndarray | None = None
        self._exo_rotation_reference: np.ndarray | None = None
        self._robot_position_reference: np.ndarray | None = None
        self._robot_rotation_reference: np.ndarray | None = None

    def capture(
        self,
        exo_joint_rad: Iterable[float],
        robot_pose_xyz_xyzw: Iterable[float],
    ) -> None:
        robot_pose = _vector(robot_pose_xyz_xyzw, 7, "robot_pose_xyz_xyzw")
        self._exo_position_reference, self._exo_rotation_reference = self.model.forward_matrix(
            exo_joint_rad
        )
        self._robot_position_reference = robot_pose[:3].copy()
        self._robot_rotation_reference = quaternion_xyzw_to_matrix(robot_pose[3:])

    def map(self, exo_joint_rad: Iterable[float]) -> np.ndarray:
        if (
            self._exo_position_reference is None
            or self._exo_rotation_reference is None
            or self._robot_position_reference is None
            or self._robot_rotation_reference is None
        ):
            raise RuntimeError("capture Cartesian references before mapping")
        position, rotation = self.model.forward_matrix(exo_joint_rad)
        exo_translation = position - self._exo_position_reference
        robot_translation = self.alignment @ (exo_translation * self.translation_gain)
        exo_world_delta = rotation @ self._exo_rotation_reference.T
        robot_world_delta = self.alignment @ exo_world_delta @ self.alignment.T
        scaled_rotation = rotation_matrix_power(robot_world_delta, self.orientation_gain)
        target_rotation = scaled_rotation @ self._robot_rotation_reference
        return np.concatenate(
            (
                self._robot_position_reference + robot_translation,
                matrix_to_quaternion_xyzw(target_rotation),
            )
        )
