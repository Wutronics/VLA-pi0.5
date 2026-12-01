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


if __name__ == "__main__":
    unittest.main()
