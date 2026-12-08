from __future__ import annotations

import importlib.util
from pathlib import Path
import unittest

import numpy as np


SCRIPT = Path(__file__).resolve().parents[2] / "scripts/simulation/d3_exoskeleton_visualizer.py"
SPEC = importlib.util.spec_from_file_location("d3_exoskeleton_visualizer", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


class RelativeMapperTest(unittest.TestCase):
    def test_relative_mapping_applies_permutation_sign_and_gain(self) -> None:
        mapper = MODULE.RelativeMapper(
            [1, 0, 2, 3, 4, 5, 6],
            [-1, 1, 1, 1, 1, 1, 1],
            [0.5] * 7,
        )
        mapper.capture([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7], [0] * 7)
        delta, target = mapper.map([0.3, 0.6, 0.3, 0.4, 0.5, 0.6, 0.7])
        np.testing.assert_allclose(delta, [0.4, 0.2, 0, 0, 0, 0, 0])
        np.testing.assert_allclose(target, [-0.2, 0.1, 0, 0, 0, 0, 0])

    def test_mapping_requires_reference(self) -> None:
        mapper = MODULE.RelativeMapper(range(7), [1] * 7, [1] * 7)
        with self.assertRaises(RuntimeError):
            mapper.map([0] * 7)

    def test_mapping_uses_shortest_delta_across_angle_wrap(self) -> None:
        mapper = MODULE.RelativeMapper(range(7), [1] * 7, [1] * 7)
        mapper.capture([np.pi - 0.1] + [0] * 6, [0] * 7)
        delta, target = mapper.map([-np.pi + 0.1] + [0] * 6)
        self.assertAlmostEqual(delta[0], 0.2)
        self.assertAlmostEqual(target[0], 0.2)


class LimiterTest(unittest.TestCase):
    def test_velocity_and_acceleration_are_bounded(self) -> None:
        limiter = MODULE.VelocityAccelerationLimiter(
            [0] * 7,
            [1] * 7,
            [2] * 7,
        )
        first = limiter.update([10] * 7, 0.1)
        second = limiter.update([10] * 7, 0.1)
        np.testing.assert_allclose(first, [0.02] * 7)
        np.testing.assert_allclose(second, [0.06] * 7)
        self.assertTrue(np.all(np.abs(limiter.velocity) <= 1.0))

    def test_limiter_does_not_overshoot_small_target(self) -> None:
        limiter = MODULE.VelocityAccelerationLimiter(
            [0] * 7,
            [10] * 7,
            [100] * 7,
        )
        result = limiter.update([0.001] * 7, 0.1)
        np.testing.assert_allclose(result, [0.001] * 7)
        np.testing.assert_allclose(limiter.velocity, [0] * 7)


if __name__ == "__main__":
    unittest.main()
