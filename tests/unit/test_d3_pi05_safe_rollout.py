"""No test in this module connects to a camera or robot."""

from __future__ import annotations

from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from scripts.evaluate.d3_pi05_safe_rollout import (
    EarlyWorkspaceGate,
    TrialRejected,
    _boundary_response,
)


class _Table:
    def __init__(self, blocked: bool = False):
        self.blocked = blocked

    def first_path_collision(self, start, target):
        if self.blocked:
            return SimpleNamespace(body_names=("gripper-RIGHT",))
        return None


class D3Pi05SafeRolloutTest(unittest.TestCase):
    def setUp(self):
        self.table = _Table()
        self.gate = EarlyWorkspaceGate(
            self.table,
            lambda q: (float(q[0]), 0.0, 0.0),
            -0.5,
            np.array([[-1.0, 1.0]] * 7),
            0.01,
        )
        self.zero = np.zeros(7)

    @staticmethod
    def _controller(adapter):
        controller = Mock(spec=["assert_return_release_ready", "return_to_collection_ready", "stop_motion"])
        controller._adapter = adapter
        return controller

    def test_clear_path_is_accepted(self):
        self.gate.check_path(self.zero, np.array([0.2] + [0.0] * 6))

    def test_early_table_boundary_is_rejected_without_motion(self):
        self.table.blocked = True
        with self.assertRaisesRegex(TrialRejected, "early table boundary"):
            self.gate.check_path(self.zero, self.zero)

    def test_joint_and_rear_cable_limits_are_checked(self):
        with self.assertRaisesRegex(TrialRejected, "joint limits"):
            self.gate.check_path(self.zero, np.array([1.0] + [0.0] * 6))
        with self.assertRaisesRegex(TrialRejected, "rear boundary"):
            self.gate.check_path(self.zero, np.array([-0.6] + [0.0] * 6))

    def test_auto_return_only_after_path_and_release_gate(self):
        adapter = Mock()
        adapter.read_snapshot.return_value = SimpleNamespace(right_joint_position_rad=self.zero)
        controller = self._controller(adapter)
        _boundary_response(controller, self.gate, self.zero, "preview boundary")
        controller.assert_return_release_ready.assert_called_once()
        controller.return_to_collection_ready.assert_called_once()
        controller.stop_motion.assert_not_called()

    def test_unsafe_return_holds_still(self):
        adapter = Mock()
        adapter.read_snapshot.return_value = SimpleNamespace(right_joint_position_rad=self.zero)
        controller = self._controller(adapter)
        self.table.blocked = True
        _boundary_response(controller, self.gate, self.zero, "preview boundary")
        controller.return_to_collection_ready.assert_not_called()
        controller.stop_motion.assert_called_once_with("pi05_boundary_hold")

    def test_closed_gripper_holds_still(self):
        adapter = Mock()
        adapter.read_snapshot.return_value = SimpleNamespace(right_joint_position_rad=self.zero)
        controller = self._controller(adapter)
        controller.assert_return_release_ready.side_effect = RuntimeError("gripper closed")
        _boundary_response(controller, self.gate, self.zero, "preview boundary")
        controller.return_to_collection_ready.assert_not_called()
        controller.stop_motion.assert_called_once_with("pi05_boundary_hold")


if __name__ == "__main__":
    unittest.main()
