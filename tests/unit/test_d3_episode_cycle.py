from __future__ import annotations

import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from src.robots.d3 import SafetyViolation
from teleoperator.main import ExoTeleopRecorder
from teleoperator.robot_impl.d3_right_robot import D3RightArmController


def _frame(blue: bool = False) -> dict:
    buttons = np.zeros(8, dtype=np.int8)
    if blue:
        buttons[6] = 1
    return {
        "action": np.zeros(14, dtype=np.float32),
        "raw_right_joint_rad": np.zeros(7, dtype=np.float32),
        "joystick": np.zeros(6, dtype=np.float32),
        "button": buttons,
        "button_press_event": buttons,
        "red_button_event": False,
        "red_button": False,
    }


class _Exo:
    def __init__(self, frames: list[dict], recorder: ExoTeleopRecorder):
        self.frames = iter(frames)
        self.recorder = recorder

    def read(self):
        # Stand in for the recorder worker's first stationary P3 frame.
        if self.recorder._is_recording and self.recorder.frame_count == 0:
            self.recorder.frame_count = 1
        try:
            return next(self.frames)
        except StopIteration:
            raise KeyboardInterrupt

    def close(self):
        pass


class _Robot:
    requires_home = False
    alignment_moves_robot = False
    uses_raw_right_exoskeleton = True

    def __init__(self, recorder: ExoTeleopRecorder, fail_return: bool = False, fail_gate_once: bool = False):
        self.recorder = recorder
        self.events: list[str] = []
        self.fail_return = fail_return
        self.fail_gate_once = fail_gate_once

    def tick(self):
        pass

    def is_at_collection_ready(self):
        self.events.append("ready_check")
        return True

    def align_for_teleop(self, *args, **kwargs):
        self.events.append("align")

    def capture_gripper_reference(self, *args):
        self.events.append("gripper_reference")

    def set_joint_target(self, *args, **kwargs):
        self.events.append("teleop_command")
        self.recorder.frame_count += 1

    def set_gripper_input(self, *args):
        pass

    def set_speed(self, *args):
        pass

    def stop_motion(self, reason):
        self.events.append("stop")

    def assert_return_release_ready(self):
        self.events.append("gripper_gate")
        if self.fail_gate_once:
            self.fail_gate_once = False
            raise SafetyViolation("gripper is still closing")

    def return_to_collection_ready(self):
        self.events.append("return")
        if self.fail_return:
            raise RuntimeError("unsafe return path")

    def close(self):
        pass


class _Dataset:
    root = Path("/tmp/fake-d3-episode-cycle")

    def __init__(self):
        self.num_episodes = 0
        self.finalized = False

    def save_episode(self):
        self.num_episodes += 1

    def finalize(self):
        self.finalized = True


class D3EpisodeCycleTest(unittest.TestCase):
    def _run(self, frames: list[dict], *, fail_return: bool = False, fail_gate_once: bool = False):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "config.yaml"
            config.write_text(
                "robot: {type: d3_right}\n"
                "episode_cycle: {enabled: true}\n"
                "name_lists: {}\nfeature_specs: {}\n"
                "DATASET_NAME: test\nOUTPUT_ROOT: /tmp/test\n"
                "FPS: 30\nNUM_JOINTS: 8\nCAMERA_WIDTH: 640\n"
                "CAMERA_HEIGHT: 480\nCAMERA_INDICES: []\n"
                "BTN_L_WHITE: 3\nBTN_L_BLUE: 2\nBTN_R_BLUE: 6\n",
                encoding="utf-8",
            )
            recorder = ExoTeleopRecorder(str(config))
            robot = _Robot(recorder, fail_return=fail_return, fail_gate_once=fail_gate_once)
            exo = _Exo(frames, recorder)
            dataset = _Dataset()

            def init_hardware():
                recorder.robot_ctrl = robot
                recorder.exo = exo
                recorder.state = recorder.State.HOME

            recorder.init_hardware = init_hardware
            recorder.init_dashboard = lambda: None
            recorder.start_recorder_thread = lambda: None
            recorder.stop_recorder_thread = lambda: None
            recorder._publish_dashboard = lambda *args, **kwargs: None
            with patch("teleoperator.main.LeRobotDataset.create", return_value=dataset):
                recorder.run()
            return robot.events, dataset, recorder.state

    def test_two_blue_key_episodes_each_realign_and_return(self):
        events, dataset, state = self._run([
            _frame(True), _frame(), _frame(True), _frame(),
            _frame(True), _frame(), _frame(True), _frame(),
        ])
        self.assertEqual(dataset.num_episodes, 2)
        self.assertTrue(dataset.finalized)
        self.assertEqual(events.count("align"), 2)
        self.assertEqual(events.count("return"), 2)
        self.assertEqual(events.count("stop"), 2)
        self.assertEqual(state, ExoTeleopRecorder.State.HOME)
        self.assertLess(events.index("stop"), events.index("return"))

    def test_failed_return_locks_next_episode(self):
        events, dataset, state = self._run([
            _frame(True), _frame(), _frame(True), _frame(), _frame(True),
        ], fail_return=True)
        self.assertEqual(dataset.num_episodes, 1)
        self.assertEqual(events.count("align"), 1)
        self.assertEqual(events.count("return"), 1)
        self.assertEqual(state, ExoTeleopRecorder.State.IDLE)

    def test_closed_gripper_defers_blue_key_end_without_stopping(self):
        events, dataset, state = self._run([
            _frame(True), _frame(), _frame(True), _frame(), _frame(True),
        ], fail_gate_once=True)
        self.assertEqual(dataset.num_episodes, 1)
        self.assertEqual(events.count("gripper_gate"), 2)
        self.assertEqual(events.count("stop"), 1)
        self.assertEqual(events.count("return"), 1)
        self.assertEqual(state, ExoTeleopRecorder.State.HOME)

    def test_return_preflights_full_path_before_streaming(self):
        controller = D3RightArmController.__new__(D3RightArmController)
        controller._startup_trajectory = [("P3_ready", np.ones(7))]
        controller._startup_trajectory_tolerance_rad = 0.01
        controller._startup_trajectory_frequency_hz = 30.0
        controller._startup_trajectory_timeout_s = 15.0
        controller._startup_trajectory_max_step_rad = 0.01
        controller._startup_trajectory_max_velocity_rad_s = np.ones(7)
        controller._startup_trajectory_max_acceleration_rad_s2 = np.ones(7)
        controller._gripper_enabled = False
        controller.cfg = {}
        controller._adapter = Mock()
        controller._adapter.arm_motion.return_value = SimpleNamespace(
            right_joint_position_rad=np.zeros(7)
        )
        controller._stream_to_startup_target = Mock()
        controller._adapter.validate_workspace_target.side_effect = RuntimeError("table collision")

        with self.assertRaisesRegex(RuntimeError, "table collision"):
            controller.return_to_collection_ready()

        controller._adapter.validate_workspace_target.assert_called_once()
        controller._stream_to_startup_target.assert_not_called()
        controller._adapter.stop_motion.assert_called_once_with("episode_return_failed")

    def test_synchronized_return_stays_on_preflighted_line(self):
        # The 14:09 return previously bent into the table when the seven
        # joints were independently limited. A shared progress scalar cannot.
        current = np.array([
            -1.3887665, 0.0658154, 0.3093656, 1.3287955,
            -1.1678119, -1.1518048, 1.4862050,
        ])
        target = np.array([
            -0.436349, -0.284116, 0.378050, -0.926977,
            -0.453867, -0.107440, 0.285098,
        ])
        waypoints = D3RightArmController._synchronized_return_waypoints(
            current, target,
            frequency_hz=30.0,
            max_step_rad=np.deg2rad(1.0),
            max_velocity_rad_s=np.full(7, np.deg2rad(10.0)),
            max_acceleration_rad_s2=np.full(7, np.deg2rad(30.0)),
        )
        self.assertLess(len(waypoints) / 30.0, 45.0)
        previous = current
        delta = target - current
        for waypoint in waypoints:
            self.assertLessEqual(np.max(np.abs(waypoint - previous)), np.deg2rad(1.0) + 1e-12)
            ratios = (waypoint - current)[np.abs(delta) > 1e-9] / delta[np.abs(delta) > 1e-9]
            self.assertLess(np.ptp(ratios), 1e-9)
            previous = waypoint
        np.testing.assert_allclose(waypoints[-1], target)

    def test_episode_end_requires_gripper_command_and_feedback_open(self):
        controller = D3RightArmController.__new__(D3RightArmController)
        controller._gripper_enabled = True
        controller._gripper_max_m = 0.077
        controller._latest_gripper_command_m = 0.06938
        controller._adapter = Mock()
        controller._adapter.read_right_gripper.return_value = 0.07066
        controller.cfg = {"episode_return_min_gripper_opening_m": 0.070}
        with self.assertRaisesRegex(SafetyViolation, "release the object"):
            controller.assert_return_release_ready()
        controller._latest_gripper_command_m = 0.077
        controller._adapter.read_right_gripper.return_value = 0.075
        controller.assert_return_release_ready()

    def test_lost_exoskeleton_stream_stops_and_locks_recording(self):
        recorder = ExoTeleopRecorder.__new__(ExoTeleopRecorder)
        recorder.state = recorder.State.RECORDING
        recorder.exo_stale_timeout_s = 0.75
        recorder._last_exo_seen_monotonic = 0.0
        recorder._exo_lock = threading.Lock()
        recorder._latest_exo_data = {"action": np.zeros(14)}
        recorder.robot_ctrl = Mock()
        recorder._save_current_episode = Mock()
        recorder._event = Mock()
        recorder._publish_dashboard = Mock()

        recorder._handle_missing_exo(2.0)

        recorder.robot_ctrl.stop_motion.assert_called_once_with("exoskeleton_telemetry_lost")
        recorder._save_current_episode.assert_called_once_with(2.0)
        self.assertEqual(recorder.state, recorder.State.IDLE)
        self.assertIsNone(recorder._latest_exo_data)

    def test_home_reconnects_without_motion(self):
        recorder = ExoTeleopRecorder.__new__(ExoTeleopRecorder)
        recorder.state = recorder.State.HOME
        recorder.episode_cycle_enabled = True
        recorder.exo_stale_timeout_s = 0.75
        recorder._last_exo_seen_monotonic = 0.0
        recorder._next_exo_reconnect_monotonic = 0.0
        recorder._exo_lock = threading.Lock()
        recorder._latest_exo_data = None
        recorder.robot_ctrl = Mock()
        recorder._attempt_exo_reconnect = Mock()
        recorder._publish_dashboard = Mock()

        recorder._handle_missing_exo(2.0)

        recorder._attempt_exo_reconnect.assert_called_once_with(2.0)
        recorder.robot_ctrl.stop_motion.assert_not_called()


if __name__ == "__main__":
    unittest.main()
