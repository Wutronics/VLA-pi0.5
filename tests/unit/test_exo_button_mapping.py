from __future__ import annotations

import unittest
import time
from threading import Lock

import numpy as np

from teleoperator.read_exo import (
    ButtonEdgeLatch,
    ExoReader,
    TelemetrySnapshot,
    decode_buttons,
    red_button_pressed,
)


class ExoButtonMappingTest(unittest.TestCase):
    def test_decode_buttons_uses_left_then_right_order(self) -> None:
        # Active-low masks: left B2 and right B1 are pressed.
        buttons = decode_buttons(0b1011, 0b1101)
        self.assertEqual(buttons.tolist(), [0, 0, 1, 0, 0, 1, 0, 0])

    def test_red_button_accepts_either_hand(self) -> None:
        red_mask = 0x0002
        self.assertTrue(red_button_pressed(0b1101, 0b1111, red_mask))
        self.assertTrue(red_button_pressed(0b1111, 0b1101, red_mask))
        self.assertFalse(red_button_pressed(0b1111, 0b1111, red_mask))

    def test_short_press_is_latched_until_recorder_consumes_it(self) -> None:
        latch = ButtonEdgeLatch()
        latch.update(0b1111, 0b1111)
        latch.update(0b1111, 0b1101)  # right B1 pressed
        latch.update(0b1111, 0b1111)  # released before the recorder tick

        first_events = latch.consume()
        self.assertEqual(int(first_events[5]), 1)
        self.assertEqual(int(latch.consume()[5]), 0)

    def test_held_button_generates_only_one_press_event(self) -> None:
        latch = ButtonEdgeLatch()
        latch.update(0b1111, 0b1111)
        latch.update(0b1101, 0b1111)
        latch.update(0b1101, 0b1111)

        self.assertEqual(int(latch.consume()[1]), 1)
        self.assertEqual(int(latch.consume()[1]), 0)

    def test_button_held_at_usb_connection_is_not_a_new_press(self) -> None:
        latch = ButtonEdgeLatch()
        latch.update(0b1111, 0b1011)  # right blue held on first packet
        self.assertEqual(int(latch.consume()[6]), 0)
        latch.update(0b1111, 0b1111)
        latch.update(0b1111, 0b1011)
        self.assertEqual(int(latch.consume()[6]), 1)

    def test_read_exposes_only_seven_fk_encoder_joints_per_arm(self) -> None:
        reader = ExoReader.__new__(ExoReader)
        reader.ZERO_OFFSETS_LEFT = np.zeros(7, dtype=np.float32)
        reader.ZERO_OFFSETS_RIGHT = np.zeros(7, dtype=np.float32)
        reader.SIGN_FLIP_LEFT = np.ones(7, dtype=np.float32)
        reader.SIGN_FLIP_RIGHT = np.ones(7, dtype=np.float32)
        reader.CLIP_ACTIONS = False
        reader.JOINT_MIN = np.full(14, -np.inf, dtype=np.float32)
        reader.JOINT_MAX = np.full(14, np.inf, dtype=np.float32)
        reader.RED_BUTTON = 0x0002
        reader._telemetry_lock = Lock()
        reader._button_edges = ButtonEdgeLatch()
        reader._latest = TelemetrySnapshot(
            protocol="legacy",
            timestamp=1.0,
            joystick_left=[0, 0, 0b1111, 0],
            joystick_right=[0, 0, 0b1111, 0],
            arm_joint_left_rad=[float(index) for index in range(8)],
            arm_joint_right_rad=[float(index + 10) for index in range(8)],
        )
        reader._last_received_monotonic = time.monotonic()
        reader._stale_timeout_s = 0.75

        frame = reader.read()

        self.assertIsNotNone(frame)
        assert frame is not None
        self.assertEqual(frame["raw_left_joint_rad"].shape, (7,))
        self.assertEqual(frame["raw_right_joint_rad"].shape, (7,))
        self.assertEqual(frame["raw_right_joint_rad"].tolist(), list(range(10, 17)))
        self.assertEqual(frame["action"].shape, (14,))

        reader._last_received_monotonic = time.monotonic() - 2.0
        self.assertIsNone(reader.read())


if __name__ == "__main__":
    unittest.main()
