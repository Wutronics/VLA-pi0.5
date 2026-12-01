from __future__ import annotations

import unittest

from teleoperator.read_exo import ButtonEdgeLatch, decode_buttons, red_button_pressed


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


if __name__ == "__main__":
    unittest.main()
