from __future__ import annotations

import unittest

from teleoperator.read_exo import decode_buttons, red_button_pressed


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


if __name__ == "__main__":
    unittest.main()
