# speed_test.py / deceleration_test.py 단위 테스트 (PC에서 가짜 로봇으로 실행)
#   실행(저장소 루트에서): python -m unittest test_code/test_motion.py -v

import os
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import speed_test  # noqa: E402

STOP = [("Muto", m, 0) for m in range(4)]


class FakeBot:
    def __init__(self):
        self.calls = []

    def Ctrl_Muto(self, motor_id, motor_speed):
        self.calls.append(("Muto", motor_id, motor_speed))

    def Ctrl_WQ2812_ALL(self, state, color):
        self.calls.append(("LED", state, color))

    def Ctrl_BEEP_Switch(self, state):
        self.calls.append(("BEEP", state))


class SpeedTest(unittest.TestCase):
    def test_constant_speed(self):
        self.assertAlmostEqual(speed_test.constant_speed(30, 1.0, 120, 3.0), 0.45)

    def test_constant_speed_rejects_bad(self):
        with self.assertRaises(ValueError):
            speed_test.constant_speed(120, 1.0, 30, 3.0)
        with self.assertRaises(ValueError):
            speed_test.constant_speed(30, 3.0, 120, 3.0)

    def test_parse_speed(self):
        self.assertEqual(speed_test.parse_speed([]), 255)
        self.assertEqual(speed_test.parse_speed(["x", "150"]), 150)
        self.assertEqual(speed_test.parse_speed(["x", "300"]), 255)
        self.assertEqual(speed_test.parse_speed(["x", "-300"]), -255)

    def test_ask_distance_retries(self):
        answers = iter(["abc", "42.5"])
        with patch("builtins.print"):
            self.assertEqual(speed_test.ask_distance("거리: ", lambda _: next(answers)), 42.5)

    @patch("time.sleep")
    def test_drive_stops(self, _sleep):
        bot = FakeBot()
        speed_test.drive(bot, 200, 0.01)
        self.assertEqual(bot.calls, [("Muto", m, 200) for m in range(4)] + STOP)

    @patch("time.sleep", side_effect=KeyboardInterrupt)
    def test_drive_stops_on_error(self, _sleep):
        bot = FakeBot()
        with self.assertRaises(KeyboardInterrupt):
            speed_test.drive(bot, 200, 1.0)
        self.assertEqual(bot.calls[-4:], STOP)


class DecelerationTest(unittest.TestCase):
    CLEANUP = STOP + [("LED", 0, 0), ("BEEP", 0)]

    @patch("time.sleep")
    def test_brake_run_order(self, _sleep):
        import deceleration_test
        bot = FakeBot()
        deceleration_test.brake_run(bot)
        expected_start = ([("Muto", m, 255) for m in range(4)]
                          + [("LED", 1, 0), ("BEEP", 1)] + STOP)
        self.assertEqual(bot.calls[:len(expected_start)], expected_start)
        self.assertEqual(bot.calls[-len(self.CLEANUP):], self.CLEANUP)

    @patch("time.sleep", side_effect=KeyboardInterrupt)
    def test_brake_run_cleans_up_on_error(self, _sleep):
        import deceleration_test
        bot = FakeBot()
        with self.assertRaises(KeyboardInterrupt):
            deceleration_test.brake_run(bot)
        self.assertEqual(bot.calls[-len(self.CLEANUP):], self.CLEANUP)


if __name__ == "__main__":
    unittest.main()
