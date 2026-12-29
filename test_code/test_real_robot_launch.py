import argparse
import os
import unittest
from pathlib import Path
from unittest.mock import patch

import test_real_robot as runner


class VNCGuardLaunchTests(unittest.TestCase):
    def test_front_only_launch_keeps_supervised_physical_mode(self):
        args = argparse.Namespace(
            front_only=True,
            rear_source="picam",
            lane_only=False,
            weights="person.pt",
            csv="results/stationary_guard.csv",
            motor_ids=[0, 1, 2, 3],
            wheel_signs=[1, 1, 1, 1],
        )
        with (
            patch.object(runner, "robot_launch_environment", return_value=True),
            patch.object(runner, "has_module", return_value=True),
            patch.object(
                runner, "resolve_local_person_weights", return_value=Path("person.pt")
            ),
            patch.object(runner, "camera_run", side_effect=[0, 0]) as camera_run,
            patch("builtins.input", return_value="DRIVE"),
            patch.dict(os.environ, {"DISPLAY": ":1"}),
        ):
            result = runner.vnc_guard_launch(args)

        self.assertEqual(result, 0)
        self.assertEqual(camera_run.call_count, 2)
        physical_args = camera_run.call_args_list[1].args[0]
        self.assertTrue(camera_run.call_args_list[1].kwargs["drive"])
        self.assertTrue(physical_args.front_only)
        self.assertTrue(physical_args.manual_world_x)
        self.assertTrue(physical_args.guided_setup)
        self.assertTrue(physical_args.right_ultrasonic)


if __name__ == "__main__":
    unittest.main()
