import argparse
import os
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import test_real_robot as runner


class LaneMotionTests(unittest.TestCase):
    def setUp(self):
        self.cut = SimpleNamespace(
            length=runner.cfg.ROBOT_LENGTH,
            width=runner.cfg.ROBOT_WIDTH,
            margin=0.005,
            allowance=0.005,
        )
        self.robot = {
            "ok": True,
            "lane_mode": "both",
            "lane_width": runner.cfg.LANE_WIDTH,
            "psi_deg": 0.0,
            "y": 0.0,
        }

    def test_allows_calibrated_lateral_pulse_inside_detected_lane(self):
        runner.check_lane_motion(self.robot, self.cut, (0, 10, 0))

    def test_rejects_lateral_pulse_that_would_cross_lane_boundary(self):
        self.robot["y"] = 0.20

        with self.assertRaisesRegex(ValueError, "next_step_outside_detected_lane"):
            runner.check_lane_motion(self.robot, self.cut, (0, 10, 0))


class LocalCutInTests(unittest.TestCase):
    def test_selects_measured_worker_closest_to_trigger_side(self):
        workers = [
            SimpleNamespace(id=1, x=0.5, y=0.00, src="meas", in_lane=True),
            SimpleNamespace(id=2, x=0.6, y=0.05, src="meas", in_lane=True),
            SimpleNamespace(id=3, x=0.3, y=0.10, src="pred", in_lane=True),
            SimpleNamespace(id=4, x=-0.1, y=0.08, src="meas", in_lane=True),
        ]

        selected = runner.select_local_cutin_worker(workers, 0.30, 0.30)

        self.assertEqual(selected.id, 2)

    def test_cutin_pulse_stops_before_worker_clearance_drops_below_10cm(self):
        cut = SimpleNamespace(length=0.20, width=0.16, margin=0.0, allowance=0.0)
        robot = {
            "ok": True,
            "lane_mode": "both",
            "lane_width": runner.cfg.LANE_WIDTH,
            "psi_deg": 0.0,
            "y": 0.0,
        }
        worker = SimpleNamespace(x=0.25, y=0.0, vx=0.0, vy=0.0)
        command = SimpleNamespace(target_x=0.30, target_y=0.0, speed=0.19)

        with self.assertRaisesRegex(ValueError, "worker_clearance_below_10cm"):
            runner.check_cutin_pulse(command, robot, [worker], cut, 0.04, 0.1)

    def test_wheel_pulse_scaling_preserves_direction_and_cap(self):
        self.assertEqual(runner.scale_cutin_pwm((-20, 10, 0, 20)), (-10, 5, 0, 10))

    def test_local_cutin_wheel_mapping_caps_each_supervised_pulse(self):
        command = runner.LocalCutInCommand(0.30, 0.10, runner.cfg.GUARD_SPEED_REFERENCE)

        pwm = runner.local_cutin_motor_values(command, 0.0, 10)

        self.assertTrue(any(pwm))
        self.assertLessEqual(max(abs(value) for value in pwm), 10)

    def test_front_only_cutin_keeps_selected_id_and_approaches_stationary_worker(self):
        controller = runner.FrontOnlyCutIn(
            side_offset=0.22,
            longitudinal_clearance=0.10,
            speed=0.334,
            pulse_s=0.1,
        )
        selected = SimpleNamespace(
            id=7, x=0.60, y=0.0, src="meas", in_lane=True, vx=0.0, vy=0.0
        )
        other = SimpleNamespace(
            id=8, x=0.40, y=0.08, src="meas", in_lane=True, vx=0.0, vy=0.0
        )

        lateral = controller.update(selected, [selected, other], 0.22, 0.0, 0.20, 0.04)
        first_approach = controller.update(
            other, [selected, other], 0.22, 0.22, 0.20, 0.04
        )
        second_approach = controller.update(
            other, [selected, other], 0.22, 0.22, 0.20, 0.04
        )

        self.assertEqual((lateral.target_x, lateral.target_y), (0.0, 0.22))
        self.assertEqual(controller.target_id, 7)
        self.assertEqual(controller.state, "GUARD")
        self.assertGreater(first_approach.speed, 0)
        self.assertEqual(first_approach.target_x, second_approach.target_x)

        selected.x = 0.24
        standoff = controller.update(selected, [selected, other], 0.22, 0.22, 0.20, 0.04)
        self.assertEqual(standoff.speed, 0.0)

    def test_front_only_cutin_stops_if_fixed_target_is_lost(self):
        controller = runner.FrontOnlyCutIn(
            side_offset=0.22,
            longitudinal_clearance=0.10,
            speed=0.334,
            pulse_s=0.1,
        )
        selected = SimpleNamespace(
            id=7, x=0.60, y=0.0, src="meas", in_lane=True
        )
        controller.update(selected, [selected], 0.22, 0.0, 0.20, 0.04)

        command = controller.update(
            SimpleNamespace(id=8), [SimpleNamespace(
                id=8, x=0.40, y=0.08, src="meas", in_lane=True
            )],
            0.22, 0.22, 0.20, 0.04,
        )

        self.assertIsNone(command)
        self.assertEqual(controller.target_id, 7)
        self.assertEqual(controller.state, "STOP")
        self.assertFalse(controller.active)


class VNCGuardLaunchTests(unittest.TestCase):
    def test_front_only_launch_enters_supervised_drive_without_preview(self):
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
            patch.object(runner, "camera_run", return_value=0) as camera_run,
            patch.dict(os.environ, {"DISPLAY": ":1"}),
        ):
            result = runner.vnc_guard_launch(args)

        self.assertEqual(result, 0)
        self.assertEqual(camera_run.call_count, 1)
        physical_args = camera_run.call_args.args[0]
        self.assertTrue(camera_run.call_args.kwargs["drive"])
        self.assertTrue(physical_args.manual_world_x)
        self.assertTrue(physical_args.guided_setup)
        self.assertTrue(physical_args.right_ultrasonic)
        self.assertFalse(physical_args.lane_only)


if __name__ == "__main__":
    unittest.main()
