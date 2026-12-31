"""Unit tests for predictive 20 cm guard logic. Offline; no motor output."""

import unittest
import math
import time

import config as cfg
from prediction_side import PredictionSide, CUTIN_DISTANCE, select_most_dangerous
from target_position import calculate_target
from cutin_side import CutinSide
from coordinate_transform import (CoordinateResultBridge, adapt_coordinate_result,
                                  resolve_front_calibration, load_front_calibration,
                                  load_rear_calibration, project_rear_pixel, project_rear_worker_box,
                                  rear_display_to_calibration_pixel, rear_local_to_robot, MQGuardAdapter)


# Synthetic geometry, matched to the offline simulator.
# These are not measured hardware safety parameters.
LINE_Y = cfg.LEFT_TAPE_OUTER_Y
ROAD_SIDE = 1
WORKER_RADIUS = 0.010
MIN_MARGIN = 0.005
PATH_ALLOWANCE = 0.002
DT = cfg.DT
ZERO = (0, 0, 0)


def worker(distance, x=0.90, side=ROAD_SIDE):
    """Convert signed distance from the lane into road coordinates."""
    return (x, LINE_Y - side * distance)


def new_prediction(**kwargs):
    params = dict(
        line_y=LINE_Y,
        road_side=ROAD_SIDE,
        clear_distance=cfg.CLEAR_DISTANCE,
        clear_hold=cfg.CLEAR_HOLD,
        max_age=cfg.MAX_AGE,
    )
    params.update(kwargs)
    return PredictionSide(**params)


def new_cutin(**kwargs):
    params = dict(
        line_y=LINE_Y,
        road_side=ROAD_SIDE,
        robot_length=cfg.ROBOT_LENGTH,
        robot_width=cfg.ROBOT_WIDTH,
        worker_radius=WORKER_RADIUS,
        margin=MIN_MARGIN,
        allowance=PATH_ALLOWANCE,
    )
    params.update(kwargs)
    return CutinSide(**params)


def target_for(position, side=ROAD_SIDE, worker_clearance=0.0):
    return calculate_target(
        position, LINE_Y, side, cfg.ROBOT_WIDTH,
        WORKER_RADIUS, MIN_MARGIN, PATH_ALLOWANCE,
        worker_clearance=worker_clearance
    )


class TestPrediction(unittest.TestCase):
    def decision(self, d=.50, future=False, **kwargs):
        params = dict(worker_pos=worker(d), timestamp=0., worker_id=1,
                      now_ts=0., distance=d, will_enter_20cm=future)
        params.update(kwargs)
        return new_prediction().update(**params)

    def test_external_future_request(self):
        r = self.decision(.35, True)
        self.assertTrue(r.cutin_request)
        self.assertEqual(r.reason, "predicted_20cm_entry")
        self.assertIsNone(r.predicted_distance)  # no fabricated forecast

    def test_external_no_risk(self):
        r = self.decision(.35, False)
        self.assertFalse(r.cutin_request)
        self.assertFalse(r.stop_request)

    def test_threshold_inclusive(self):
        for d, expected in ((.201, False), (.20, True), (.199, True)):
            self.assertEqual(self.decision(d).cutin_request, expected)

    def test_guard_activation_distance_includes_stationary_worker(self):
        p = new_prediction(clear_distance=.35, activation_distance=.30)
        r = p.update(worker(.25), 0., 1, 0., distance=.25,
                     will_enter_20cm=False)
        self.assertTrue(r.cutin_request)
        self.assertEqual(r.reason, "within_guard_distance")

    def test_crossed_line(self):
        r = self.decision(-.01)
        self.assertTrue(r.stop_request)
        self.assertEqual(r.reason, "line_crossed")

    def test_missing_or_invalid_forecast(self):
        for value in (None, 1, "true"):
            r = self.decision(will_enter_20cm=value)
            self.assertTrue(r.stop_request)
            self.assertEqual(r.reason, "missing_external_forecast")

    def test_missing_distance(self):
        self.assertTrue(self.decision(distance=None).stop_request)
        self.assertTrue(self.decision(distance=math.nan).stop_request)

    def test_stale(self):
        self.assertTrue(self.decision(now_ts=.5).stop_request)

    def test_detection_lost(self):
        self.assertTrue(self.decision(detected=False).stop_request)

    def test_clear_uses_external_risk(self):
        p = new_prediction()
        for k in range(8):
            t = k*DT
            r = p.update(worker(.50), t, 1, t, distance=.50,
                         will_enter_20cm=True)
            self.assertFalse(r.clear_confirmed)
        for k in range(8, 13):
            t = k*DT
            r = p.update(worker(.50), t, 1, t, distance=.50,
                         will_enter_20cm=False)
            self.assertFalse(r.clear_confirmed)
            self.assertTrue(r.cutin_request)
        for k in range(13, 19):
            t = k*DT
            r = p.update(worker(.55), t, 1, t, distance=.55,
                         will_enter_20cm=False)
        self.assertTrue(r.clear_confirmed)
        self.assertFalse(r.cutin_request)

    def test_risk_remains_latched_when_selected_worker_stops(self):
        p = new_prediction(approach_distance=cfg.APPROACH_DISTANCE)
        r = p.update(worker(.35), 0., 1, 0., distance=.35,
                     will_enter_20cm=True)
        self.assertTrue(r.cutin_request)
        r = p.update(worker(.35), .1, 1, .1, distance=.35,
                     will_enter_20cm=False)
        self.assertTrue(r.cutin_request)
        self.assertFalse(r.clear_confirmed)

        for k in range(2, 8):
            t = k * DT
            r = p.update(worker(.40), t, 1, t, distance=.40,
                         will_enter_20cm=False)
        self.assertTrue(r.clear_confirmed)
        self.assertFalse(r.cutin_request)

    def test_id_handoff_requires_reset(self):
        p = new_prediction()
        p.update(worker(.35), 0., 1, 0., distance=.35, will_enter_20cm=False)
        r = p.update(worker(.35), .1, 2, .1, distance=.35, will_enter_20cm=False)
        self.assertTrue(r.stop_request)
        self.assertEqual(r.reason, "id_change_or_gap")

    def test_forecast_passthrough(self):
        r = self.decision(.35, True, predicted_distance=.12,
                          prediction_horizon=2.)
        self.assertAlmostEqual(r.predicted_distance, .12)
        self.assertAlmostEqual(r.prediction_horizon, 2.)


class TestTargetAndCutin(unittest.TestCase):
    def setUp(self):
        self.p = new_prediction(activation_distance=cfg.GUARD_TRIGGER_DISTANCE)
        self.c = new_cutin()
        self.position = worker(.30)
        self.target = target_for(
            self.position, worker_clearance=cfg.GUARD_LONGITUDINAL_CLEARANCE
        )
        self.robot = (.45, self.target[1])

    def decide(self, robot=None, area_clear=True, robot_valid=True,
               position=None, t=0., detected=True, other_workers=()):
        # Synthetic fixture produces the upstream distance, not production code.
        p = self.position if position is None else position
        q = self.p.update(
            p, t, 1, t, detected=detected,
            distance=ROAD_SIDE*(LINE_Y-p[1]), will_enter_20cm=False
        )
        return self.c.update(
            q, self.robot if robot is None else robot,
            robot_valid=robot_valid, area_clear=area_clear,
            other_workers=other_workers
        )

    def test_shared_target(self):
        x, y = self.target
        self.assertAlmostEqual(x, self.position[0])
        self.assertGreater(y, self.position[1])
        self.assertLess(y, LINE_Y)
        depth = LINE_Y - y
        half = cfg.ROBOT_WIDTH / 2
        margin = MIN_MARGIN + PATH_ALLOWANCE
        self.assertGreaterEqual(depth - half + 1e-9, margin)
        self.assertGreaterEqual(
            .30 - depth - half - WORKER_RADIUS + 1e-9,
            margin + cfg.GUARD_LONGITUDINAL_CLEARANCE
        )

    def test_target_no_lateral_space_uses_longitudinal_standoff(self):
        self.assertIsNone(target_for(worker(.15)))
        r = self.decide(position=worker(.15))
        self.assertEqual(r.mode, "CUT_IN")
        self.assertGreater(r.cmd[0], 0)
        edge_gap = (
            self.position[0] - r.target[0]
            - (self.c.length / 2 + self.c.radius + self.c.margin + self.c.allowance)
        )
        self.assertAlmostEqual(
            edge_gap, cfg.GUARD_LONGITUDINAL_CLEARANCE + self.c.tolerance)
        self.assertEqual(r.target[1], self.robot[1])

    def test_normal_has_no_target(self):
        r = self.decide(position=worker(.50))
        self.assertEqual(r.mode, "NORMAL")
        self.assertIsNone(r.target)
        self.assertEqual(r.cmd, ZERO)
        self.assertFalse(r.alarm)
        self.assertFalse(r.takeover)

    def test_forward_pwm_and_eta(self):
        expected_eta = (self.target[0] - self.robot[0]) / .150
        eta = self.c.estimate_nominal_eta(self.position, self.robot)
        self.assertAlmostEqual(eta, expected_eta)
        r = self.decide()
        self.assertEqual(r.mode, "CUT_IN")
        self.assertEqual(r.cmd, (7, 0, 0))
        self.assertAlmostEqual(r.nominal_speed, .150)
        self.assertAlmostEqual(r.nominal_eta, expected_eta)
        self.assertTrue(r.takeover)
        self.assertTrue(r.alarm)

    def test_guard_laterally_moves_into_safe_worker_line_gap(self):
        r = self.decide(robot=(.45, .15))
        self.assertEqual(r.mode, "CUT_IN")
        self.assertEqual(r.cmd[0], 0)
        self.assertGreater(r.cmd[1], 0)
        self.assertEqual(r.cmd[2], 0)
        self.assertGreaterEqual(
            LINE_Y-r.target[1]-cfg.ROBOT_WIDTH/2,
            MIN_MARGIN + PATH_ALLOWANCE - 1e-9
        )
        self.assertGreaterEqual(
            self.position[1]-r.target[1]-cfg.ROBOT_WIDTH/2-WORKER_RADIUS,
            MIN_MARGIN + PATH_ALLOWANCE
            + cfg.GUARD_LONGITUDINAL_CLEARANCE - 1e-9
        )

    def test_longitudinal_fallback_is_checked_by_swept_clearance(self):
        c = new_cutin(worker_radius=.04, margin=.01, allowance=.002)
        pred = new_prediction(clear_distance=.35, activation_distance=.30)
        position = worker(.21, x=.80)
        robot = (0., LINE_Y-.095)
        q = pred.update(position, 0., 1, 0., distance=.21,
                        will_enter_20cm=False)
        r = c.update(q, robot, robot_valid=True, area_clear=True)
        self.assertEqual(r.mode, "CUT_IN")
        self.assertGreater(r.cmd[0], 0)
        self.assertEqual(r.target[1], robot[1])
        body_gap = (
            position[0] - r.target[0]
            - (c.length / 2 + c.radius + c.margin + c.allowance)
        )
        self.assertAlmostEqual(
            body_gap, cfg.GUARD_LONGITUDINAL_CLEARANCE + c.tolerance)

        q = pred.update(worker(.26, x=.80), .1, 1, .1, distance=.26,
                        will_enter_20cm=False)
        held = c.update(q, robot, robot_valid=True, area_clear=True)
        self.assertEqual(held.mode, "CUT_IN")
        self.assertEqual(held.target, r.target)

    def test_longitudinal_fallback_stops_if_target_is_not_ahead(self):
        c = new_cutin(worker_radius=.04, margin=.01, allowance=.002)
        pred = new_prediction(clear_distance=.35, activation_distance=.30)
        q = pred.update(worker(.21, x=.20), 0., 1, 0., distance=.21,
                        will_enter_20cm=False)
        r = c.update(q, (0., LINE_Y-.095), robot_valid=True, area_clear=True)
        self.assertEqual(r.mode, "STOP")
        self.assertEqual(r.reason, "insufficient_guard_space")
        self.assertEqual(r.cmd, ZERO)

    def test_reverse_approach_uses_measured_reverse_speed(self):
        from unittest.mock import patch

        pred = new_prediction(activation_distance=cfg.GUARD_TRIGGER_DISTANCE)
        q = pred.update((-.60, -.05), 0., 1, 0., distance=.35,
                        will_enter_20cm=True)

        uncalibrated = new_cutin(worker_radius=.01, margin=.005, allowance=.002)
        with patch.object(cfg, "BACKWARD_SPEED_CALIBRATION", ()):
            blocked = uncalibrated.update(
                q, (0., .18), robot_valid=True, area_clear=True, direction=-1
            )
        self.assertEqual(blocked.mode, "STOP")
        self.assertEqual(blocked.reason, "no_calibrated_clear_path")

        calibrated = new_cutin(
            worker_radius=.01, margin=.005, allowance=.002
        )
        result = calibrated.update(
            q, (0., .18), robot_valid=True, area_clear=True, direction=-1
        )
        self.assertEqual(result.mode, "CUT_IN")
        self.assertEqual(result.cmd, (-10, 0, 0))
        self.assertEqual(result.nominal_speed, .19)

    def test_stationary_worker_keeps_longitudinal_guard_target(self):
        pred = new_prediction(approach_distance=cfg.APPROACH_DISTANCE)
        cut = new_cutin()
        position = worker(.35, x=.90)
        target = target_for(
            position, worker_clearance=cfg.GUARD_LONGITUDINAL_CLEARANCE
        )
        robot = (.45, target[1])

        q = pred.update(position, 0., 1, 0., distance=.35,
                        will_enter_20cm=True)
        first = cut.update(q, robot, robot_valid=True, area_clear=True)
        self.assertEqual(first.mode, "CUT_IN")
        self.assertGreater(first.cmd[0], 0)

        q = pred.update(position, DT, 1, DT, distance=.35,
                        will_enter_20cm=False)
        stopped = cut.update(q, robot, robot_valid=True, area_clear=True)
        self.assertEqual(stopped.mode, "CUT_IN")
        self.assertEqual(stopped.target, first.target)
        self.assertGreater(stopped.cmd[0], 0)

        reached = cut.update(q, first.target, robot_valid=True, area_clear=True)
        self.assertEqual(reached.mode, "HOLD")
        self.assertEqual(reached.cmd, ZERO)

    def test_lateral_alignment_required_stop(self):
        # A safe measured lateral step moves into the available gap.
        r = self.decide(robot=(.45, .15))
        self.assertEqual(r.mode, "CUT_IN")
        self.assertEqual(r.cmd[0], 0)
        self.assertNotEqual(r.cmd[1], 0)
        self.assertTrue(r.alarm)

    def test_fixed_y_drift_stop(self):
        self.assertEqual(self.decide().mode, "CUT_IN")
        r = self.decide(robot=(.46, self.robot[1]-.0101), t=.1)
        self.assertEqual(r.reason, "lateral_drift_stop")
        self.assertEqual(r.cmd, ZERO)

    def test_drift_within_limit_does_not_override_collision_check(self):
        self.assertEqual(self.decide().mode, "CUT_IN")
        robot = (.46, self.robot[1]-.008)
        r = self.decide(
            robot=robot, t=.1,
            other_workers=[(.70, robot[1])]
        )
        self.assertEqual(r.mode, "STOP")
        self.assertEqual(r.reason, "no_calibrated_clear_path")
        self.assertEqual(r.cmd, ZERO)

    def test_target_y_is_preserved_when_already_aligned(self):
        r = self.decide()
        self.assertEqual(r.target[1], self.robot[1])
        self.assertEqual(r.cmd[1:], (0, 0))
        r = self.decide(position=worker(.21, x=1.), t=.1)
        self.assertEqual(r.target[1], self.robot[1])
        self.assertEqual(r.cmd[1:], (0, 0))

    def test_guard_led_blinks(self):
        from cutin_side import guard_warning_led
        for mode in ("CUT_IN", "HOLD", "STOP"):
            self.assertTrue(guard_warning_led(mode, 1.0))
            self.assertFalse(guard_warning_led(mode, 1.5))
        self.assertFalse(guard_warning_led("RELEASE", 1.0))
        self.assertTrue(guard_warning_led("NORMAL", 1.0, True))
        self.assertFalse(guard_warning_led("STOP", 1.0, worker_clear=True))
        self.assertTrue(guard_warning_led(
            "STOP", 1.0, True, worker_clear=True
        ))

    def test_hold(self):
        self.assertEqual(self.decide().mode, "CUT_IN")
        r = self.decide(robot=self.target, t=.1)
        self.assertEqual(r.mode, "HOLD")
        self.assertEqual(r.cmd, ZERO)
        self.assertEqual(r.nominal_eta, 0.)

    def test_release(self):
        self.assertEqual(self.decide().mode, "CUT_IN")
        modes = []
        for k in range(1, 9):
            r = self.decide(
                robot=self.target, position=worker(.30), t=k * DT
            )
            modes.append(r.mode)
        self.assertIn("RELEASE", modes)
        i = modes.index("RELEASE")
        self.assertTrue(all(m != "STOP" for m in modes))
        self.assertEqual(modes[i + 1], "NORMAL")

    def test_cutin_stop_on_detection_loss(self):
        self.assertEqual(self.decide().mode, "CUT_IN")
        r = self.decide(t=.1, detected=False)
        self.assertEqual(r.mode, "STOP")
        self.assertTrue(r.alarm)
        self.assertEqual(r.cmd, ZERO)
        self.assertIsNone(r.target)

    def test_obstacle_stop_and_latch(self):
        self.assertEqual(self.decide().mode, "CUT_IN")
        r = self.decide(t=.1, area_clear=False)
        self.assertEqual(r.mode, "STOP")
        self.assertEqual(r.cmd, ZERO)
        r = self.decide(t=.2, area_clear=True)
        self.assertEqual(r.reason, "latched_stop")
        self.assertEqual(r.mode, "STOP")
        self.c.reset()
        r = self.decide(t=.3, position=worker(.50))
        self.assertEqual(r.mode, "NORMAL")

    def test_invalid_robot_pose(self):
        r = self.decide(robot_valid=False)
        self.assertEqual(r.mode, "STOP")
        self.assertEqual(r.cmd, ZERO)

    def test_road_boundary_stop(self):
        r = self.decide(robot=(.45, LINE_Y))
        self.assertEqual(r.mode, "STOP")
        self.assertEqual(r.reason, "road_boundary_clearance")

    def test_current_clearance_stop(self):
        r = self.decide(robot=self.position)
        self.assertEqual(r.mode, "STOP")
        self.assertEqual(r.reason, "current_clearance_violation")

    def test_unmeasured_backward_stop(self):
        r = self.decide(robot=(1.35, self.target[1]))
        self.assertEqual(r.mode, "STOP")
        self.assertEqual(r.reason, "backward_speed_unmeasured")
        self.assertEqual(r.cmd, ZERO)

    def test_missing_configuration(self):
        with self.assertRaises(ValueError):
            new_cutin(worker_radius=None)

    def test_reverse_side_target(self):
        x, y = target_for(worker(.20, side=-1), side=-1)
        self.assertAlmostEqual(x, .90)
        self.assertGreater(y, LINE_Y)
        self.assertLess(y, worker(.20, side=-1)[1])


def observation(wid, d, *, t=1., x=.45, future=False):
    p = worker(d, x=x)
    return dict(t=t, id=wid, x=p[0], y=p[1], valid=True, src="meas",
                distance=d, will_enter_20cm=future)


class TestMostDangerousSelection(unittest.TestCase):
    def select(self, *obs):
        return select_most_dangerous(obs, now_ts=1.)[0]

    def test_crossed_line_first(self):
        r = self.select(observation(1,.19), observation(2,-.01),
                        observation(3,.30,future=True))
        self.assertEqual((r.id,r.risk_level),(2,"LINE_CROSSED"))

    def test_inside_before_predicted(self):
        r = self.select(observation(1,.19), observation(2,.30,future=True))
        self.assertEqual((r.id,r.risk_level),(1,"DANGER"))

    def test_prediction_priority(self):
        r = self.select(observation(1,.22), observation(2,.40,future=True))
        self.assertEqual((r.id,r.risk_level),(2,"WARNING"))

    def test_configured_guard_distance_selects_stationary_worker(self):
        r, _ = select_most_dangerous(
            [observation(1, .29), observation(2, .35, future=True)],
            now_ts=1., danger_distance=.30)
        self.assertEqual(r.id, 1)

    def test_closest_within_same_tier(self):
        r = self.select(observation(1,.17), observation(2,.11))
        self.assertEqual(r.id,2)

    def test_id_tie_and_order_independence(self):
        a,b = observation(9,.3), observation(4,.3)
        self.assertEqual(self.select(a,b).id,4)
        self.assertEqual(self.select(b,a).id,4)

    def test_output_exact_upstream_data(self):
        p=observation(8,.14,x=.65)
        r=self.select(p).to_dict()
        for key in ("id","x","y","distance","t"):
            self.assertEqual(r[key],p[key])

    def test_empty_duplicate_invalid_batches(self):
        a=observation(1,.20)
        for batch in ([],[a,a],[a,dict(observation(2,.1),valid=False)],
                      [dict(a,will_enter_20cm=None)],[dict(a,t=.1)],
                      [dict(a,distance=math.nan)]):
            with self.subTest(batch=batch):
                with self.assertRaises(ValueError):
                    select_most_dangerous(batch, now_ts=1.)


class TestSideGuardTargetLock(unittest.TestCase):
    verification = dict(
        HARDWARE_CONTROL_ENABLED=True,
        COORDINATE_FRAME_VERIFIED=True,
        COORDINATE_ORIGIN_VERIFIED=True,
        ROAD_SIDE=1,
        ROAD_LINE=cfg.LEFT_TAPE_OUTER_Y,
        WORKER_RADIUS=.04,
        MIN_MARGIN=.01,
        PATH_ALLOWANCE=.002,
        STOP_DELAY=.1,
        STOP_DISTANCE=.001,
    )

    @staticmethod
    def frame(t, workers):
        return dict(
            t=t,
            robot=dict(ok=True, y=cfg.LEFT_TAPE_OUTER_Y-.095, psi_deg=0.),
            workers=workers,
        )

    def test_selected_id_is_kept_when_another_worker_becomes_riskier(self):
        from unittest.mock import patch
        from guard import SideGuard

        guard = SideGuard()

        def frame(t, workers):
            return dict(
                t=t,
                robot=dict(ok=True, y=cfg.LEFT_TAPE_OUTER_Y-.095, psi_deg=0.),
                workers=workers,
            )

        first_t = time.monotonic()
        first = frame(first_t, [
            dict(id=11, x=.496, y=.05, vy=0., src="meas", in_lane=True),
            dict(id=22, x=1.50, y=-.20, vy=0., src="meas", in_lane=True),
        ])
        with patch.multiple(cfg, **self.verification):
            first_cmd = guard.step(first, None, 1, .10)
            self.assertEqual(guard._target_worker_id, 11)
            self.assertGreater(first_cmd[0][0], 0)

            stopped_t = time.monotonic()
            stopped = frame(stopped_t, [
                dict(id=11, x=.496, y=.05, vy=0., src="meas", in_lane=True),
                dict(id=22, x=1.50, y=.11, vy=0., src="meas", in_lane=True),
            ])
            next_cmd = guard.step(stopped, None, 1, .10)
            self.assertEqual(guard._target_worker_id, 11)
            self.assertGreater(next_cmd[0][0], 0)

    def test_brief_worker_dropout_keeps_guard_on_locked_id(self):
        from unittest.mock import patch
        from guard import SideGuard

        guard = SideGuard()
        observed = self.frame(100.0, [
            dict(id=11, x=.496, y=.05, vy=0., src="meas", in_lane=True)
        ])
        missing = self.frame(100.05, [])
        with patch.multiple(cfg, **self.verification), \
                patch("guard.time.monotonic", side_effect=(100.0, 100.05)):
            first = guard.step(observed, None, 1, None)
            continued = guard.step(missing, None, 1, None)

        self.assertGreater(first[0][0], 0)
        self.assertGreater(continued[0][0], 0)
        self.assertEqual(guard._target_worker_id, 11)
        self.assertEqual(guard.why, "worker_temporarily_unseen")

    def test_new_id_is_reacquired_only_with_unique_nearby_measurement(self):
        from unittest.mock import patch
        from guard import SideGuard

        guard = SideGuard()
        observed = self.frame(100.0, [
            dict(id=11, x=.496, y=.05, vy=0., src="meas", in_lane=True)
        ])
        # The robot's measured command moves it 7.5 mm during this interval.
        reassociated = self.frame(100.05, [
            dict(id=12, x=.4885, y=.05, vy=0., src="meas", in_lane=True)
        ])
        with patch.multiple(cfg, **self.verification), \
                patch("guard.time.monotonic", side_effect=(100.0, 100.05)):
            guard.step(observed, None, 1, None)
            continued = guard.step(reassociated, None, 1, None)

        self.assertGreater(continued[0][0], 0)
        self.assertEqual(guard._target_worker_id, 12)

    def test_ambiguous_reacquisition_does_not_replace_locked_id(self):
        from unittest.mock import patch
        from guard import SideGuard

        guard = SideGuard()
        observed = self.frame(100.0, [
            dict(id=11, x=.496, y=.05, vy=0., src="meas", in_lane=True)
        ])
        changed_ids = self.frame(100.05, [
            dict(id=12, x=.4885, y=.05, vy=0., src="meas", in_lane=True),
            dict(id=13, x=.4985, y=.05, vy=0., src="meas", in_lane=True),
        ])
        with patch.multiple(cfg, **self.verification), \
                patch("guard.time.monotonic", side_effect=(100.0, 100.05)):
            guard.step(observed, None, 1, None)
            result = guard.step(changed_ids, None, 1, None)

        self.assertEqual(result[0], [0, 0, 0, 0])
        self.assertEqual(guard._target_worker_id, 11)

    def test_far_new_id_keeps_locked_target_during_bounded_dropout(self):
        from unittest.mock import patch
        from guard import SideGuard

        guard = SideGuard()
        observed = self.frame(100.0, [
            dict(id=11, x=.496, y=.05, vy=0., src="meas", in_lane=True)
        ])
        unrelated = self.frame(100.05, [
            dict(id=12, x=1.50, y=-.20, vy=0., src="meas", in_lane=True)
        ])
        with patch.multiple(cfg, **self.verification), \
                patch("guard.time.monotonic", side_effect=(100.0, 100.05)):
            guard.step(observed, None, 1, None)
            result = guard.step(unrelated, None, 1, None)

        self.assertGreater(result[0][0], 0)
        self.assertEqual(guard._target_worker_id, 11)
        self.assertEqual(guard.why, "worker_temporarily_unseen")

    def test_worker_dropout_advances_until_right_sensor(self):
        from unittest.mock import patch
        from guard import SideGuard

        for missing_t in (100.16, 100.15):
            with self.subTest(missing_t=missing_t):
                guard = SideGuard()
                observed = self.frame(100.0, [
                    dict(id=11, x=.496, y=.05, vy=0., src="meas",
                         in_lane=True)
                ])
                missing = self.frame(missing_t, [])
                with patch.multiple(cfg, **self.verification), \
                        patch("guard.time.monotonic",
                              side_effect=(100.0, missing_t)):
                    guard.step(observed, None, 1, None)
                    advancing = guard.step(missing, None, 1, None)

                self.assertGreater(min(advancing[0]), 0)
                self.assertEqual(guard.why, "advance_until_right_sensor")

    def test_no_observed_worker_never_uses_a_blind_target(self):
        from unittest.mock import patch
        from guard import SideGuard

        guard = SideGuard()
        frame = self.frame(100.0, [])
        with patch.multiple(cfg, **self.verification), \
                patch("guard.time.monotonic", return_value=100.0):
            result = guard.step(frame, None, 1, None)

        self.assertIsNone(result)
        self.assertIsNone(guard._target_worker_id)
        self.assertFalse(guard._held)

    def test_rear_worker_is_transformed_to_chassis_axes(self):
        from unittest.mock import patch
        from guard import SideGuard

        rear = dict(t=1., workers=[
            dict(id=7, x=.35, y=.05, vy=0., src="meas", in_lane=True)
        ])
        with patch.multiple(
                cfg, REAR_COORDINATE_FRAME_VERIFIED=True,
                REAR_CALIBRATION_USES_ROTATED_IMAGE=True,
                REAR_CAMERA_OFFSET_X=-.16):
            worker = SideGuard._people(None, rear)[0]

        self.assertEqual(worker["id"], 100007)
        self.assertAlmostEqual(worker["x"], -.51)
        self.assertAlmostEqual(worker["y"], -.05)
        self.assertAlmostEqual(worker["distance"], .35)

    def test_rear_guard_stops_until_rear_frame_and_origin_are_verified(self):
        from unittest.mock import patch
        from guard import SideGuard

        guard = SideGuard()
        t = time.monotonic()
        rear = dict(
            t=t,
            robot=dict(ok=True, y=-.18, psi_deg=0.),
            workers=[dict(id=7, x=.35, y=.05, vy=0.,
                          src="meas", in_lane=True)],
        )
        with patch.multiple(
                cfg, REAR_COORDINATE_FRAME_VERIFIED=False,
                REAR_CALIBRATION_USES_ROTATED_IMAGE=None,
                REAR_CAMERA_OFFSET_X=None):
            result = guard.step(None, rear, -1, None)

        self.assertEqual(result[0], [0, 0, 0, 0])
        self.assertEqual(guard.why, "rear_coordinate_unverified")


class TestSideGuardBoundaryStop(unittest.TestCase):
    verification = dict(
        HARDWARE_CONTROL_ENABLED=True,
        COORDINATE_FRAME_VERIFIED=True,
        COORDINATE_ORIGIN_VERIFIED=True,
        ROAD_SIDE=1,
        ROAD_LINE=cfg.LEFT_TAPE_OUTER_Y,
        WORKER_RADIUS=.04,
        MIN_MARGIN=.01,
        PATH_ALLOWANCE=.002,
        STOP_DELAY=.1,
        STOP_DISTANCE=.001,
    )

    def frame(self, y, workers=()):
        return dict(
            t=time.monotonic(),
            robot=dict(ok=True, y=y, psi_deg=0., lane_width=.58,
                       lane_mode="both"),
            workers=list(workers),
        )

    def test_outside_lane_stops_without_recovery_motion(self):
        from guard import SideGuard
        from unittest.mock import patch

        guard = SideGuard()
        with patch.multiple(cfg, **self.verification):
            self.assertIsNone(guard.step(self.frame(.22), None, 1, None))      # 테이프에 가까운 것은 괜찮음
            result = guard.step(self.frame(cfg.LEFT_TAPE_OUTER_Y + .01), None, 1, None)      # 로봇 중심이 테이프를 넘음

        self.assertEqual(guard.mode, "STOP")
        self.assertEqual(guard.why, "lane_boundary_clearance")
        self.assertEqual(result[0], [0, 0, 0, 0])
        self.assertEqual(result[1], (0., 0.))

    def test_inside_lane_keeps_normal_line_tracking_handoff(self):
        from guard import SideGuard
        from unittest.mock import patch

        guard = SideGuard()
        with patch.multiple(cfg, **self.verification):
            result = guard.step(self.frame(.20), None, 1, None)

        self.assertIsNone(result)

    def test_worker_clear_requires_threshold_and_hold_before_led_off(self):
        from guard import SideGuard

        guard = SideGuard()
        clear = dict(workers=[
            dict(src="meas", y=LINE_Y-.36, vy=0.)
        ])
        near = dict(workers=[
            dict(src="meas", y=LINE_Y-.34, vy=0.)
        ])

        guard._update_worker_clear(clear, 1, True, 1.0)
        self.assertFalse(guard._worker_clear_confirmed)
        guard._update_worker_clear(clear, 1, True, 1.0 + cfg.CLEAR_HOLD)
        self.assertTrue(guard._worker_clear_confirmed)

        guard._update_worker_clear(near, 1, True, 1.0 + cfg.CLEAR_HOLD + .1)
        self.assertFalse(guard._worker_clear_confirmed)
        self.assertEqual(guard.mode, "NORMAL")

    def test_worker_clear_hold_finishes_after_worker_leaves_camera(self):
        from guard import SideGuard

        guard = SideGuard()
        clear = dict(workers=[
            dict(src="meas", y=LINE_Y-.36, vy=0.)
        ])
        unseen = dict(workers=[
            dict(src="pred", y=LINE_Y-.36, vy=0.)
        ])
        guard._update_worker_clear(clear, 1, True, 1.0)
        guard._update_worker_clear(unseen, 1, True, 1.0 + cfg.CLEAR_HOLD)

        self.assertTrue(guard._worker_clear_confirmed)

    def test_worker_missing_before_clear_threshold_does_not_clear_led(self):
        from guard import SideGuard

        guard = SideGuard()
        near = dict(workers=[
            dict(src="meas", y=LINE_Y-.34, vy=0.)
        ])
        unseen = dict(workers=[])
        guard._update_worker_clear(near, 1, True, 1.0)
        guard._update_worker_clear(unseen, 1, True, 1.0 + cfg.CLEAR_HOLD)

        self.assertFalse(guard._worker_clear_confirmed)


class TestCoordinateBridge(unittest.TestCase):
    def bridge(self, **kwargs):
        args=dict(max_alignment_deg=.5,frame_verified=True)
        args.update(kwargs)
        return CoordinateResultBridge(new_prediction(),new_cutin(),**args)

    def robot(self,t=1.):
        return dict(t=t,ok=True,y=LINE_Y-.095,psi_deg=0.,
                    lane_width=.58,lane_mode="both")

    def test_multiple_worker_control(self):
        obs=[observation(1,.50,x=.6),observation(2,.30,x=.45,future=True)]
        r=self.bridge().update(obs,self.robot(),now_ts=1.,area_clear=True)
        self.assertTrue(r.valid)
        self.assertEqual(r.worker_id,2)
        self.assertEqual(r.selected_output()["distance"],.30)
        self.assertEqual(r.robot_position[0],0.)
        self.assertEqual(r.control.mode,"CUT_IN")

    def test_crossed_worker_stop(self):
        r=self.bridge().update([observation(1,.4),observation(2,-.01)],
                               self.robot(),now_ts=1.,area_clear=True)
        self.assertEqual(r.selected_output()["id"],2)
        self.assertEqual(r.control.mode,"STOP")

    def test_normal_handoff_allowed(self):
        b=self.bridge()
        r=b.update([observation(1,.4)],self.robot(),now_ts=1.,area_clear=True)
        self.assertEqual(r.control.mode,"NORMAL")
        r=b.update([observation(2,.35,t=1.1)],self.robot(1.1),
                   now_ts=1.1,area_clear=True)
        self.assertEqual(r.control.mode,"NORMAL")
        self.assertEqual(r.worker_id,2)

    def test_active_handoff_stop(self):
        b=self.bridge()
        r=b.update([observation(1,.30,future=True)],self.robot(),
                   now_ts=1.,area_clear=True)
        self.assertEqual(r.control.mode,"CUT_IN")
        r=b.update([observation(2,.19,t=1.1)],self.robot(1.1),
                   now_ts=1.1,area_clear=True)
        self.assertEqual(r.worker_id,2)
        self.assertEqual(r.control.mode,"STOP")

    def test_nonselected_worker_collision_stop(self):
        # More dangerous worker is farther longitudinally; another worker
        # is at the robot itself, so selection does not waive path safety.
        r=self.bridge().update([observation(1,.19,x=.45),
                                observation(2,.25,x=0.)],
                               dict(self.robot(),y=LINE_Y-.25),
                               now_ts=1.,area_clear=True)
        self.assertEqual(r.worker_id,1)
        self.assertEqual(r.control.reason,"other_worker_clearance_violation")
        self.assertEqual(r.control.cmd,ZERO)

    def test_empty_batch_stop(self):
        r=self.bridge().update([],self.robot(),now_ts=1.,area_clear=True)
        self.assertEqual(r.control.mode,"STOP")

    def test_stale_snapshot(self):
        r=self.bridge().update([observation(1,.35,t=.9)],self.robot(),
                               now_ts=1.,area_clear=True)
        self.assertEqual(r.reason,"stale_or_unsynchronized_snapshot")

    def test_prediction_only_frame(self):
        r=self.bridge().update([dict(observation(1,.3),src="pred")],
                               self.robot(),now_ts=1.,area_clear=True)
        self.assertEqual(r.reason,"no_fresh_worker_measurement")
        self.assertEqual(r.control.mode,"STOP")

    def test_bad_lane_and_heading(self):
        for key,val in (("ok",False),("psi_deg",3.),("lane_mode","left_only")):
            robot=dict(self.robot(),**{key:val})
            r=self.bridge().update([observation(1,.3)],robot,
                                   now_ts=1.,area_clear=True)
            self.assertEqual(r.control.mode,"STOP")

    def test_unverified_frame(self):
        r=self.bridge(frame_verified=False).update([observation(1,.3)],
                                   self.robot(),now_ts=1.,area_clear=True)
        self.assertEqual(r.control.mode,"STOP")

    def test_unknown_area(self):
        r=self.bridge().update([observation(1,.3)],self.robot(),
                               now_ts=1.,area_clear=None)
        self.assertEqual(r.reason,"unknown_area_clear")

    def test_outer_edge(self):
        self.assertAlmostEqual(cfg.LEFT_TAPE_OUTER_Y,.30)
        self.assertAlmostEqual(cfg.RIGHT_TAPE_OUTER_Y,-.30)

class TestSuppliedCoordinateAdapter(unittest.TestCase):
    def snapshot(self):
        return {"t":1., "robot":{"ok":True,"y":.05,"psi_deg":0.,"lane_width":cfg.LANE_WIDTH,"lane_mode":"both"},
                "primary":{"id":999}, "workers":[
                    {"id":1,"x":.4,"y":-.10,"vx":.1,"vy":.05,"src":"meas"},
                    {"id":2,"x":.8,"y":-.20,"vx":.1,"vy":0.,"src":"meas"}]}

    def test_tape_geometry(self):
        self.assertAlmostEqual(cfg.LANE_INNER_WIDTH,.58)
        self.assertAlmostEqual(cfg.LANE_WIDTH,.59)
        self.assertAlmostEqual(cfg.BOARD_WIDTH,.60)

    def test_all_workers_not_primary_and_no_double_transform(self):
        workers,robot=adapt_coordinate_result(self.snapshot(),line_y=.30,road_side=1,camera_origin_offset=(.02,.01))
        self.assertEqual([w['id'] for w in workers],[1,2])
        self.assertAlmostEqual(workers[0]['x'],.42)
        self.assertAlmostEqual(workers[0]['y'],-.10)
        self.assertAlmostEqual(robot['y'],.04)
        self.assertAlmostEqual(workers[0]['distance'],.40)
        self.assertEqual(workers[0]['zone'],'approach')
        self.assertIsNone(workers[0]['enter_prob'])
        chosen,_=select_most_dangerous(workers,now_ts=1.)
        self.assertEqual(chosen.id,1)

    def test_right_side_closing_direction(self):
        snap=self.snapshot();snap['workers'][0].update(y=.10,vy=-.05)
        workers,_=adapt_coordinate_result(snap,line_y=-.30,road_side=-1)
        self.assertAlmostEqual(workers[0]['distance'],.40)
        self.assertTrue(workers[0]['will_enter_20cm'])

    def test_prediction_only_not_valid_measurement(self):
        snap=self.snapshot();snap['workers'][0]['src']='pred'
        workers,_=adapt_coordinate_result(snap,line_y=.30,road_side=1)
        self.assertFalse(workers[0]['visible'])
        with self.assertRaises(ValueError):select_most_dangerous(workers,now_ts=1.)

    def test_lane_loss_rejected(self):
        snap=self.snapshot();snap['robot']['lane_mode']='left_only'
        with self.assertRaises(ValueError):adapt_coordinate_result(snap,line_y=.30,road_side=1)


class TestFrontCalibration(unittest.TestCase):
    def test_active_front_calibration(self):
        import numpy as np
        path = resolve_front_calibration()
        self.assertEqual(path.name, "calib_front.npz")
        H, size = load_front_calibration()
        self.assertEqual(size, (640, 480))
        self.assertEqual(H.shape, (3, 3))
        self.assertEqual(np.linalg.matrix_rank(H), 3)
        with np.load(path, allow_pickle=False) as d:
            np.testing.assert_array_equal(H, d["H"])

    def test_bad_resolution(self):
        import tempfile
        from pathlib import Path
        import numpy as np
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "bad.npz"
            np.savez(p, H=np.eye(3), img_w=1280, img_h=720)
            with self.assertRaises(ValueError):
                load_front_calibration(p)

    def test_missing_or_rank_deficient(self):
        import tempfile
        from pathlib import Path
        import numpy as np
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "missing.npz"
            with self.assertRaises(FileNotFoundError):
                load_front_calibration(p)
            np.savez(p, H=np.zeros((3,3)), img_w=640, img_h=480)
            with self.assertRaises(ValueError):
                load_front_calibration(p)


class TestRearCalibration(unittest.TestCase):
    def test_supplied_rear_both_matrices(self):
        import numpy as np
        r = load_rear_calibration()
        self.assertEqual(r.path.name, "calib_rear.npz")
        self.assertEqual(r.image_size, (1280, 720))
        with np.load(r.path, allow_pickle=False) as data:
            np.testing.assert_array_equal(r.H, data["H"])
            np.testing.assert_array_equal(r.H_worker, data["H_worker"])
        self.assertEqual(np.linalg.matrix_rank(r.H), 3)
        self.assertEqual(np.linalg.matrix_rank(r.H_worker), 3)

    def test_project_rear_uses_independent_worker_matrix(self):
        import numpy as np
        c = load_rear_calibration()
        pixel = np.array([640.,600.,1.])
        for worker, H in ((False,c.H),(True,c.H_worker)):
            q = H @ pixel
            np.testing.assert_allclose(project_rear_pixel(c,640,600,frame_size=(1280,720),worker=worker),q[:2]/q[2])

    def test_rear_horizon_and_clipped_foot(self):
        c = load_rear_calibration()
        size = c.image_size
        with self.assertRaises(ValueError):
            project_rear_pixel(c,640,0,frame_size=size,worker=True)
        self.assertIsNone(project_rear_worker_box(c,(600,400,680,719),
            frame_size=size,uses_rotated_image=True))
        self.assertIsNotNone(project_rear_worker_box(c,(600,400,680,600),
            frame_size=size,uses_rotated_image=True))

    def test_rear_orientation_not_guessed(self):
        from unittest.mock import patch
        with patch.object(cfg,"REAR_CALIBRATION_USES_ROTATED_IMAGE",None):
            with self.assertRaises(ValueError):
                rear_display_to_calibration_pixel(640,600,frame_size=(1280,720))
        self.assertEqual(rear_display_to_calibration_pixel(640,600,
            frame_size=(1280,720),uses_rotated_image=True),(640.,600.))

    def test_rear_rejects_wrong_resolution(self):
        c = load_rear_calibration()
        with self.assertRaises(ValueError):
            project_rear_pixel(c,320,300,frame_size=(640,480))
        with self.assertRaises(ValueError):
            project_rear_pixel(c,-1,300,frame_size=(1280,720))
        with self.assertRaises((ValueError,KeyError)):
            load_rear_calibration(resolve_front_calibration())

    def test_rear_invalid_worker_matrix(self):
        import tempfile
        import numpy as np
        from pathlib import Path
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/"bad.npz"
            np.savez(p,H=np.eye(3),H_worker=np.zeros((3,3)),img_w=1280,img_h=720)
            with self.assertRaises(ValueError):
                load_rear_calibration(p)


class TestMQIntegration(unittest.TestCase):
    def setUp(self):
        from unittest.mock import patch
        self.flag=patch.object(cfg,"MQ_REAR_COMMON_FRAME_VERIFIED",True)
        self.flag.start()
        self.addCleanup(self.flag.stop)
        self.cache={}
        self.sent=[]
        self.bridge=CoordinateResultBridge(new_prediction(),new_cutin(),
            max_alignment_deg=2.,frame_verified=True)
        self.adapter=MQGuardAdapter(self.bridge,mq=None,cache=self.cache,
            recv_fn=lambda mq,cache,topic:cache.get(topic),worker_topic="WORKER",
            robot_topic="ROBOT_TEST",ultrasonic_topic="US_TEST")

    def row(self,wid,x,d,*,camera="front",approach=False,t=1.):
        return dict(worker_id=wid,worker_x=x,worker_y=LINE_Y-d,
                    worker_d=d,dy=.1,confidence=.9,visible=True,camera=camera,
                    coordinate_frame="lane",will_enter_20cm=approach,t=t)

    def frame(self,t=1.,distance_cm=30.,workers=None):
        if workers is None:
            workers=[self.row(1,.45,.49,t=t)]
        self.cache.update(WORKER=dict(t=t,workers=workers),
            ROBOT_TEST=dict(t=t,ok=True,y=LINE_Y-cfg.SIM_GUARD_DEPTH,psi_deg=0.,lane_width=cfg.LANE_WIDTH,lane_mode="both"),
            US_TEST=dict(t=t,valid=True,side="right",distance_cm=distance_cm))
        return self.adapter.step(now_ts=t,area_clear=True)

    def test_upstream_common_frame_selects_rear_risk(self):
        r=self.frame(workers=[self.row(1,.5,.49),
                              self.row(2,-.5,.35,camera="rear",approach=True)])
        self.assertEqual(r["worker_id"],2)
        self.assertEqual(r["worker_x"],-.5)
        self.assertTrue(r["proposal_only"])
        self.assertFalse(r["motion_authorized"])

    def test_normal_then_cutin(self):
        self.assertEqual(self.frame()["mode"],"NORMAL")
        r=self.frame(1.1,workers=[self.row(1,.45,.35,t=1.1,approach=True)])
        self.assertEqual(r["mode"],"CUT_IN")
        self.assertNotEqual((r["pwm_x"],r["pwm_y"],r["pwm_z"]),ZERO)

    def test_ultrasonic_near_stops_and_warns(self):
        r=self.frame(distance_cm=5.)
        self.assertEqual(r["mode"],"STOP")
        self.assertTrue(r["buzzer_on"] and r["red_led_on"])
        self.assertEqual((r["pwm_x"],r["pwm_y"],r["pwm_z"]),ZERO)

    def test_stale_sensor_blocks(self):
        self.frame()
        self.cache["US_TEST"]["t"]=0.
        r=self.adapter.step(now_ts=1.1,area_clear=True)
        self.assertEqual(r["mode"],"STOP")
        self.assertFalse(r["right_sensor_valid"])

    def test_flat_example_without_metadata_rejected(self):
        self.cache.update(WORKER=dict(worker_id=1,worker_x=.5,worker_y=0.,
             worker_d=.30,dy=.1,confidence=.9),
             ROBOT_TEST=dict(t=1.,ok=True,y=0.,psi_deg=0.,lane_width=.59,lane_mode="both"),
             US_TEST=dict(t=1.,valid=True,distance_cm=30.))
        r=self.adapter.step(now_ts=1.,area_clear=True)
        self.assertEqual(r["mode"],"STOP")
        self.assertEqual(r["reason"],"complete_worker_batch_required")

    def test_flat_complete_with_metadata_accepted(self):
        self.frame()
        w=self.row(1,.45,.49,t=1.1)
        self.cache["WORKER"]=dict(w,complete=True)
        self.cache["ROBOT_TEST"]["t"]=1.1
        self.cache["US_TEST"]["t"]=1.1
        self.assertEqual(self.adapter.step(now_ts=1.1,area_clear=True)["mode"],"NORMAL")

    def test_duplicate_global_id_rejected(self):
        r=self.frame(workers=[self.row(1,.5,.49),self.row(1,-.5,.40,camera="rear")])
        self.assertEqual(r["mode"],"STOP")

    def test_distance_mismatch_rejected(self):
        w=self.row(1,.5,.49)
        w["worker_d"] = .1
        self.assertEqual(self.frame(workers=[w])["mode"],"STOP")

    def test_unverified_rear_frame_blocked(self):
        from unittest.mock import patch
        with patch.object(cfg,"MQ_REAR_COMMON_FRAME_VERIFIED",False):
            r=self.frame(workers=[self.row(1,-.5,.40,camera="rear")])
            self.assertEqual(r["reason"],"upstream_rear_common_frame_unverified")
            self.assertEqual(r["mode"],"STOP")

    def test_explicit_combined_output_send(self):
        self.adapter.publish=True
        self.adapter.output_topic="OUTPUT_TEST"
        self.adapter.send=lambda mq,topic,**data:self.sent.append((topic,data))
        r=self.frame()
        self.assertEqual(self.sent,[("OUTPUT_TEST",r)])

    def test_separate_camera_topics(self):
        self.adapter=MQGuardAdapter(self.bridge,mq=None,cache=self.cache,
            recv_fn=lambda mq,c,topic:c.get(topic),
            worker_topics={"front":"FRONT_TEST","rear":"REAR_TEST"},
            robot_topic="ROBOT_TEST",ultrasonic_topic="US_TEST")
        self.cache.update(FRONT_TEST=dict(t=1.,workers=[self.row(1,.5,.49)]),
            REAR_TEST=dict(t=1.,workers=[self.row(2,-.5,.35,camera="rear",approach=True)]),
            ROBOT_TEST=dict(t=1.,ok=True,y=0.,psi_deg=0.,lane_width=.59,lane_mode="both"),
            US_TEST=dict(t=1.,valid=True,distance_cm=30.))
        r=self.adapter.step(now_ts=1.,area_clear=True)
        self.assertEqual(r["worker_id"],2)

    def test_timestamp_not_replaced_by_receive_time(self):
        self.frame()
        self.cache["ROBOT_TEST"]["t"]=1.1
        self.cache["US_TEST"]["t"]=1.1
        r=self.adapter.step(now_ts=1.1,area_clear=True)
        self.assertEqual(r["mode"],"STOP")


class TestRearMountAndWarning(unittest.TestCase):
    def test_raw_calibration_pixel_rotation(self):
        self.assertEqual(rear_display_to_calibration_pixel(0,0,frame_size=(1280,720),uses_rotated_image=False),(1279.,719.))
        self.assertEqual(rear_display_to_calibration_pixel(640,600,frame_size=(1280,720),uses_rotated_image=False),(639.,119.))

    def test_unknown_offset_rejects_local_frame(self):
        from unittest.mock import patch
        with patch.object(cfg,"REAR_COORDINATE_FRAME_VERIFIED",False):
            with self.assertRaises(ValueError):
                rear_local_to_robot(.1,.3)

    def test_verified_synthetic_rear_local_transform(self):
        from unittest.mock import patch
        # Synthetic X offset, not a measured hardware value.
        with patch.object(cfg,"REAR_COORDINATE_FRAME_VERIFIED",True), patch.object(cfg,"REAR_CAMERA_OFFSET_X",-.08):
            self.assertEqual(rear_local_to_robot(.1,.3),(-.38,.1))

    def test_mq_ultrasonic_units_and_warning_timing(self):
        c=new_cutin()
        def us(t,d):
            return c.update_right_warning_from_message(dict(t=t,valid=True,distance=d,unit="m"),now_ts=t)
        self.assertTrue(us(1.,.05).buzzer_on)
        self.assertFalse(us(1.5,.05).red_led_on)
        self.assertFalse(us(2.5,.05).buzzer_on)
        self.assertFalse(us(3.,.1).proximity_detected)


class TestActualTeamMQContract(unittest.TestCase):
    """Exercise the supplied recv/cache contract, without a ZeroMQ broker."""
    @staticmethod
    def recv(mq, cache, topic, timeout=.3):
        cache.update(mq.receive_latest())
        message = cache.get(topic)
        if message is None or mq.now - message["timestamp"] > timeout:
            return None
        return message["data"]

    class FakeMQ:
        def __init__(self):
            self.now = 10.
            self.pending = {}
        def receive_latest(self):
            out, self.pending = self.pending, {}
            return out

    def test_publication_freshness_not_acquisition_time(self):
        from coordinate_transform import TeamMQReader
        mq=self.FakeMQ()
        mq.pending["perception.worker"]={"timestamp":9.9,
                                        "data":{"worker_id":1,"worker_x":.4}}
        reader=TeamMQReader(mq,{},self.recv,clock=lambda:mq.now)
        first=reader.read("perception.worker")
        self.assertTrue(first["fresh"])
        self.assertNotIn("t",first["data"])
        mq.now=10.25
        self.assertFalse(reader.read("perception.worker")["fresh"])

    def test_interleaved_topics_preserved_by_shared_cache(self):
        from coordinate_transform import TeamMQReader
        mq=self.FakeMQ()
        mq.pending={"perception.worker":{"timestamp":10.,"data":{"worker_id":1}},
                    "sensor.ultrasonic":{"timestamp":10.,"data":{"side_d":5}}}
        reader=TeamMQReader(mq,{},self.recv,clock=lambda:mq.now)
        self.assertEqual(reader.read("perception.worker")["data"]["worker_id"],1)
        self.assertEqual(reader.read("sensor.ultrasonic")["data"]["side_d"],5)

    def test_future_publication_rejected(self):
        from coordinate_transform import TeamMQReader
        mq=self.FakeMQ()
        mq.pending["sensor.ultrasonic"]={"timestamp":11.,"data":{"side_d":5}}
        self.assertFalse(TeamMQReader(mq,{},self.recv,clock=lambda:mq.now)
                         .read("sensor.ultrasonic")["fresh"])

    def test_side_d_units(self):
        from cutin_side import right_distance_from_message
        from unittest.mock import patch
        msg=dict(t=1.,valid=True,side="right",side_d=5)
        with patch.object(cfg,"MQ_SIDE_D_UNIT",None):
            self.assertIsNone(right_distance_from_message(msg,now_ts=1.,max_age=.25))
        for unit, raw in (("cm",5),("m",.05),("mm",50)):
            self.assertAlmostEqual(right_distance_from_message(
                dict(msg,side_d=raw,unit=unit),now_ts=1.,max_age=.25),5.)
        self.assertIsNone(right_distance_from_message(
            dict(msg,unit="cm",valid=False),now_ts=1.,max_age=.25))

    def test_actual_topic_names_and_publish_block(self):
        import sys
        import types
        from unittest.mock import patch
        from coordinate_transform import MQGuardAdapter
        comm=types.ModuleType("communication")
        comm.topics=types.SimpleNamespace(WORKERS="perception.workers",
                 LANE="perception.lane",ULTRASONICS="sensor.ultrasonics",
                 TARGET="tracking.target",MODE="decision.mode")
        interface=types.ModuleType("communication.interface")
        interface.recv=self.recv
        bridge=CoordinateResultBridge(new_prediction(),new_cutin(),
            max_alignment_deg=2.,frame_verified=True)
        with patch.dict(sys.modules,{"communication":comm,
                                    "communication.interface":interface}):
            adapter=MQGuardAdapter.from_team(bridge,mq=self.FakeMQ(),cache={})
            self.assertEqual(adapter.worker_topic,"perception.workers")
            self.assertEqual(adapter.robot_topic,"perception.lane")
            self.assertEqual(adapter.ultrasonic_topic,"sensor.ultrasonics")
            self.assertIsNone(adapter.output_topic)
            with self.assertRaises(ValueError):
                MQGuardAdapter.from_team(bridge,mq=self.FakeMQ(),cache={},publish=True)


class TestStrictFieldsPreview(unittest.TestCase):
    def state(self, data):
        return dict(fresh=True,schema_valid=True,data=data)

    def test_work_list_and_target_remain_separate(self):
        from coordinate_transform import team_payload_preview
        states=dict(WORKERS=self.state({"workers":[
            dict(id=1,x=.2,y=-.1),dict(id=2,x=.3,y=.15)]}),
            TARGET=self.state(dict(target_id=1,target_x=.2,target_y=-.1,
                                   target_vx=.1,target_vy=.2,target_src="meas")),
            LANE=self.state(dict(robot_y=0.,robot_d=.295,lane_detected=True)),
            ULTRASONICS=self.state(dict(side_f=.6,side_d=.05)))
        p=team_payload_preview(states,line_y=LINE_Y,road_side=1)
        self.assertEqual(p["nearest_by_signed_distance_id"],2)
        self.assertTrue(p["workers"][1]["in_20cm_zone"])
        self.assertEqual(p["target"]["target_id"],1)
        self.assertEqual(p["right_reported_distance_cm"],5.)
        self.assertTrue(p["reported_near_5cm"])
        self.assertFalse(p["motion_authorized"])

    def test_unknown_boundary_and_empty_batch(self):
        from coordinate_transform import team_payload_preview
        p=team_payload_preview(dict(WORKERS=self.state({"workers":[]})))
        self.assertTrue(p["worker_batch_valid"])
        self.assertIsNone(p["nearest_by_signed_distance_id"])
        self.assertFalse(p["motion_authorized"])

    def test_missing_and_duplicate_rejected(self):
        from coordinate_transform import team_payload_preview
        for rows in ([dict(id=1,x=.2,y=None)],
                     [dict(id=1,x=.2,y=0.),dict(id=1,x=.4,y=0.)]):
            p=team_payload_preview(dict(WORKERS=self.state({"workers":rows})))
            self.assertFalse(p["worker_batch_valid"])
            self.assertEqual(p["workers"],[])

    def test_sonar_missing_stale_and_range_limit(self):
        from coordinate_transform import team_payload_preview
        for state in (self.state(dict(side_d=None)), self.state(dict(side_d=4)),
                      dict(fresh=False,data=dict(side_d=.01))):
            self.assertIsNone(team_payload_preview(dict(ULTRASONICS=state))["reported_near_5cm"])
        self.assertFalse(team_payload_preview(dict(ULTRASONICS=self.state(
            dict(side_d=.051))))["reported_near_5cm"])

    def test_schema_rejection(self):
        from coordinate_transform import TeamMQReader
        mq=TestActualTeamMQContract.FakeMQ()
        mq.pending["perception.workers"]=dict(timestamp=10.,data={"workers":[],"extra":1})
        reader=TeamMQReader(mq,{},TestActualTeamMQContract.recv,
            clock=lambda:mq.now,check_fn=lambda topic,data:["extra: unknown field"])
        r=reader.read("perception.workers")
        self.assertTrue(r["fresh"])
        self.assertFalse(r["schema_valid"])
        self.assertIsNone(r["data"])


class TestSplitTrackingTopics(unittest.TestCase):
    def messages(self, t=10., workers=None):
        # Entries: id, x, signed distance, visible, time_until_line
        if workers is None:
            workers=[(7,.6,.40,True,3.), (19,-.5,.35,True,1.)]
        names=cfg.MQ_TRACKING_TOPIC_NAMES
        payloads=[[], [], [], []]
        for wid,x,d,visible,ttl in workers:
            rows=(dict(id=wid,x=x,y=LINE_Y-d),dict(id=wid,visible=visible),
                  dict(id=wid,dist_to_line=abs(d)),dict(id=wid,time_to_line=ttl))
            for out,row in zip(payloads,rows):
                out.append(row)
        # Deliberately reverse one topic to verify join by ID, not list index.
        payloads[1].reverse()
        return {name:dict(t=t,workers=rows) for name,rows in zip(names,payloads)}

    def merge(self,messages):
        from coordinate_transform import merge_tracking_workers
        return merge_tracking_workers(messages, now_ts=10.,line_y=LINE_Y,road_side=1)

    def test_entry_time(self):
        from prediction_side import entry_time_20cm
        self.assertAlmostEqual(entry_time_20cm(.40,2.),1.)
        self.assertIsNone(entry_time_20cm(.40,None))
        self.assertEqual(entry_time_20cm(.20,None),0.)
        self.assertEqual(entry_time_20cm(-.1,0.),0.)

    def test_same_id_join_and_forecast_select(self):
        rows=self.merge(self.messages())
        selection,_=select_most_dangerous(rows,now_ts=10.)
        self.assertEqual(selection.id,19)
        self.assertEqual(selection.x,-.5)
        self.assertEqual(selection.risk_level,"WARNING")
        self.assertAlmostEqual(rows[1]["time_to_20cm"],.15/.35)
        self.assertFalse(rows[0]["will_enter_20cm"])

    def test_crossing_and_no_approach(self):
        rows=self.merge(self.messages(workers=[(1,.5,-.05,True,0.),
                                               (2,.4,.25,True,None)]))
        self.assertLess(rows[0]["distance"],0.)
        self.assertFalse(rows[1]["will_enter_20cm"])
        self.assertEqual(select_most_dangerous(rows,now_ts=10.)[0].risk_level,"LINE_CROSSED")

    def test_invisible_worker_is_preserved_but_not_authorized(self):
        rows=self.merge(self.messages(workers=[(1,.5,.35,False,1.)]))
        self.assertEqual(rows[0]["src"],"pred")
        with self.assertRaisesRegex(ValueError,"no_fresh_worker_measurement"):
            select_most_dangerous(rows,now_ts=10.)

    def test_inconsistent_t(self):
        data=self.messages()
        data["WORKER_VISIBLE"]["t"]=9.9
        with self.assertRaisesRegex(ValueError,"unsynchronized"):
            self.merge(data)

    def test_stale_and_future(self):
        for t in (9.,10.1):
            with self.subTest(t=t), self.assertRaisesRegex(ValueError,"stale"):
                self.merge(self.messages(t=t))

    def test_missing_or_duplicate_ids(self):
        for mode in ("missing","duplicate","missing_topic"):
            with self.subTest(mode=mode):
                data=self.messages()
                if mode=="missing": data["WORKER_VISIBLE"]["workers"].pop()
                elif mode=="duplicate": data["WORKER_VISIBLE"]["workers"].append(data["WORKER_VISIBLE"]["workers"][0])
                else: data.pop("WORKER_VISIBLE")
                with self.assertRaises(ValueError): self.merge(data)

    def test_mismatched_line_reference(self):
        data=self.messages()
        data["WORKER_LINE_DISTANCE"]["workers"][0]["dist_to_line"]=.15
        with self.assertRaisesRegex(ValueError,"line_reference_mismatch"):
            self.merge(data)

    def test_missing_time_field_not_clear(self):
        data=self.messages()
        del data["WORKER_LINE_TIME"]["workers"][0]["time_to_line"]
        with self.assertRaisesRegex(ValueError,"missing_worker_line_time"):
            self.merge(data)

    def test_preview_uses_actual_schema(self):
        from communication import topics
        from coordinate_transform import tracking_payload_preview
        payloads=self.messages()
        for name,data in payloads.items():
            self.assertEqual(topics.check(getattr(topics,name),data),[])
        states={n:dict(fresh=True,schema_valid=True,data=d) for n,d in payloads.items()}
        r=tracking_payload_preview(states,now_ts=10.,line_y=LINE_Y,road_side=1)
        self.assertEqual(r["selected"]["id"],19)
        self.assertFalse(r["motion_authorized"])
        states["WORKER_VISIBLE"]["fresh"]=False
        r=tracking_payload_preview(states,now_ts=10.,line_y=LINE_Y,road_side=1)
        self.assertFalse(r["valid"])

    def test_adapter_proposes_only_with_verified_inputs(self):
        from unittest.mock import patch
        bridge=CoordinateResultBridge(new_prediction(),new_cutin(),
            max_alignment_deg=2.,frame_verified=True)
        topics={name:name for name in cfg.MQ_TRACKING_TOPIC_NAMES}
        cache=self.messages(workers=[(1,.45,.35,True,1.)])
        adapter=MQGuardAdapter(bridge,mq=None,cache=cache,
            recv_fn=lambda mq,cache,topic:cache.get(topic),
            worker_topic="legacy",tracking_topics=topics)
        pose=dict(t=10.,ok=True,y=LINE_Y-cfg.SIM_GUARD_DEPTH,psi_deg=0.,lane_width=cfg.LANE_WIDTH,lane_mode="both")
        sonar=dict(t=10.,valid=True,side="right",distance_cm=30.)
        with patch.object(cfg,"MQ_TRACKING_FRAME_VERIFIED",True):
            r=adapter.step(now_ts=10.,robot=pose,ultrasonic=sonar,area_clear=True)
        self.assertEqual(r["worker_id"],1)
        self.assertEqual(r["mode"],"CUT_IN")
        self.assertFalse(r["motion_authorized"])

    def test_adapter_refuses_unverified_tracking(self):
        bridge=CoordinateResultBridge(new_prediction(),new_cutin(),
            max_alignment_deg=2.,frame_verified=True)
        cache=self.messages()
        adapter=MQGuardAdapter(bridge,mq=None,cache=cache,
            recv_fn=lambda mq,cache,topic:cache.get(topic),
            worker_topic="legacy",tracking_topics={n:n for n in cfg.MQ_TRACKING_TOPIC_NAMES})
        r=adapter.step(now_ts=10.,area_clear=True)
        self.assertEqual(r["mode"],"STOP")
        self.assertEqual(r["reason"],"tracking_frame_or_clock_unverified")
        self.assertEqual((r["pwm_x"],r["pwm_y"],r["pwm_z"]),ZERO)


class TestVirtualGuardAdapter(unittest.TestCase):
    """Known simulator bus contract; no physical outputs or simulator process."""
    def setUp(self):
        from guard import TeamSimulationGuard
        self.settings = dict(WORK_LANE=2, BOARD_WIDTH=.60, TRACK_LENGTH=2.70,
            FRONT_CAM_X=.10, MSG_MAX_AGE=.30, ROBOT_LENGTH=.20874,
            ROBOT_WIDTH=.16583, SIM={"WORKER_RADIUS":.04}, CMD_TIMEOUT=.2)
        self.guard = TeamSimulationGuard(self.settings)

    def packets(self, distance=.40, t=1., *, move="to_line", line=True,
                robot_y=-.123):
        return dict(
            odom=dict(t=t,x=.30,y=robot_y,yaw=0.),
            line_state=dict(t=t,valid=line),
            ultrasonic=dict(t=t,front=.9,right=None),
            workers=dict(t=t,workers=[dict(id=5,visible=True,x=.80,
                y=-distance-robot_y,dist_to_line=distance,zone="approach",
                move=move,time_to_line=2. if move=="to_line" else None)]))

    def test_stationary_worker_inside_30cm_uses_longitudinal_standoff(self):
        result = self.guard.step(
            self.packets(distance=.25, move="stationary"), 1.)
        self.assertEqual(result["mode"], "CUT_IN")
        self.assertEqual(result["selected_id"], 5)
        self.assertGreater(result["speed"][0], 0.)
        body_gap = (
            .90 - result["target"][0]
            - (self.guard.cut.length / 2 + self.guard.cut.radius
               + self.guard.cut.margin + self.guard.cut.allowance)
        )
        self.assertAlmostEqual(
            body_gap, cfg.GUARD_LONGITUDINAL_CLEARANCE
            + self.guard.cut.tolerance)

    def test_active_target_id_survives_another_worker_becoming_riskier(self):
        first = self.packets(distance=.35, robot_y=-.105)
        first["workers"]["workers"][0].update(id=11)
        result = self.guard.step(first, 1.)
        self.assertEqual(result["mode"], "CUT_IN")
        self.assertEqual(result["selected_id"], 11)

        next_frame = self.packets(
            distance=.35, t=1.1, move="stationary", robot_y=-.105
        )
        target = next_frame["workers"]["workers"][0]
        target.update(id=11, time_to_line=None)
        other = dict(target, id=22, x=2.0, dist_to_line=.19,
                     y=-.19+.123, zone="block", move="stationary")
        next_frame["workers"]["workers"].append(other)

        result = self.guard.step(next_frame, 1.1)
        self.assertEqual(result["mode"], "CUT_IN")
        self.assertEqual(result["selected_id"], 11)
        self.assertGreater(result["speed"][0], 0.)

    def test_wait_then_predictive_forward_virtual(self):
        r=self.guard.step(self.packets(.49,move="still"),1.)
        self.assertEqual(r["mode"],"NORMAL")
        self.assertEqual(r["speed"],(0.,0.))
        r=self.guard.step(self.packets(.40,1.1),1.1)
        self.assertEqual(r["mode"],"CUT_IN",r)
        self.assertGreater(r["speed"][0],0.)
        self.assertEqual(r["speed"][1],0.)
        self.assertEqual(r["selected_id"],5)

    def test_virtual_lateral_tolerance_both_directions(self):
        from guard import TeamSimulationGuard
        for mm in (-10.1, -10, -8, 8, 10, 10.1):
            with self.subTest(mm=mm):
                guard = TeamSimulationGuard(self.settings)
                target = calculate_target(
                    (.80, -.40), 0., 1, guard.cut.width, guard.cut.radius,
                    guard.cut.margin, guard.cut.allowance,
                    worker_clearance=cfg.GUARD_LONGITUDINAL_CLEARANCE
                )
                base_y = target[1]
                self.assertEqual(
                    guard.step(self.packets(robot_y=base_y), 1.)["mode"],
                    "CUT_IN"
                )
                p = self.packets(t=1.1, robot_y=base_y + mm / 1000)
                result = guard.step(p, 1.1)
                if abs(mm) <= 10:
                    self.assertEqual(result["reason"], "guard_move")
                    self.assertGreater(result["speed"][0], 0.)
                    self.assertEqual(result["speed"][1], 0.)
                else:
                    self.assertEqual(result["reason"], "lateral_drift_stop")
                    self.assertEqual(result["speed"], (0., 0.))

    def test_missing_and_invalid_lane_stop(self):
        self.assertEqual(self.guard.step({},1.)["speed"],(0.,0.))
        p=self.packets(line=False)
        self.assertEqual(self.guard.step(p,1.)["reason"],"lane_not_detected")

    def test_close_worker_uses_safe_longitudinal_standoff(self):
        p=self.packets(.18)
        r=self.guard.step(p,1.)
        self.assertEqual(r["mode"],"CUT_IN")
        self.assertGreater(r["speed"][0],0.)
        body_gap = (
            .90 - r["target"][0]
            - (self.guard.cut.length / 2 + self.guard.cut.radius
               + self.guard.cut.margin + self.guard.cut.allowance)
        )
        self.assertAlmostEqual(
            body_gap, cfg.GUARD_LONGITUDINAL_CLEARANCE
            + self.guard.cut.tolerance)

    def test_right_proximity_stops(self):
        p=self.packets()
        p["ultrasonic"]["right"]=.05
        self.assertEqual(self.guard.step(p,1.)["reason"],"right_5cm")

    def test_preview_panel_rejects_missing_camera_pixels(self):
        from guard import VirtualOpenCVPreview
        from unittest.mock import Mock
        import numpy as np
        obj = VirtualOpenCVPreview.__new__(VirtualOpenCVPreview)
        obj.np=np
        obj.cv2=Mock()
        obj.cv2.FONT_HERSHEY_SIMPLEX=0
        obj.cv2.LINE_AA=0
        image=obj._panel(None,"FRONT")
        self.assertEqual(image.shape,(228,384,3))
        obj.cv2.resize.assert_not_called()
        obj.cv2.resize.return_value=np.zeros((204,384,3),dtype=np.uint8)
        image=obj._panel(np.zeros((480,640,3),dtype=np.uint8),"FRONT")
        obj.cv2.resize.assert_called_once()
        self.assertEqual(image.shape,(228,384,3))


if __name__ == "__main__":
    unittest.main(verbosity=2)
