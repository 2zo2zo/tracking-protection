"""Unit tests for predictive 20 cm guard logic. Offline; no motor output."""

import unittest
import math

import config as cfg
from prediction_side import PredictionSide, CUTIN_DISTANCE, select_most_dangerous
from target_position import calculate_target
from cutin_side import CutinSide
from coordinate_transform import (CoordinateResultBridge, adapt_coordinate_result,
                                  resolve_front_calibration, load_front_calibration)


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


def target_for(position, side=ROAD_SIDE):
    return calculate_target(
        position, LINE_Y, side, cfg.ROBOT_WIDTH,
        WORKER_RADIUS, MIN_MARGIN, PATH_ALLOWANCE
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
        for k in range(8, 14):
            t = k*DT
            r = p.update(worker(.50), t, 1, t, distance=.50,
                         will_enter_20cm=False)
            if k < 13:
                self.assertFalse(r.clear_confirmed)
        self.assertTrue(r.clear_confirmed)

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
        self.p = new_prediction()
        self.c = new_cutin()
        self.position = worker(.20)
        self.target = target_for(self.position)
        self.robot = (.45, self.target[1])

    def decide(self, robot=None, area_clear=True, robot_valid=True,
               position=None, t=0., detected=True):
        # Synthetic fixture produces the upstream distance, not production code.
        p = self.position if position is None else position
        q = self.p.update(
            p, t, 1, t, detected=detected,
            distance=ROAD_SIDE*(LINE_Y-p[1]), will_enter_20cm=False
        )
        return self.c.update(
            q, self.robot if robot is None else robot,
            robot_valid=robot_valid, area_clear=area_clear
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
            .20 - depth - half - WORKER_RADIUS + 1e-9, margin
        )

    def test_target_no_space(self):
        self.assertIsNone(target_for(worker(.15)))
        r = self.decide(position=worker(.15))
        self.assertEqual(r.mode, "STOP")
        self.assertEqual(r.reason, "insufficient_guard_space")
        self.assertEqual(r.cmd, ZERO)
        self.assertTrue(r.alarm)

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

    def test_lateral_pwm_no_rotation(self):
        # Longitudinal-first path would intersect the worker.
        r = self.decide(robot=(.45, .15))
        self.assertEqual(r.mode, "CUT_IN")
        self.assertEqual(r.cmd, (0, 10, 0))
        self.assertAlmostEqual(r.nominal_speed, .130)
        self.assertLessEqual(max(map(abs, r.cmd)), cfg.MOTOR_COMMAND_LIMIT)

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
        self.assertEqual(path.name, "calib_pan90_tilt10.npz")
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
