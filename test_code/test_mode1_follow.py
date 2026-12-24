import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 레포 최상위 (F5로 실행해도 auto를 찾게)
from auto.avoidance_rear.mode1_follow import Config, Mode1Controller


def frame(t=0., x=.5, y=0., **changes):
    return dict(t=t, robot=dict(ok=True, y=0., lane_width=1., psi_deg=0.),
                primary=dict(dict(id=3, src="meas", x=x, y=y, vx=0., vy=0.), **changes))


class Mode1Tests(unittest.TestCase):
    def setUp(self):
        self.control = Mode1Controller()

    def tick(self, t, y, **events):
        result = self.control.update(frame(t, y=y), now=t, **events)
        if result.state != "FOLLOW":
            self.assertEqual((result.vx, result.vy), (0, 0))
        return result

    def test_qa_example(self):
        data = frame(.467, 1.363, .173, vx=-.459, vy=.147)
        data["robot"].update(y=-.098, lane_width=.583, psi_deg=1.936)
        self.assertTrue(self.control.update(data, now=.47).cutin_request)

    def test_diagonal_limit(self):
        r = self.control.update(frame(x=.9, y=-.1), now=0)
        self.assertAlmostEqual(math.hypot(r.vx, r.vy), .4)
        self.assertAlmostEqual(r.vx / r.vy, -4)

    def test_heading(self):
        d = frame(x=.6)
        d["robot"]["psi_deg"] = 10
        r = self.control.update(d, now=0)
        self.assertAlmostEqual(r.vy, -.16 * math.sin(math.radians(10)))

    def test_no_reverse(self):
        self.assertEqual(self.control.update(frame(x=.2), now=0).vx, 0)

    def test_filter_warmup_and_eta(self):
        for i in [0, 0, 0, 1, 2, 3, 4]:
            t = i * .04
            r = self.control.update(frame(t, .6, 0, vx=-.2, vy=.1), now=t)
            if i < 4:
                self.assertAlmostEqual(r.vx, .16)
                self.assertIsNone(r.entry_eta)
        self.assertAlmostEqual(r.vx, .10)
        self.assertAlmostEqual(r.vy, .10)
        self.assertAlmostEqual(r.entry_eta, 3.)

    def test_boundary_and_handshake(self):
        self.assertEqual(self.tick(0, .299).state, "FOLLOW")
        r = self.tick(.05, .30)
        self.assertTrue(r.cutin_request)
        self.assertEqual(r.request_id, 1)
        self.assertTrue(self.tick(.1, .2, done_id=1).cutin_request)
        self.assertEqual(self.tick(.15, .29, ack_id=1).state, "CUT_IN")
        self.assertEqual(self.tick(.2, .29, done_id=1).state, "STOP")
        self.assertEqual(self.tick(.25, .25).state, "FOLLOW")
        self.assertEqual(self.tick(.3, .6).request_id, 2)
        self.assertTrue(self.tick(.35, .2, ack_id=1, done_id=1).cutin_request)

    def test_missing_during_handover(self):
        self.tick(0, .31)
        self.assertEqual(self.control.update(None, now=.1).state, "STOP")
        self.assertEqual(self.tick(.2, .1).request_id, 1)

    def test_bad_inputs(self):
        self.tick(0, 0)
        for data in [None, {}, frame(x=-1), frame(y=float("nan")), frame(src="pred"),
                     frame(id=4), frame() | {"primary": None}, frame() | {"robot": {"ok": False}}]:
            with self.subTest(data=data):
                r = self.control.update(data, now=.1)
                self.assertEqual((r.state, r.vx, r.vy), ("STOP", 0, 0))

    def test_stale(self):
        self.tick(1, 0)
        for t, now in [(1., 1.4), (.95, 1.), (1.1, 1.)]:
            self.assertEqual(self.control.update(frame(t), now=now).state, "STOP")

    def test_margin(self):
        c = Mode1Controller(Config(warmup=0))
        d = frame(y=.27, vy=.2)
        d["robot"]["y"] = .2
        self.assertAlmostEqual(c.update(d, now=0).vy, 0)

    def test_stationary_worker_convergence(self):
        x, y_robot = 1.4, -.1
        for i in range(160):
            t = i * .05
            d = frame(t, x, .1)
            d["robot"]["y"] = y_robot
            r = self.control.update(d, now=t)
            x -= r.vx * .05
            y_robot += r.vy * .05
        self.assertAlmostEqual(x, .5, places=3)
        self.assertAlmostEqual(y_robot, .1, places=3)


if __name__ == "__main__":
    unittest.main()
