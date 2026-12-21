import unittest
import math
if __package__:
    from .prediction_side import PredictionSide
    from .target_position import calculate_target
    from .cutin_side import CutinSide
else:
    from prediction_side import PredictionSide
    from target_position import calculate_target
    from cutin_side import CutinSide

class TestPrediction(unittest.TestCase):
    def feed(self, pos_func, count=31):
        p = PredictionSide()
        for k in range(count):
            t = k/10
            r = p.update(pos_func(t),t,1,t)
        return p,r
    def test_stationary(self):
        _,r = self.feed(lambda t:(0,.5))
        self.assertTrue(r.valid)
        self.assertEqual(r.risk_level,"NORMAL")
        self.assertTrue(math.isinf(r.tlc))
        self.assertTrue(r.clear_confirmed)
    def test_parallel(self):
        _,r = self.feed(lambda t:(t,.5))
        self.assertEqual(r.risk_level,"NORMAL")
        self.assertAlmostEqual(r.closing_speed,0,places=4)
    def test_approach(self):
        _,r = self.feed(lambda t:(0,.4+.4*t))
        self.assertTrue(r.valid)
        self.assertEqual(r.risk_level,"WARNING" if r.tlc>1 else "DANGER")
        self.assertTrue(r.cutin_request)
        self.assertAlmostEqual(r.closing_speed,.4,places=2)
    def test_crossing(self):
        _,r = self.feed(lambda t:(0,1.4+.4*t))
        self.assertEqual(r.risk_level,"DANGER")
        self.assertEqual(r.tlc,0)
    def test_retreat_near(self):
        _,r = self.feed(lambda t:(0,2.1-.1*t))
        self.assertFalse(r.clear_confirmed)
    def test_retreat_safe(self):
        _,r = self.feed(lambda t:(0,2.5-.5*t),51)
        self.assertTrue(r.clear_confirmed)
        self.assertFalse(r.cutin_request)
    def test_missing_stale(self):
        p,_ = self.feed(lambda t:(0,1.))
        for input_pos,t,now in [(None,3.1,3.1),((0,1),3.1,4.)]:
            r=p.update(input_pos,t,1,now)
            self.assertFalse(r.valid)
            self.assertTrue(r.stop_request)
            self.assertFalse(r.clear_confirmed)
    def test_timestamp_and_id(self):
        p,_ = self.feed(lambda t:(0,1.))
        self.assertFalse(p.update((0,1),3.,1,3.).valid)
        p,_=self.feed(lambda t:(0,1.))
        self.assertFalse(p.update((0,1),3.1,2,3.1).valid)
    def test_warmup_in_danger(self):
        r=PredictionSide().update((0,2.5),0.,1,0.)
        self.assertEqual(r.risk_level,"DANGER")
        self.assertTrue(r.stop_request)
        self.assertFalse(r.cutin_request)
    def test_outlier(self):
        p,_=self.feed(lambda t:(0,1.))
        r=p.update((10,10),3.1,1,3.1)
        self.assertFalse(r.valid)
        self.assertTrue(r.stop_request)
    def test_target_candidate(self):
        _, r = self.feed(lambda t:(.1*t, .4+.4*t))
        self.assertTrue(r.cutin_request)
        self.assertEqual(r.mode_request, "CUT_IN")
        self.assertAlmostEqual(r.target_position[1], 2.65)
        self.assertAlmostEqual(r.target_position[0], .3+.15*(r.predicted_pos[0]-.3))
    def test_normal_has_no_target(self):
        _, r = self.feed(lambda t:(0,.5))
        self.assertIsNone(r.target_position)
        self.assertEqual(r.mode_request, "RELEASE_ALLOWED")
    def test_detection_lost_has_no_target(self):
        p,_ = self.feed(lambda t:(.1*t, .4+.4*t))
        r = p.update((.31,1.64),3.1,1,3.1,detected=False)
        self.assertTrue(r.stop_request)
        self.assertEqual(r.mode_request, "STOP")
        self.assertIsNone(r.target_position)

    def test_shared_target(self):
        x, y = calculate_target((1, 1.8), (1.2, 2.3))
        self.assertAlmostEqual(x, 1.03)
        self.assertAlmostEqual(y, 2.65)

    def test_cutin_stop_on_detection_loss(self):
        c = CutinSide().update(None, (2, 1.7), None, None,
                              False, False, True)
        self.assertEqual(c.mode, 4)
        self.assertTrue(c.alarm)
        self.assertTrue((c.cmd == 0).all())

if __name__=='__main__': unittest.main()
