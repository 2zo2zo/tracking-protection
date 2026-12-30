# 막기 테스트: 옆걸음 없이 처음 있던 줄로 직진해서, 오른쪽 초음파에 작업자가 잡히면 멈추는지 (모터 안 움직임)
# 실행: auto/avoidance_side 폴더에서 python test_guard_beside.py
import math
import unittest
from unittest.mock import patch

import config as cfg
from guard import SideGuard

VERIFIED = dict(HARDWARE_CONTROL_ENABLED=True, COORDINATE_FRAME_VERIFIED=True, COORDINATE_ORIGIN_VERIFIED=True, ROAD_SIDE=1,
                ROAD_LINE=cfg.LEFT_TAPE_OUTER_Y, WORKER_RADIUS=.04, MIN_MARGIN=.01, PATH_ALLOWANCE=0., STOP_DELAY=0., STOP_DISTANCE=0.,
                REAR_CALIBRATION_USES_ROTATED_IMAGE=True, REAR_COORDINATE_FRAME_VERIFIED=True)
LINE = cfg.LEFT_TAPE_OUTER_Y
DT = .08         # 화면 간격 [s]
WX = 1.2         # 가는 방향으로 작업자까지의 처음 거리 (로봇 중심에서) [m]
HELD = ("HOLD", "worker_beside")


def drive(worker_d, y0=LINE - .10, sonar=.20, near=.35, seconds=12, gone_at=None, push=None, turn=None, drift=0., delay=0,
          no_lane=None, new_id=False, unseen=None, other=None, log=None, direction=1, both=False):
    """작업자가 차선에서 worker_d 떨어져 서 있음. 돌려줌: [(상태, 이유)], 모터값들, 로봇 (x, y). 거리는 m, 시간은 s, 왼쪽이 +.
    y0 = 처음 로봇 위치, sonar = 옆에 왔을 때 초음파 값 (None = 못 잼), near = 카메라가 보는 가장 가까운 거리.
    gone_at = HOLD가 된 뒤 작업자가 떠나는 시간, push = (시간, 옆으로 밀리는 거리), turn = (시간, 틀어지는 각도 [도]).
    drift = 앞으로 1 m 갈 때 옆으로 밀리는 거리, delay = 카메라 결과가 늦는 화면 수.
    no_lane = (시작, 끝): 그동안 테이프가 안 보임, new_id = 그 뒤 작업자 번호가 바뀜, unseen = (시작, 끝): 그동안 작업자만 안 보임.
    other = (x, y): 막는 작업자에서 이만큼 떨어진 다른 사람, log = [(시간, y, 각도)]를 담을 리스트.
    direction = -1이면 후진 (돌려주는 모터값과 x는 가는 방향이 +), both = 반대쪽 카메라도 켜짐 (no_lane 동안에도 차선을 봄)."""
    now, x, y, psi, held = [100.], 0., y0, 0., None
    states, motors, past = [], [], []
    with patch.multiple(cfg, **VERIFIED), patch("guard.time.monotonic", side_effect=lambda: now[0]):
        guard = SideGuard()
        while now[0] < 100 + seconds:
            t = now[0] - 100
            ahead = WX - direction*x - (cfg.ROBOT_HALF_LENGTH if direction == 1 else -cfg.REAR_CAMERA_OFFSET_X)
            people = [(2 if new_id and t >= no_lane[1] else 1, ahead, LINE - worker_d)]
            if other:
                people.append((9, ahead + other[0], LINE - worker_d + other[1]))
            lane = no_lane is None or not no_lane[0] <= t < no_lane[1]
            seen = lane and not (unseen and unseen[0] <= t < unseen[1])
            workers = [dict(id=i, x=px, y=direction*py, vy=0., src="meas", in_lane=True) for i, px, py in people if px > near] if seen else []
            past.append((y, psi))
            sy, spsi = past[max(0, len(past) - 1 - delay)]
            gone = held is not None and gone_at is not None and now[0] - held > gone_at
            view = dict(t=now[0], robot=dict(ok=lane, y=direction*sy if lane else None, psi_deg=math.degrees(spsi)), workers=workers)
            back = dict(t=now[0], robot=dict(ok=True, y=-direction*sy, psi_deg=math.degrees(spsi)), workers=[]) if both else None
            out = guard.step(*((view, back) if direction == 1 else (back, view)), direction,
                             sonar if abs(WX - direction*x) < .05 and not gone else None)
            values, (vx, vy) = out if out else ([0]*4, (0., 0.))
            assert lane or guard.mode == "CUT_IN" or values == [0]*4      # 테이프가 안 보이면 막으러 가는 중에만 움직임
            if guard.mode == "HOLD" and held is None:
                held = now[0]
            if not states or states[-1] != (guard.mode, guard.why):
                states.append((guard.mode, guard.why))
            motors.append(tuple(direction*v for v in values))
            x, y = x + vx*DT, y + (vy + vx*(math.sin(psi) + drift))*DT
            if vx:                                       # 회전: 모터값 10이 1.47 rad/s (config.py의 실측값)
                psi += .147*(values[2] + values[3] - values[0] - values[1])/4*DT
            if log is not None:
                log.append((t, y, math.degrees(psi)))
            now[0] += DT
            if turn and t < turn[0] <= t + DT:
                psi += math.radians(turn[1])
            if push and t < push[0] <= t + DT:
                y += push[1]
    return states, motors, (direction*x, y)


class TestBeside(unittest.TestCase):
    def check_beside(self, states, motors, pos):
        """멈추지 않고, 옆걸음도 없이 작업자 옆까지 가서 막음."""
        self.assertEqual(states[-1], HELD)
        self.assertNotIn("STOP", [mode for mode, why in states if why != "no_lane"])
        self.assertFalse([m for m in motors if min(m) < 0])
        self.assertLessEqual(max(map(max, motors)), cfg.MOTOR_COMMAND_LIMIT)
        self.assertLess(abs(pos[0] - WX), .06)

    def test_goes_straight_from_any_place(self):
        for y0 in (LINE - .08, LINE - .10, LINE - .18, 0., -.10):      # 테이프 옆 ~ 가운데 오른쪽
            for d in (.01, .10, .20, .30):
                with self.subTest(y0=y0, d=d):
                    states, motors, pos = drive(d, y0=y0)
                    self.check_beside(states, motors, pos)
                    self.assertIn(("CUT_IN", "advance_until_right_sensor"), states)
                    self.assertAlmostEqual(pos[1], y0, delta=.005)      # 처음 있던 줄 그대로

    def test_advances_even_if_lost_far_away(self):
        for near in (.5, .7, .9):
            with self.subTest(near=near):
                self.check_beside(*drive(.27, near=near))

    def test_keeps_line_when_pushed_or_turned(self):
        for kw in (dict(push=(.5, -.05)), dict(push=(2.5, -.05)), dict(push=(3.5, .02)), dict(turn=(.5, -5)), dict(turn=(2.5, 5)),
                   dict(drift=-.05), dict(drift=.05), dict(drift=-.1), dict(drift=-.1, turn=(1., -3))):
            with self.subTest(**kw):
                states, motors, pos = drive(.28, delay=2, **kw)
                self.check_beside(states, motors, pos)
                self.assertAlmostEqual(pos[1], LINE - .10, delta=.04)

    def test_continues_when_tape_is_seen_again(self):
        for start in (.5, 2.5, 3.5):                     # 직진 중, 작업자가 안 보인 뒤 직진 중
            for last in (.1, 2.):
                for new_id in (False, True):
                    with self.subTest(start=start, last=last, new_id=new_id):
                        states, motors, pos = drive(.2, no_lane=(start, start + last), new_id=new_id)
                        self.assertNotIn(("STOP", "no_lane"), states)      # 막으러 가는 중에는 가던 대로 직진
                        self.check_beside(states, motors, pos)

    def test_uses_other_camera_when_tape_is_lost(self):
        """가는 쪽 카메라가 차선을 놓친 동안 옆으로 밀려도, 반대쪽 카메라의 차선으로 처음 줄에 돌아옴."""
        for direction in (1, -1):
            for push in (-.05, .03):
                with self.subTest(direction=direction, push=push):
                    states, motors, pos = drive(.28, direction=direction, both=True, no_lane=(1., 99.), push=(1.2, push))
                    self.check_beside(states, motors, pos)
                    self.assertAlmostEqual(pos[1], LINE - .10, delta=.015)

    def test_new_frame_from_other_camera_only(self):
        """반대쪽 카메라만 새 화면이어도 멈추지 않고 직전 판단을 유지."""
        with patch.multiple(cfg, **VERIFIED), patch("guard.time.monotonic", return_value=100.):
            for direction in (1, -1):
                for d, mode in ((.45, "NORMAL"), (.2, "CUT_IN")):
                    with self.subTest(direction=direction, d=d):
                        guard = SideGuard()
                        view = dict(t=99.9, robot=dict(ok=True, y=direction*.1, psi_deg=0.),
                                    workers=[dict(id=1, x=1., y=direction*(LINE - d), vy=0., src="meas", in_lane=True)])
                        outs = []
                        for t in (99.90, 99.95, 100.):
                            back = dict(t=t, robot=dict(ok=True, y=-direction*.1, psi_deg=0.), workers=[])
                            outs.append(guard.step(*((view, back) if direction == 1 else (back, view)), direction, None))
                            self.assertEqual(guard.mode, mode)
                        self.assertEqual(outs, outs[:1]*3)

    def test_guards_in_reverse(self):
        """후진도 전진과 똑같이 막음."""
        for kw in (dict(), dict(near=.7), dict(y0=0.), dict(push=(1.5, -.05)), dict(turn=(1.5, 5)), dict(turn=(1.5, -5)),
                   dict(no_lane=(2., 4.)), dict(unseen=(1.5, 2.2))):
            with self.subTest(**kw):
                states, motors, pos = drive(.28, direction=-1, **kw)
                self.check_beside(states, motors, pos)
                self.assertAlmostEqual(pos[1], kw.get("y0", LINE - .10), delta=.04)
        self.assertEqual(drive(.28, direction=-1, gone_at=2.)[0][-1], ("NORMAL", ""))
        self.assertIn(("STOP", "worker_not_beside"), drive(.28, direction=-1, sonar=None)[0])

    def test_continues_when_worker_is_seen_again(self):
        for last in (.1, .4, .7, 1.2):
            with self.subTest(last=last):
                self.check_beside(*drive(.2, unseen=(1.5, 1.5 + last)))

    def test_other_people_do_not_stop_guarding(self):
        for other in ((.15, 0.), (.03, 0.), (-.3, -.05), (.4, -.1), (0., -.2)):      # 뒤, 겹쳐 잡힘, 앞, 멀리, 옆
            with self.subTest(other=other):
                self.check_beside(*drive(.2, other=other))

    def test_people_away_from_lane_do_not_stop(self):
        with patch.multiple(cfg, **VERIFIED), patch("guard.time.monotonic", return_value=100.):
            for people in ([(.55, .37), (1.44, .78)], [(.53, .39)], [(.4, .55)], [(.4, .40), (.4, .45), (.6, .5)]):      # (앞, 차선에서)
                guard = SideGuard()
                workers = [dict(id=i, x=x, y=LINE - d, vy=0., src="meas", in_lane=True) for i, (x, d) in enumerate(people)]
                self.assertIsNone(guard.step(dict(t=100., robot=dict(ok=True, y=-.05, psi_deg=0.), workers=workers), None, 1, 1.8))
                self.assertEqual(guard.mode, "NORMAL")

    def test_releases_when_worker_leaves_sensor(self):
        states, _, _ = drive(.27, gone_at=2.)
        self.assertIn(HELD, states)
        self.assertEqual(states[-1], ("NORMAL", ""))

    def test_stops_when_worker_reaches_line(self):
        for d in (0., -.02):
            with self.subTest(d=d):
                states, motors, _ = drive(d)
                self.assertEqual({mode for mode, _ in states}, {"STOP"})
                self.assertEqual(set(motors), {(0, 0, 0, 0)})

    def test_stops_after_passing_without_echo(self):
        states, _, (x, _) = drive(.27, sonar=None)
        self.assertIn(("STOP", "worker_not_beside"), states)
        self.assertLess(x, WX + cfg.GUARD_BLIND_PASS + .05)


if __name__ == "__main__":
    unittest.main()
