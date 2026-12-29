# 막던 작업자가 카메라에서 사라지면 오른쪽 초음파에 잡힐 때까지 전진하는 기능 테스트 (모터 안 움직임)
# 실행: auto/avoidance_side 폴더에서 python test_guard_beside.py
import unittest
from unittest.mock import patch

import config as cfg
from guard import SideGuard

VERIFIED = dict(HARDWARE_CONTROL_ENABLED=True, COORDINATE_FRAME_VERIFIED=True, COORDINATE_ORIGIN_VERIFIED=True, ROAD_SIDE=1,
                ROAD_LINE=cfg.LEFT_TAPE_OUTER_Y, WORKER_RADIUS=.04, MIN_MARGIN=.01, PATH_ALLOWANCE=0., STOP_DELAY=0., STOP_DISTANCE=0.)
DT, NEAR = .08, .35      # 화면 간격 [s], 전방 카메라가 보는 가장 가까운 거리 [m]


def drive(worker_d, sonar=.20, slide=0., gone_at=None, seconds=26, push=None, near=NEAR):
    """작업자가 차선에서 worker_d 떨어져 1.2 m 앞에 서 있음. sonar = 옆에 왔을 때 초음파 값 (None = 못 잼), slide = 옆걸음을 멈춘 뒤 미끄러지는 거리.
    push = (시간, 거리): 그때 로봇이 옆으로 밀림 (왼쪽 +). gone_at = HOLD가 된 뒤 작업자가 떠나는 시간. 돌려줌: [(상태, 이유)], 모터값들, 로봇 (x, y)."""
    now, x, y, left, held = [100.], 0., -.10, 0., None
    states, motors = [], []
    with patch.multiple(cfg, **VERIFIED), patch("guard.time.monotonic", side_effect=lambda: now[0]):
        guard = SideGuard()
        while now[0] < 100 + seconds:
            ahead = 1.2 - x - cfg.ROBOT_HALF_LENGTH
            workers = [dict(id=1, x=ahead, y=cfg.LEFT_TAPE_OUTER_Y - worker_d, vy=0., src="meas", in_lane=True)] if ahead > near else []
            gone = held is not None and gone_at is not None and now[0] - held > gone_at
            side = sonar if abs(1.2 - x) < .05 and not gone else None
            out = guard.step(dict(t=now[0], robot=dict(ok=True, y=y, psi_deg=0.), workers=workers), None, 1, side)
            if guard.mode == "HOLD" and held is None:
                held = now[0]
            if not states or states[-1] != (guard.mode, guard.why):
                states.append((guard.mode, guard.why))
            values, (vx, vy) = out if out else ([0]*4, (0., 0.))
            motors.append(tuple(values))
            if vy:
                left = slide*(1 if vy > 0 else -1)
            else:
                step = max(-.012, min(.012, left))
                y, left = y + step, left - step
            x, y = x + vx*DT, y + vy*DT
            now[0] += DT
            if push and now[0] - DT < 100 + push[0] <= now[0]:
                y += push[1]
    return states, motors, (x, y)


class TestBeside(unittest.TestCase):
    def test_advances_until_right_sensor_then_holds(self):
        for slide in (0., .03):
            for d in (.27, .30):
                with self.subTest(slide=slide, d=d):
                    states, _, (x, y) = drive(d, slide=slide)
                    self.assertIn(("CUT_IN", "advance_until_right_sensor"), states)
                    self.assertEqual(states[-1], ("HOLD", "worker_beside"))
                    self.assertLess(abs(x - 1.2), .06)
                    self.assertLess(y + cfg.ROBOT_HALF_WIDTH, cfg.LEFT_TAPE_OUTER_Y)                       # 몸이 차선 안
                    self.assertGreater(y - cfg.ROBOT_HALF_WIDTH - .04, cfg.LEFT_TAPE_OUTER_Y - d)         # 작업자와 안 닿음

    def test_advances_even_if_lost_far_away(self):
        for near in (.5, .7, .9):                        # 작업자가 이 거리에서 카메라에서 사라짐
            with self.subTest(near=near):
                states, _, (x, _) = drive(.27, near=near)
                self.assertEqual(states[-1], ("HOLD", "worker_beside"))
                self.assertLess(abs(x - 1.2), .06)

    def test_releases_when_worker_leaves_sensor(self):
        states, _, _ = drive(.27, gone_at=2.)
        self.assertIn(("HOLD", "worker_beside"), states)
        self.assertEqual(states[-1], ("NORMAL", ""))

    def test_goes_along_line_when_no_room_beside_worker(self):
        for slide in (0., .03):
            for d in (.01, .05, .10, .15, .20, .23, .25):
                with self.subTest(slide=slide, d=d):
                    states, _, (x, y) = drive(d, slide=slide)
                    self.assertEqual(states[-1], ("HOLD", "worker_beside"))
                    self.assertLess(abs(x - 1.2), .06)
                    self.assertLess(y + cfg.ROBOT_HALF_WIDTH, cfg.LEFT_TAPE_OUTER_Y)      # 몸이 차선 안

    def test_stays_behind_worker_on_line(self):
        for d in (0., -.02):
            with self.subTest(d=d):
                states, _, (x, _) = drive(d)
                self.assertNotIn("advance_until_right_sensor", [why for _, why in states])
                self.assertEqual(states[-1][0], "STOP")
                self.assertLess(x + cfg.ROBOT_HALF_LENGTH + .04, 1.2)

    def test_stops_after_passing_without_echo(self):
        states, _, (x, _) = drive(.27, sonar=None)
        self.assertIn(("STOP", "worker_not_beside"), states)
        self.assertLess(x, 1.2 + cfg.GUARD_BLIND_PASS + .05)

    def test_sideways_push_does_not_stop(self):
        for d in (.20, .28):                             # 차선에 붙는 경우, 작업자 옆에 틈이 있는 경우
            for at in (.5, 2.5, 3.5):                    # 옆걸음 중, 전진 중
                for dy in (-.05, -.02, .02):
                    with self.subTest(d=d, at=at, dy=dy):
                        states, _, _ = drive(d, push=(at, dy))
                        self.assertNotIn("lateral_drift_stop", [why for _, why in states])
                        self.assertEqual(states[-1], ("HOLD", "worker_beside"))

    def test_sideways_wheel_order(self):
        _, motors, _ = drive(.27)
        self.assertIn((-20, 20, 20, -20), motors)        # 좌전, 좌후, 우전, 우후: 왼쪽 옆걸음


if __name__ == "__main__":
    unittest.main()
