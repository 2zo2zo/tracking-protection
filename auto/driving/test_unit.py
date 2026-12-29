# 김주형 : 라인 추적·라바콘 회피 로직 단위 테스트 (PC용, 카메라·모터 없음)

# test_unit.py — driving.py 에 가짜 입력을 한 프레임씩 넣고, 상태와 명령이 맞는지 하나씩 확인한다.
#   입력값은 driving.py 의 상수를 기준으로 정하므로, 실차에서 상수를 조정해도 그대로 쓸 수 있다.
#   여러 동작이 이어지는 시험은 fake_input.py, sim_robot.py, sim_cone.py
#
# 실행:  python3 auto/driving/test_unit.py -v                      → 전부
#        python3 auto/driving/test_unit.py -v Cone                 → 한 묶음만 (Drive, End, Lost, Guard, Cone, Pwm, Camera)

import math
import unittest

import driving
from driving import DriveCommand, LineTracker, from_rear, to_pwm

DT = 0.05
W = 0.58                             # 차선 폭 [m]
HOME = W / 2 - driving.D0            # 왼쪽 라인에서 D0 떨어진 위치 y [m]
STOP = DriveCommand()
RADPS = driving.PWM_PER_RADPS         # driving.py 에 적힌 값 (Pwm 시험이 가짜 값으로 바꾸기 전)
LOST = {"ok": False, "y": None, "psi_deg": None}


def see(y=HOME, psi=0.0, cone=None, x_far=1.8, mode="both"):
    """차선이 보이는 카메라 입력. cone = (거리, 옆 거리)"""
    return {"ok": True, "y": y, "psi_deg": psi, "lane_width": W, "lane_mode": mode, "x_far": x_far,
            "cone": cone and {"dist": cone[0], "dy": cone[1]}}


def feed(t, robot, n=1, **kw):
    """같은 입력을 n 프레임 넣고 마지막 (명령, 상태)를 돌려줌. 진행 방향 카메라에만 넣음"""
    for _ in range(n):
        out = t.update(robot if t.direction > 0 else None, robot if t.direction < 0 else None, dt=DT, **kw)
    return out


class Case(unittest.TestCase):
    def setUp(self):
        self.t = LineTracker()

    def shortDescription(self):
        return self._testMethodDoc

    def check(self, out, state, vx=0, vy=0, wz=0):
        """상태와 명령의 부호(-1, 0, +1) 확인"""
        cmd, st = out
        sign = lambda v: (v > 1e-9) - (v < -1e-9)
        self.assertEqual((st.state, sign(cmd.vx), sign(cmd.vy), sign(cmd.wz)), (state, vx, vy, wz), cmd)


class Drive(Case):
    def test_01(self):
        """제자리·정면이면 똑바로 전진하고 정한 속도까지 올라감"""
        self.check(feed(self.t, see(), 20), "DRIVE", vx=+1)
        self.assertAlmostEqual(self.t._prev.vx, driving.SPEED)

    def test_02(self):
        """라인에 너무 가까우면 전진을 멈추고 오른쪽으로"""
        self.check(feed(self.t, see(HOME + driving.A_D + 0.03)), "ALIGN_LAT", vy=-1)

    def test_03(self):
        """라인에서 너무 멀면 전진을 멈추고 왼쪽으로"""
        self.check(feed(self.t, see(HOME - driving.A_D - 0.03)), "ALIGN_LAT", vy=+1)

    def test_04(self):
        """왼쪽으로 틀어지면 제자리에서 오른쪽(시계)으로 돌고, 반대도 같음"""
        self.check(feed(self.t, see(psi=+8)), "ALIGN_YAW", wz=-1)
        self.check(feed(LineTracker(), see(psi=-8)), "ALIGN_YAW", wz=+1)

    def test_05(self):
        """거리와 각도가 둘 다 틀리면 각도를 먼저 맞추고 거리를 맞춤"""
        far = HOME - driving.A_D - 0.02
        self.check(feed(self.t, see(far, psi=8)), "ALIGN_YAW", wz=-1)
        self.assertEqual(feed(self.t, see(far, psi=0))[1].state, "ALIGN_LAT")

    def test_06(self):
        """작은 오차는 멈추지 않고 달리면서 고침 (몸도 그쪽으로 조금 틂)"""
        self.check(feed(self.t, see(HOME - driving.A_D / 2)), "DRIVE", vx=+1, vy=+1, wz=+1)

    def test_07(self):
        """거리 보정은 시작 기준보다 더 가까이 맞아야 끝남 (경계에서 떨지 않음)"""
        feed(self.t, see(HOME - driving.A_D - 0.01))
        between = (driving.A_D + driving.B_D) / 2
        self.assertEqual(feed(self.t, see(HOME - between))[1].state, "ALIGN_LAT")
        self.assertEqual(feed(self.t, see(HOME - driving.B_D / 2))[1].state, "DRIVE")

    def test_08(self):
        """속도는 한 프레임에 정한 만큼만 바뀜 (프레임이 1초 밀려도)"""
        self.assertAlmostEqual(feed(self.t, see())[0].vx, min(driving.SPEED, driving.ACC_MAX * DT))
        cmd, _ = LineTracker().update(see(HOME - 0.1), dt=1.0)
        self.assertLessEqual(abs(cmd.vy), driving.ACC_MAX * 0.1 + 1e-9)

    def test_09(self):
        """오른쪽 라인을 따라갈 때는 반대쪽 위치를 유지"""
        self.check(feed(LineTracker(follow_side=-1), see(-HOME)), "DRIVE", vx=+1)


class End(Case):
    def test_01(self):
        """차선 끝이 정한 프레임 수만큼 이어지면 후진으로 바뀜"""
        near = see(x_far=driving.END_STOP - 0.01)
        self.assertEqual(feed(self.t, near, driving.END_FRAMES - 1)[1].direction, +1)
        self.assertEqual(feed(self.t, near)[1].direction, -1)

    def test_02(self):
        """중간에 한 번이라도 멀리 보이면 다시 처음부터 셈"""
        near = see(x_far=driving.END_STOP - 0.01)
        feed(self.t, near, driving.END_FRAMES - 1)
        feed(self.t, see())
        self.assertEqual(feed(self.t, near, driving.END_FRAMES - 1)[1].direction, +1)

    def test_03(self):
        """x_far 를 받지 못하면 방향을 바꾸지 않음"""
        self.assertEqual(feed(self.t, see(x_far=None), 50)[1].direction, +1)

    def test_04(self):
        """후진 중에는 후방 카메라만 쓰고 좌우를 뒤집어 계산"""
        self.t.direction = -1
        self.check(self.t.update(None, see(-HOME), dt=DT), "DRIVE", vx=-1)
        t = LineTracker()
        t.direction = -1                     # 후방 화면에서 y 가 -HOME 보다 작음 = 로봇은 라인에 너무 가까움
        self.check(t.update(None, see(-HOME - driving.A_D - 0.03), dt=DT), "ALIGN_LAT", vy=-1)

    def approach(self):
        """차선 끝이 가까운 것을 본 상태까지 전진"""
        feed(self.t, see(), 20)
        feed(self.t, see(x_far=0.70), driving.END_FRAMES)
        self.assertEqual(self.t.direction, +1)

    def go_blind(self, front, rear, n=400):
        """전방이 라인을 놓친 채로 방향이 바뀔 때까지 간 거리 [m]"""
        gone = 0.0
        for _ in range(n):
            cmd, st = self.t.update(front, rear, dt=DT)
            if st.direction < 0:
                return gone
            gone += cmd.vx * DT
        self.fail("방향이 바뀌지 않음")

    def test_05(self):
        """전방이 라인을 놓쳐도 후방 카메라로 맞추며, 끝에서 END_STOP 남은 곳까지 간 뒤 방향을 바꿈"""
        self.approach()
        self.t._scale = 1.0                                              # 명령한 만큼 가는 로봇
        self.assertAlmostEqual(self.go_blind(LOST, see(-HOME)), 0.70 - driving.END_STOP - driving.SPEED * driving.CAM_DELAY, delta=0.02)   # 화면이 늦는 만큼 더 간 것으로 봄

    def test_06(self):
        """후방 카메라로 맞출 때도 좌우가 맞음 (라인에 너무 가까우면 오른쪽으로)"""
        self.approach()
        cmd, st = self.t.update(LOST, see(-HOME - driving.A_D - 0.01), dt=DT)
        self.assertEqual(st.state, "ALIGN_LAT")
        self.assertLess(cmd.vy, 0)

    def test_07(self):
        """끝 가까이에서 두 카메라 모두 라인을 놓치면 더 가지 않고 방향을 바꿈"""
        self.approach()
        self.assertLess(self.go_blind(LOST, None), driving.SPEED * (driving.LOST_SEC + 2 * DT))

    def test_08(self):
        """끝이 가깝지 않을 때 전방이 놓치면, 후방에 보여도 정지"""
        feed(self.t, see(), 20)
        for _ in range(10):
            cmd, st = self.t.update(LOST, see(-HOME), dt=DT)
        self.assertEqual((cmd, st.state, st.direction), (STOP, "HOLD", +1))

    def test_09(self):
        """잠깐 가려 짧게 보였던 것이면, 다시 길게 보일 때 끝까지 남은 거리를 잊음"""
        self.approach()
        feed(self.t, see(), driving.END_FRAMES)
        self.assertEqual(feed(self.t, see(), 200)[1].direction, +1)

    def test_11(self):
        """명령보다 1.3배 빠르게 가는 로봇도, 라인이 줄어드는 속도로 배워서 같은 곳에서 돎"""
        x = 1.6                                                          # 차선 끝까지 실제로 남은 거리
        while self.t.direction > 0:
            cmd, _ = self.t.update(see(x_far=x) if x > 0.65 else LOST, see(-HOME), dt=DT)
            x -= 1.3 * cmd.vx * DT
            self.assertGreater(x, 0)
        self.assertAlmostEqual(x, driving.END_STOP, delta=0.03)

    def test_10(self):
        """반대쪽 카메라로 맞추는 동안에도 라바콘은 진행 방향 것만 보고 피함"""
        self.approach()
        cone = {"dist": driving.AVOID_DIST - 0.02, "dy": 0.0}
        self.assertEqual(self.t.update(LOST, {**see(-HOME), "cone": cone}, dt=DT)[1].state, "DRIVE")
        self.assertEqual(self.t.update({**LOST, "cone": cone}, see(-HOME), dt=DT)[1].state, "AVOID")


class Lost(Case):
    def test_01(self):
        """잠깐 놓치면 직전 명령을 유지"""
        before, _ = feed(self.t, see(), 20)
        cmd, st = feed(self.t, LOST)
        self.assertEqual((cmd, st.state, st.lane_ok), (before, "DRIVE", False))

    def test_02(self):
        """오래 놓치면 바로 정지, 다시 보이면 다시 주행"""
        feed(self.t, see(), 20)
        cmd, st = feed(self.t, LOST, int(driving.LOST_SEC / DT) + 2)
        self.assertEqual((cmd, st.state), (STOP, "HOLD"))
        self.check(feed(self.t, see()), "DRIVE", vx=+1)

    def test_03(self):
        """처음부터 차선이 없거나 입력이 None 이면 움직이지 않음"""
        for robot in (LOST, None):
            cmd, st = LineTracker().update(robot, dt=DT)
            self.assertEqual((cmd, st.state), (STOP, "HOLD"))

    def test_04(self):
        """각도(psi_deg)가 빠진 입력은 차선을 못 본 것으로 처리"""
        cmd, st = feed(self.t, {**see(), "psi_deg": None})
        self.assertEqual((cmd, st.state), (STOP, "HOLD"))


class Guard(Case):
    def test_01(self):
        """방호가 시작되면 명령을 내지 않음 (None)"""
        feed(self.t, see(), 20)
        cmd, st = feed(self.t, see(), takeover=True)
        self.assertEqual((cmd, st.state), (None, "YIELD"))

    def test_02(self):
        """방호가 끝나면 원래 간격으로 돌아가고, returned 는 한 번만 True"""
        feed(self.t, see(), takeover=True)
        self.check(feed(self.t, see(HOME - 0.1)), "RETURN", vy=+1)
        _, st = feed(self.t, see())
        self.assertEqual((st.state, st.returned), ("DRIVE", True))
        self.assertFalse(feed(self.t, see())[1].returned)

    def test_03(self):
        """takeover 가 켜져 있어도 resume 이 오면 복귀"""
        feed(self.t, see(), takeover=True)
        self.assertEqual(feed(self.t, see(HOME - 0.1), takeover=True, resume=True)[1].state, "RETURN")

    def test_04(self):
        """차선이 안 보이면 방호로 움직인 만큼만 되돌아가고, 그래도 없으면 정지 + 경고"""
        feed(self.t, LOST, 10, takeover=True, guard_cmd=(0.0, 0.2))      # 왼쪽으로 10 cm
        moved = 0.0
        for _ in range(200):
            cmd, st = feed(self.t, LOST)
            moved += cmd.vy * DT
        self.assertAlmostEqual(moved, -0.10, delta=0.01)
        self.assertEqual((cmd, st.state, st.alarm), (STOP, "HOLD", True))
        self.assertFalse(feed(self.t, see())[1].alarm)                   # 다시 보이면 경고 해제

    def test_05(self):
        """라인 하나만 보여 왼쪽·오른쪽을 착각한 값은 바로잡음"""
        feed(self.t, see())
        self.check(feed(self.t, see(HOME - W, mode="right_only")), "DRIVE", vx=+1)


class Memory(Case):
    """LineTracker 가 라바콘 위치를 기억하는 것"""
    def go(self, x, cone, seen=True, steps=1, hide=False):
        """x 에서 출발해 전진. 라바콘 cone 까지의 거리를 계속 고쳐 넣음"""
        for _ in range(steps):
            dist = cone - x - driving.LineTracker.EDGE
            c = (dist, 0.0) if seen and driving.AVOID_DIST < dist < 1.0 else None
            cmd, st = feed(self.t, see(cone=c, x_far=min(1.8, dist + 0.1) if hide and dist > 0 else 1.8))
            x += cmd.vx * DT
        return x, st

    def test_01(self):
        """라바콘이 라인을 가려 짧게 보이는 것을 차선 끝으로 착각하지 않음"""
        x = 0.0
        while x < 0.4:
            x, st = self.go(x, 0.9, hide=True)
            self.assertEqual(st.direction, +1)
        self.assertIsNone(self.t._left)

    def test_02(self):
        """전진하며 본 라바콘을, 후방에서 찾지 못해도 후진할 때 미리 비킴"""
        x = 0.0
        while x < 0.3:
            x, _ = self.go(x, 1.0)
        self.assertEqual(len(self.t._cones), 1)
        self.t._pos, self.t._near, self.t._ahead = 1.6, None, None       # 라바콘을 지나 앞쪽으로 60 cm 더 감
        feed(self.t, see(x_far=driving.END_STOP - 0.01), driving.END_FRAMES)
        self.assertEqual(self.t.direction, -1)
        for _ in range(200):
            cmd, st = feed(self.t, see(-HOME))
            if st.state == "AVOID":
                break
        self.assertEqual(st.state, "AVOID")
        left = self.t._pos - self.t._cones[0][0] - driving.LineTracker.EDGE
        self.assertAlmostEqual(left, driving.AVOID_DIST + driving.BACK_EARLY, delta=0.03)

    def test_03(self):
        """한두 번 잘못 본 라바콘은 기억하지 않음"""
        feed(self.t, see(), 10)
        feed(self.t, see(cone=(0.7, 0.0)), 2)
        self.assertEqual(self.t._cones, [])


class Cone(Case):
    NEAR = driving.AVOID_DIST - 0.05
    ASIDE = HOME - (driving.ROBOT_HALF_W + driving.CONE_HALF + driving.CONE_GAP)      # 정면 라바콘을 비킨 위치 y

    def test_01(self):
        """기준 거리보다 멀면 피하지 않고 계속 주행"""
        self.check(feed(self.t, see(cone=(driving.AVOID_DIST + 0.02, 0.0)), 20), "DRIVE", vx=+1)

    def test_02(self):
        """기준 거리 안이면 전진을 끊고 오른쪽으로 비킴"""
        self.check(feed(self.t, see(cone=(self.NEAR, 0.0))), "AVOID", vy=-1)

    def test_03(self):
        """달리던 중이면 전진 속도를 줄이면서 동시에 비킴"""
        before, _ = feed(self.t, see(), 20)
        cmd, st = feed(self.t, see(cone=(self.NEAR, 0.0)))
        self.assertEqual(st.state, "AVOID")
        self.assertTrue(cmd.vx < before.vx and cmd.vy < 0, cmd)
        self.assertEqual(feed(self.t, see(cone=(self.NEAR, 0.0)), 20)[0].vx, 0)

    def test_04(self):
        """너무 가까워 거리를 몰라도(None) 바로 비킴"""
        self.check(feed(self.t, see(cone=(None, 0.0))), "AVOID", vy=-1)

    def test_05(self):
        """지나갈 길 밖에 있는 라바콘은 무시 (왼쪽, 오른쪽)"""
        off = driving.ROBOT_HALF_W + driving.CONE_HALF + driving.PATH_MARGIN + 0.01
        for dy in (off, -off):
            self.check(feed(LineTracker(), see(cone=(self.NEAR, dy))), "DRIVE", vx=+1)

    def test_06(self):
        """비키는 중에 라바콘이 안 보여도 계속 비킴"""
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        self.check(feed(self.t, see(HOME - 0.05)), "AVOID", vy=-1)

    def test_07(self):
        """충분히 비키면 지나가고(PASS), 다 지나간 뒤에 왼쪽으로 돌아옴"""
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        out = feed(self.t, see(self.ASIDE))
        self.assertEqual(out[1].state, "PASS")
        gone = 0.0
        for _ in range(1000):
            out = feed(self.t, see(self.ASIDE))
            if out[1].state != "PASS":
                break
            self.assertGreater(out[0].vx, 0)
            gone += out[0].vx * DT
        self.assertEqual(out[1].state, "ALIGN_LAT")
        self.assertGreater(out[0].vy, 0)
        # 라바콘까지 거리 + 라바콘 폭 + 로봇 길이보다 더 갔어야 뒤끝이 라바콘을 벗어남
        self.assertGreater(gone, self.NEAR + 2 * driving.CONE_HALF + 2 * driving.ROBOT_HALF_L + driving.PASS_EXTRA - 0.01)

    def test_08(self):
        """덜 비켰으면 지나가지 않음"""
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        self.assertEqual(feed(self.t, see(self.ASIDE + driving.B_D + 0.01))[1].state, "AVOID")

    def test_09(self):
        """비킬 자리가 없으면 정지 + 경고, 라바콘이 사라지고 잠시 뒤 다시 주행"""
        # 차선 가운데보다 오른쪽에 있는 로봇 앞의 라바콘
        cmd, st = feed(self.t, see(-0.05, cone=(self.NEAR, 0.0)))
        self.assertEqual((cmd, st.state, st.alarm), (STOP, "HOLD", True))
        self.assertEqual(feed(self.t, see(), int(driving.BLOCK_SEC / DT) - 2)[1].state, "HOLD")
        _, st = feed(self.t, see(), 4)
        self.assertEqual((st.state, st.alarm), ("DRIVE", False))

    def test_10(self):
        """후진할 때도 라인 안쪽(로봇의 오른쪽)으로 비킴"""
        self.t.direction = -1
        self.check(self.t.update(None, see(-HOME, cone=(self.NEAR, 0.0)), dt=DT), "AVOID", vy=-1)

    def test_11(self):
        """라바콘이 라인 쪽으로 치우쳐 있으면 덜 비켜도 지나감 (전진, 후진)"""
        for d in (+1, -1):
            t = LineTracker()
            t.direction = d
            feed(t, see(d * HOME, cone=(self.NEAR, d * 0.05)))           # 로봇 기준 왼쪽 5 cm
            self.assertEqual(feed(t, see(d * (self.ASIDE + 0.05)))[1].state, "PASS", d)

    def test_12(self):
        """오른쪽 라인을 따라갈 때는 왼쪽으로 비킴"""
        self.check(feed(LineTracker(follow_side=-1), see(-HOME, cone=(self.NEAR, 0.0))), "AVOID", vy=+1)

    def test_13(self):
        """피하는 중에도 방호가 먼저"""
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        cmd, st = feed(self.t, see(cone=(self.NEAR, 0.0)), takeover=True)
        self.assertEqual((cmd, st.state), (None, "YIELD"))

    def test_14(self):
        """피하는 중 라바콘에 가려 차선을 놓치면 이어서 피하되 정한 거리까지만 가고, 카메라가 끊기면 정지. 다시 보이면 이어서 피함"""
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        self.check(feed(self.t, LOST, 6), "AVOID", vy=-1)
        self.assertEqual(feed(self.t, None, 5)[0], STOP)
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        out, gone = feed(self.t, LOST), 0.0
        while out[0] != STOP and gone < 5:
            gone += (abs(out[0].vx) + abs(out[0].vy)) * DT
            out = feed(self.t, LOST)
            if out[1].direction < 0:
                break
        self.assertLess(gone, driving.GONE_X + driving.GONE_Y)
        self.setUp()
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        self.check(feed(self.t, see()), "AVOID", vy=-1)

    def test_15(self):
        """지나가는 중 차선 끝에서 방향이 바뀌면 비킨 채로 다시 지나감"""
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        while self.t._cone_x > 0.05:                                     # 카메라가 라바콘을 지날 때까지
            feed(self.t, see(self.ASIDE))
        feed(self.t, see(self.ASIDE, x_far=driving.END_STOP - 0.01), driving.END_FRAMES)
        cmd, st = feed(self.t, see(-self.ASIDE), 20)
        self.assertEqual((st.state, st.direction), ("PASS", -1))
        self.assertLess(cmd.vx, 0)

    def turn_after_pass(self):
        """라바콘을 지나 라인으로 돌아온 직후, 차선 끝에서 후진으로 바뀐 상태까지 진행"""
        feed(self.t, see(cone=(self.NEAR, 0.0)))
        while feed(self.t, see(self.ASIDE))[1].state != "ALIGN_LAT":
            pass
        feed(self.t, see(x_far=driving.END_STOP - 0.01), driving.END_FRAMES)
        self.assertEqual((self.t.state, self.t.direction), ("DRIVE", -1))

    def test_16(self):
        """라바콘을 지난 직후 방향이 바뀌어도, 보이면 기준 거리까지 다가간 뒤 비킴"""
        self.turn_after_pass()
        feed(self.t, see(-HOME), 5)                                      # YOLO 결과가 아직 없는 프레임
        self.check(feed(self.t, see(-HOME, cone=(driving.AVOID_DIST + 0.2, 0.0)), 20), "DRIVE", vx=-1)
        self.assertEqual(feed(self.t, see(-HOME, cone=(self.NEAR, 0.0)))[1].state, "AVOID")

    def test_17(self):
        """방향이 바뀐 뒤 라바콘이 안 보이면 다가가지 않고 서서 찾다가, 끝까지 안 보이면 미리 비킴"""
        self.turn_after_pass()
        for _ in range(100):
            cmd, st = feed(self.t, see(-HOME))
            if st.state != "DRIVE":
                break
            self.assertGreaterEqual(cmd.vx, 0)                           # 라바콘 쪽(뒤)으로 가지 않음
        self.assertEqual(st.state, "AVOID")

    def test_18(self):
        """방향이 바뀐 뒤 멀리 다른 라바콘이 보여도, 방금 지난 라바콘으로 착각해 달리지 않음"""
        self.turn_after_pass()
        far = driving.AVOID_DIST + driving.LOOK_MORE + 0.1
        cmd, _ = feed(self.t, see(-HOME, cone=(far, 0.0)), 10)
        self.assertGreaterEqual(cmd.vx, 0)

    def test_19(self):
        """다가가던 라바콘을 YOLO 가 놓쳐도, 기억한 위치로 기준 거리에서 비킴"""
        feed(self.t, see(), 20)
        feed(self.t, see(cone=(driving.AVOID_DIST + 0.10, 0.0)))
        gone = 0.0
        while gone < 0.2:
            cmd, st = feed(self.t, see())
            if st.state == "AVOID":
                break
            gone += cmd.vx * DT
        self.assertAlmostEqual(gone, 0.10, delta=0.02)

    def test_20(self):
        """오래 안 보이는 라바콘은 잊고 계속 주행 (치웠거나 잘못 본 것)"""
        feed(self.t, see(), 20)
        feed(self.t, see(cone=(driving.AVOID_DIST + 0.45, 0.0)))
        for _ in range(100):
            self.assertEqual(feed(self.t, see())[1].state, "DRIVE")

    def test_21(self):
        """한 번만 보이고 만 라바콘은, 방향을 바꾼 뒤에도 피하지 않음"""
        feed(self.t, see(), 20)
        feed(self.t, see(cone=(driving.AVOID_DIST + 0.45, 0.0)))
        feed(self.t, see(), int(driving.KEEP_SEC / DT) + 2)
        feed(self.t, see(x_far=driving.END_STOP - 0.01), driving.END_FRAMES)
        for _ in range(60):
            _, st = feed(self.t, see(-HOME))
            self.assertEqual((st.state, st.direction), ("DRIVE", -1))


class Pwm(Case):
    def setUp(self):
        # 실차에서 잰 상수와 상관없이 같은 값으로 시험
        for n, v in dict(PWM_MIN=50, PWM_PER_MPS_X=400.0, PWM_PER_MPS_Y=400.0, PWM_PER_RADPS=100.0).items():
            self.addCleanup(setattr, driving, n, getattr(driving, n))
            setattr(driving, n, v)

    def wheels(self, **kw):
        p = to_pwm(DriveCommand(**kw))
        return p["FL"], p["FR"], p["RL"], p["RR"]

    def test_01(self):
        """전진·후진·왼쪽 이동·왼쪽 회전의 바퀴 방향"""
        self.assertEqual(self.wheels(vx=0.1), (90, 90, 90, 90))
        self.assertEqual(self.wheels(vx=-0.1), (-90, -90, -90, -90))
        self.assertEqual(self.wheels(vy=0.1), (-90, 90, 90, -90))
        self.assertEqual(self.wheels(wz=0.4), (-90, 90, -90, 90))

    def test_02(self):
        """정지는 0 그대로, 아주 큰 명령은 255 까지만"""
        self.assertEqual(self.wheels(), (0, 0, 0, 0))
        self.assertEqual(self.wheels(vx=9), (255, 255, 255, 255))

    def test_04(self):
        """LineTracker 의 명령에는 실측한 고정 PWM 이 들어 있음: 전진은 밀어 준 뒤 모든 바퀴가 PWM_X 이상"""
        t = LineTracker()
        feed(t, see(), 20)
        for _ in range(20):
            p = to_pwm(feed(t, see(HOME + 0.01))[0])
            self.assertTrue(all(driving.PWM_X <= v <= driving.PWM_X + 2 * driving.TRIM for v in p.values()), p)

    def test_05(self):
        """제자리 회전은 짧게 켜고 쉼. 방호가 가져가거나 차선을 놓치면 남은 것도 버림"""
        t = LineTracker()
        on = [any(to_pwm(feed(t, see(psi=9))[0]).values()) for _ in range(40)]
        self.assertTrue(any(on))
        self.assertLess(max(len(run) for run in "".join("x" if v else " " for v in on).split()), 5)
        while not t._pulse:
            feed(t, see(psi=9))
        feed(t, see(psi=9), takeover=True)
        self.assertIsNone(t._pulse)

    def test_03(self):
        """실측 모터(반시계 회전 속도표)를 돌려도 좌우로 흔들리지 않고 헤딩을 맞춘 뒤 출발함"""
        pwm, speed = (0, 3, 5, 7, 10, 14, 20, 50, 100, 255), (0, 0, 1.24, 1.34, 1.47, 1.80, 2.12, 2.67, 4.14, 6.24)
        for dt in (0.033, 0.07, 0.14):
            for start in (-20.0, 10.0):
                t, psi, wz, seen, most = LineTracker(), start, 0.0, [(0.0, start)], 0.0
                for k in range(int(10 / dt)):
                    late = next((p for at, p in reversed(seen) if at <= k * dt - 0.1), start)      # 카메라 값은 0.1초 늦음
                    cmd, st = t.update(see(HOME, psi=late), None, dt=dt)
                    if st.state == "DRIVE":
                        break
                    p = to_pwm(cmd)["FR"]
                    i = max(n for n in range(len(pwm) - 1) if pwm[n] <= abs(p))
                    v = speed[i] + (speed[i + 1] - speed[i]) * (abs(p) - pwm[i]) / (pwm[i + 1] - pwm[i])
                    for _ in range(10):
                        wz += (math.copysign(v, p) - wz) * dt / 10 / 0.08           # 모터 반응 시간 0.08초
                        psi += math.degrees(wz * dt / 10)
                    seen.append(((k + 1) * dt, psi))
                    most = max(most, -psi * math.copysign(1, start))                # 반대쪽으로 넘어간 양
                self.assertEqual(st.state, "DRIVE", (dt, start))
                self.assertLess(abs(psi), math.degrees(driving.A_PSI), (dt, start))
                self.assertLess(most, 12, (dt, start))


class Camera(Case):
    def test_01(self):
        """후방 입력은 옆 위치와 라바콘 좌우만 뒤집고 원본은 그대로"""
        robot = see(0.1, psi=3, cone=(0.3, 0.05))
        out = from_rear(robot)
        self.assertEqual((out["y"], out["psi_deg"], out["cone"]), (-0.1, 3, {"dist": 0.3, "dy": -0.05}))
        self.assertEqual((robot["y"], robot["cone"]["dy"]), (0.1, 0.05))

    def test_02(self):
        """후방에서 차선이나 라바콘을 못 봐도 오류가 나지 않음"""
        self.assertIsNone(from_rear(None))
        self.assertEqual(from_rear(LOST)["ok"], False)
        lost = from_rear({**LOST, "cone": {"dist": 0.3, "dy": 0.05}})        # 차선은 놓치고 라바콘만 봄
        self.assertEqual((lost["y"], lost["cone"]["dy"]), (None, -0.05))
        self.assertIsNone(from_rear(see())["cone"])

    def test_03(self):
        """cone.py: 라바콘 박스 → 거리 변환, 빨간 라바콘 가리기 (가짜 카메라)"""
        try:
            import cv2  # noqa: F401
        except ImportError:
            self.skipTest("opencv 없음")
        import contextlib
        import io
        import cone
        with contextlib.redirect_stdout(io.StringIO()):
            cone._demo()


if __name__ == "__main__":
    unittest.main()
