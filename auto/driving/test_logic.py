# 김주형 : 고정 PWM 으로 라인 추적 로직 시험 — 라즈봇 V2 실차용

# test_logic.py — driving.py 를 고치지 않고, PWM 만 고정값으로 바꿔 상태 머신을 실제 로봇에서 돌려 본다.
#
#   달릴 때 (DRIVE)      : 전진 PWM 고정 + 바퀴별로 최대 ±TRIM 차이를 줘서 보정
#   멈춰서 맞출 때 (ALIGN) : 고정 PWM 으로 짧게 움직이고 쉬기를 반복 (느리게 도는 것이 안 되므로 시간으로 양을 조절)
#
# 실행 (로봇에서)
#     python3 auto/driving/test_logic.py --pulse turn     # 짧게 끊어 돌기만 시험 (카메라 불필요). left, right 도 가능
#     python3 auto/driving/test_logic.py --cone           # 라인, 라바콘 거리 확인 (모터 안 돎)
#     python3 auto/driving/test_logic.py --cone --drive --dist 1.5 --sec 60     # 라인 추적 + 라바콘 회피 (AI HAT 필요)
#     python3 auto/driving/test_logic.py --shuttle --drive --dist 20 --sec 60     # 선 끝 30 cm 앞까지 갔다가 후진으로 돌아오기를 60초 동안
#         선 끝에서 더 멀리(가까이) 돌아서려면 --end 0.5 처럼 바꾼다
#     python3 auto/driving/test_logic.py --cone --shuttle --drive --dist 20 --sec 60   # 왕복하며 라바콘 회피. 뒤는 못 봄
#     python3 auto/driving/test_logic.py --cone --back    # 후방 카메라로 라바콘 거리 확인 (모터 안 돎). 위 왕복 명령에 붙이면 후진할 때 뒤를 봄
#         라바콘은 횡 → 종 → 횡으로 피한다. --gap 0.02 라바콘과의 틈 [m], --near 0.30 피하기 시작하는 거리 [m]
#     --cone 을 빼면 라인 추적만. 나머지 옵션(--source 등)은 test_gain.py 와 같음
#   짧게 끊는 시간이 부족해 안 움직이면 --ms 80 처럼 늘린다
# PC 에서
#     python3 auto/driving/test_logic.py --check          # 측정한 속도를 넣은 가짜 로봇으로 라인 추적 시험. 라바콘은 --check cone
# 카메라 화면만 켜고 팬·틸트 서보는 움직이지 않는다. calib_front.npz 는 팬 90, 틸트 10 기준이라 각도가 다르면 거리가 틀린다.

import argparse
import contextlib
import io
import math
import os
import random
import select
import sys
import threading
import time

import driving
import sim_cone
import test_gain
from driving import DriveCommand

PWM_X, PWM_Y, PWM_W = 10, 12, 40     # 고정 PWM: 종, 횡 (2026-12-23 실측), 회전 (짧게 끊을 때 7 은 안 돌아 사용자가 40 으로 정함)
V_X, V_Y, V_W = 0.19, 0.15, 1.34     # 속도 [m/s], [m/s], [rad/s]. V_W 는 PWM 7 에서 잰 값이고 40 에서는 미측정
V_SIDE = 0.083                       # 짧게 끊은 횡이동이 실제로 간 속도 [m/s]. 12-28 실차: 0.11초씩 16번에 14.7 cm
PWM_BACK, V_BACK = 16, 0.238         # 후진 PWM 과 그 속도 [m/s]. 12-29 실차: 후진 PWM 10~14 에서 0.5초마다 왼쪽으로 7~10도 돌았고, 20 으로 밀 때는
                                     # 똑바로 갔음 (오른쪽 바퀴가 약함). 속도는 전진 속도표에서 어림한 값, 후진은 미측정
FASTER = 1.14                        # 12-28 에 자로 잰 전진 PWM 17 속도 0.28 m/s 는 12-23 속도표보다 1.14배 빨랐음
FAST = 0.075                         # 횡속도 명령이 이보다 크면(약 5 cm 넘게 남음) 끊지 않고 이어서 옆으로 움직임 [m/s]
TRIM = 6                             # 달리면서 바퀴별로 줄 수 있는 최대 PWM 보정. 약한 바퀴는 PWM_X (후진 PWM_BACK), 센 바퀴는 거기에 2 * TRIM 까지 더함
KICK, KICK_SEC = 20, 0.1             # 출발하거나 방향을 바꿀 때 네 바퀴를 같은 세기로 잠깐 밀어 줌.
                                     # 12-28 실차: PWM 7 로 출발하면 바퀴가 제각각 돌기 시작해 헤딩이 5~7도 틀어졌음
TRIM_Y, TRIM_W = 80.0, 16.0          # 보정 1 m/s, 1 rad/s 당 PWM (속도표의 기울기로 어림한 값)
RUN_W = 30.0                         # 달릴 때 1 rad/s 당 회전 PWM. 12-29 실차 기록: PWM 1 에 초당 1.4 ~ 2.3 도 (= 25 ~ 41)
PULSE, PULSE_MAX = 0.05, 0.15        # 한 번 움직이는 최소 / 최대 시간 [s]
SIDE_MAX = 0.25                      # 옆으로 한 번에 움직이는 최대 시간 [s]
REST = 0.30                          # 움직인 뒤 카메라가 새 위치를 볼 때까지 쉬는 시간 [s]
STUCK, PUSH, PUSH_MAX = 0.7, 3, 9     # 옆으로 가라고 했는데 이 시간 [s] 동안 1 cm 도 안 움직이면 횡 PWM 을 3씩, 최대 9 올림
                                     # (12-29 실차: PWM 12 근처에서 28초 동안 제자리). 다시 달리면 0 으로
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")


class FixedPwm:
    """driving.to_pwm 대신 쓰는 변환. 멈춰서 맞출 때는 여기서 직접 짧게 움직이고 정지까지 한다."""

    def __init__(self, drive, stop, clock=time.monotonic, sleep=time.sleep):
        self.drive, self.stop, self.clock, self.sleep = drive, stop, clock, sleep
        self.last = self.ready = clock()
        self.speed = {1: V_X, -1: V_BACK}    # 실제로 보낸 평균 PWM 의 속도 [m/s] (전진, 후진)
        self.moved = 0.0                     # 끊어서 옆으로 움직인 양의 합, 왼쪽 + [m]
        self.debt = [0.0, 0.0]               # 아직 못 움직인 양 [m], [rad]
        self.way, self.kick = 0, 0.0         # 달리는 방향 (0 = 멈춤), 출발할 때 밀어 주는 것이 끝나는 시각
        self.seen, self.mark = None, None    # 카메라로 잰 옆 위치 [m] (ConeTracker 가 넣어 줌), 멈췄는지 보는 기준 (위치, 시간)
        self.push = 0                        # 안 움직여서 올린 횡 PWM
        self.carry = [0.0, 0.0]              # 정수 PWM 으로 못 낸 나머지 (다음 프레임에 이어서 냄)

    def pulse(self, axis, sec):
        try:
            self.drive(*axis)
            self.sleep(sec)
        finally:
            self.stop()

    def __call__(self, cmd):
        now = self.clock()
        dt, self.last = min(now - self.last, 0.1), now
        zero = dict.fromkeys(("FL", "FR", "RL", "RR"), 0)
        if cmd == DriveCommand():
            self.debt, self.carry, self.way = [0.0, 0.0], [0.0, 0.0], 0
            return zero
        if abs(cmd.vx) > driving.SPEED / 2:
            self.debt, self.mark, self.push = [0.0, 0.0], None, 0
            way = 1 if cmd.vx > 0 else -1
            if way != self.way:
                self.way, self.kick = way, now + KICK_SEC
            if now < self.kick:
                return dict.fromkeys(zero, way * KICK)
            return self._trim(cmd)
        self.carry, self.way = [0.0, 0.0], 0
        self._unstick(cmd, dt)
        if abs(cmd.vy) > FAST and abs(cmd.wz) < driving.K_PSI * math.radians(7):      # 4도면 조금 틀어져도 끊겨 느려짐 (12-29 실차)
            self.debt, self.ready = [0.0, 0.0], now + REST       # 멈춘 뒤 한 번 쉬며 화면이 따라오게 함
            self.moved += math.copysign(V_Y * dt, cmd.vy)
            w = round(max(-4.0, min(4.0, 2 * cmd.wz * TRIM_W)))         # 옆으로 가면 몸체가 돌아가서 세게 잡음 (12-29 실차)
            y = int(math.copysign(PWM_Y + self.push + abs(w), cmd.vy))  # 약한 바퀴도 PWM_Y 아래로 내려가지 않게 함
            return {"FL": -y - w, "FR": y + w, "RL": y - w, "RR": -y + w}
        self._align(cmd, now, dt)
        return zero

    def _unstick(self, cmd, dt):
        if self.seen is None or abs(cmd.vy) <= driving.K_Y * driving.B_D:
            return
        if self.mark is None or abs(self.seen - self.mark[0]) > 0.01:
            self.mark = [self.seen, 0.0]
        self.mark[1] += dt
        if self.mark[1] > STUCK:
            self.mark, self.push = None, min(PUSH_MAX, self.push + PUSH)

    def _trim(self, cmd):
        w = max(-TRIM, min(TRIM, cmd.wz * RUN_W))                   # 달리면서 잘 듣는 회전 보정이 먼저, 횡 보정은 남는 만큼만
        y = max(abs(w) - TRIM, min(TRIM - abs(w), cmd.vy * TRIM_Y))
        out = []
        for i, want in enumerate((y, w)):
            self.carry[i] += want
            out.append(round(self.carry[i]))
            self.carry[i] -= out[i]
        y, w = out
        x = int(math.copysign((PWM_X if cmd.vx > 0 else PWM_BACK) + abs(y) + abs(w), cmd.vx))
        # 보정하느라 평균 PWM 이 PWM_X 보다 큼 (12-29 실차 전진 10 → 14). 속도를 그대로 V_X 로 치면 라바콘을 지나고도 20 cm 넘게 더 감
        v = FASTER * MeasuredRobot._table(MeasuredRobot.FWD, abs(x))
        self.speed[self.way] += (v - self.speed[self.way]) * 0.2
        # 한쪽을 늦추지 않고 다른 쪽을 세게 함: PWM_X 아래에서는 바퀴가 멈춤 (12-29 실차 후진)
        return {"FL": x - y - w, "FR": x + y + w, "RL": x + y - w, "RR": x - y + w}

    def _align(self, cmd, now, dt):
        # 끝내는 기준(B) 안의 작은 오차에는 움직이지 않음: 한 번에 움직이는 양이 더 커서 오히려 나빠짐
        for i, (v, dead) in enumerate(((cmd.vy, driving.K_Y * driving.B_D), (cmd.wz, driving.K_PSI * driving.B_PSI))):
            self.debt[i] = self.debt[i] + v * dt if abs(v) > dead else 0.0
        if now < self.ready:
            return
        for i, speed, axis in ((1, V_W, (0, 0, PWM_W)), (0, V_Y, (0, PWM_Y + self.push, 0))):     # 회전 먼저
            sec = abs(self.debt[i]) / speed
            if sec >= PULSE:
                sec = min(sec, PULSE_MAX)
                if i == 0:                   # 조금씩 여러 번 가면 마지막 5 cm 에 2~3초 걸려서 (12-29 실차), 남은 거리의 70% 를 한 번에 감
                    sec = max(sec, min(SIDE_MAX, 0.7 * abs(cmd.vy) / driving.K_Y / V_Y))
                self.pulse([math.copysign(a, self.debt[i]) if a else 0 for a in axis], sec)
                if i == 0:
                    self.moved += math.copysign(V_SIDE * sec, self.debt[0])
                self.debt = [0.0, 0.0]
                self.ready = self.clock() + REST
                return


class Shuttle(driving.LineTracker):
    """선 끝 END 앞까지 전진하고, 후진으로 출발한 곳까지 돌아오기를 반복. 후진할 때도 전방 카메라로 옆 위치와 헤딩을 잰다.
    뒤쪽은 못 본다. 끝에서 약 50 cm 안쪽은 선이 안 보이므로, 배워 둔 쏠림 보정만으로 똑바로 지나간다."""
    END, BLIND = 0.30, 0.65                  # 돌아설 거리, 선을 놓쳐도 계속 갈 거리 [m]

    def __init__(self, leg):
        super().__init__(speed=V_X)
        self.leg, self.pos = leg, 0.0        # 최대 전진 거리, 지금 위치 (명령값 적분) [m]
        self.left, self.home, self.last = None, None, []     # 선 끝까지 남은 거리, 출발할 때의 그 값, 최근 측정값
        self.front = 0.0                     # 가장 길었던 전진 거리 [m]. 앞쪽 끝에 올 때마다 pos 를 이 값으로 되돌려 오차가 쌓이지 않게 함
        self.close = False                   # 라바콘이 라인을 가리면 멀리서는 라인이 라바콘에서 끝난 것처럼 보임 (12-29 실차: 1 m 만 왕복)

    def update(self, robot, dt):
        ok = bool(robot.get("ok"))
        self.speed = getattr(test_gain.to_pwm, "speed", {1: V_X, -1: V_BACK})[self.direction]
        if ok and robot.get("x_far") is not None:
            self.last = (self.last + [robot["x_far"]])[-5:]
            if len(self.last) == 5:          # 한두 프레임 잘못 본 것에 돌아서지 않게 가운데 값
                self.left = sorted(self.last)[2]
                self.close = self.left < 0.9 # 가까이에서 직접 본 선 끝만 믿음
                if self.home is None:
                    self.home = self.left
                    if self.home < self.END + 0.5 and self.pos < 0.1:
                        raise SystemExit(f"선 끝까지 {self.home * 100:.0f} cm 밖에 안 남았습니다. 로봇을 뒤로 옮겨 {self.END * 100 + 50:.0f} cm 이상 남기고 다시 시작하세요.")
        else:
            self.last = []
        if not ok and self.home and self.left < self.BLIND and not (self._avoiding or getattr(self, "back", False) or getattr(self, "near_cone", None)):
            robot = {"ok": True, "y": self.side * (driving.LANE_WIDTH / 2 - self.d0), "psi_deg": 0.0, "lane_mode": "both", "blind": True,
                     "rear_cone": robot.get("rear_cone")}
        y = robot.get("y")                   # from_rear() 가 다시 뒤집으므로 미리 뒤집어 넣음
        cmd, st = super().update({**robot, "x_far": None}, {**robot, "y": None if y is None else -y, "x_far": None, "cone": None}, dt=dt)
        st.lane_ok = ok
        self.pos += cmd.vx * dt
        if self.left is not None:
            self.left -= cmd.vx * dt
        if self.direction > 0:
            turn = self.pos >= self.leg or (self.close and self.left <= self.END)
        else:
            # 출발할 때 멀리서 잰 선 끝 거리(home)와 비교하지 않는다. 12-28 실차에서 20~40 cm 덜 돌아왔음
            turn = self.pos <= 0
        if turn:
            left = "모름" if self.left is None else f"{self.left * 100:.0f} cm"
            print(f"  {'전진' if self.direction > 0 else '후진'} 끝: 출발한 곳에서 {self.pos * 100:.0f} cm, 앞쪽 선 끝까지 {left}")
            if self.direction > 0:
                self.front = self.pos if self.pos > self.front + 0.5 else self.front or self.pos    # 전에 덜 갔던 것이면 고침
                self.pos = self.front
            self._turn()
        return cmd, st


class ConeTracker(driving.LineTracker):
    """라바콘을 피하는 동안 라인이 안 보여도 멈추지 않는다. 비킨 양을 세어 두었다가 그만큼 되돌아가며 라인을 찾는다.
    안 보이는 채로 가는 거리에는 상한이 있고, 넘으면 평소대로 HOLD(정지)."""
    LEAN, LEAN_MAX, LEARN = 0.0, 5.0, 30                # 12-29 실차: 헤딩 0도로 가면 전진은 오른쪽, 후진은 왼쪽으로 초당 약 1.5 cm (3~4도) 비스듬히 감.
                                             # 바퀴별 횡 보정은 PWM 1 에 초당 0.15 cm 밖에 안 들어서, 몸을 틀어 상쇄함
    FAR = 0.045                              # 라바콘을 피하는 중이 아니면 이만큼 벗어나야 멈춰서 맞춤 [m] (피하는 중에는 driving.A_D 그대로 3 cm)
    BLIND_X, BLIND_Y = 0.90, 0.30            # 라인을 못 본 채 앞으로, 옆으로 가는 최대 거리 [m]

    def __init__(self, speed=V_X):
        super().__init__(speed=speed)
        self.base = []                       # 최근 5번 라인을 봤을 때의 (옆 위치 - 그때까지 옆으로 움직인 양)
        self.back = False                    # 라바콘을 지났고 아직 라인으로 돌아가지 못함
        self.gone = [0.0, 0.0]               # 라인을 못 본 채 간 거리 (앞, 옆)
        self.hid = False                     # 후진 중에 방금 지난 라바콘이 앞에서 라인을 가림
        self.lean = self.LEAN                # 똑바로 가려고 왼쪽으로 틀어 둘 헤딩 [도]. 달리면서 배움
        self.near_cone = None                # 전진하며 마지막으로 본 라바콘 [앞으로 남은 거리, 옆 위치] [m]

    def update(self, robot, rear=None, dt=0.033):
        ok, moved = bool(robot.get("ok")), getattr(test_gain.to_pwm, "moved", 0.0)
        self.speed = getattr(test_gain.to_pwm, "speed", {1: V_X, -1: V_BACK})[self.direction]
        was, seen, self.fixed = self._avoiding, robot, None      # fixed: 좌우 라인을 착각했을 때 바로잡은 y
        if ok:
            self.gone, self.lost_at = [0.0, 0.0], moved
        elif self.base and (was or self.back or self.hid):
            y = sorted(self.base)[len(self.base) // 2] + moved
            self.gone[1] = abs(moved - self.lost_at)
            e = self.side * (driving.LANE_WIDTH / 2 - self.d0) - y
            if self.gone[0] < self.BLIND_X and self.gone[1] < self.BLIND_Y and (was or self.hid or abs(e) > driving.B_D):
                if was and self.state == "PASS":
                    y = self._goal           # 지나가는 동안은 배워 둔 쏠림 보정만으로 똑바로
                elif self.hid and abs(e) < 0.05:
                    y, self.state = y + e, "DRIVE"       # 라인 근처까지 왔으면 옆으로 더 가지 않고 똑바로 물러나 라인이 다시 보이게 함
                elif not was and abs(e) > driving.B_D and self.back:
                    self.state = "ALIGN_LAT"             # 앞으로 가지 않고 옆으로만 돌아가며 찾음
                seen = {"ok": True, "y": y, "psi_deg": 0.0, "lane_mode": "both"}
        hidden = None
        if self.direction < 0:
            self.near_cone = None
        elif ok and robot.get("cone"):
            c, y = robot["cone"], robot["y"]
            if self._y is not None and robot.get("lane_mode") != "both":
                y += driving.LANE_WIDTH * round((self._y - y) / driving.LANE_WIDTH)
            if c["dist"] is not None or self.near_cone is None:
                self.near_cone = [0.25 if c["dist"] is None else c["dist"], y + c["dy"]]
        elif not ok and self.near_cone and self.base and not was and not self.back and self._lost + dt > driving.LOST_SEC:
            # 테이프에 붙은 라바콘이 그 너머의 라인을 가려 놓침 (12-29 실차). 멈추지 않고 기억한 위치로 바로 피하기 시작
            y = sorted(self.base)[len(self.base) // 2] + moved
            if abs(self.near_cone[1] - y) <= driving.ROBOT_HALF_W + driving.CONE_HALF + driving.PATH_MARGIN:
                hidden = self.near_cone[0]
                seen = {"ok": True, "y": y, "psi_deg": 0.0, "lane_mode": "both",
                        "cone": {"dist": max(0.0, min(hidden, driving.AVOID_DIST)), "dy": self.near_cone[1] - y}}
        driving.A_D = 0.03 if self._avoiding else self.FAR
        if seen is robot and ok and not robot.get("blind"):       # 지어낸 값(헤딩 0)에는 적용하지 않음
            y = robot["y"]
            if self._y is not None and robot.get("lane_mode") != "both":
                y += driving.LANE_WIDTH * round((self._y - y) / driving.LANE_WIDTH)
            e, turn = (self._goal if self._avoiding else self.side * (driving.LANE_WIDTH / 2 - self.d0)) - y, 0.0
            back = self.direction < 0
            if back:                         # 앞에 있는 카메라 말고 몸 가운데의 옆 위치로 봄: 후진할 때 몸을 틀면 카메라는 먼저 반대로 움직여 출렁임
                e += driving.ROBOT_HALF_L * math.radians(robot["psi_deg"] - self.lean)
            if self.state == "DRIVE" and not self._avoiding and abs(e) < 0.06:     # 라바콘 옆에서는 배운 만큼만 틂
                if abs(self._prev.vx) > 0.1:
                    self.lean = max(-self.LEAN_MAX, min(self.LEAN_MAX, self.lean + self.direction * self.LEARN * (0.4 if back else 1.0) * e * min(dt, 0.1)))
                turn = self.direction * max(-2.5, min(2.5, (60 if back else 100) * e))      # 벗어난 쪽의 반대로 조금 더 틂
            seen = {**robot, "psi_deg": robot["psi_deg"] - self.lean - turn}
        rear = None                          # 후진 중에도 전방 카메라로 재고, 뒤쪽 라바콘은 기억한 위치(rear_cone)를 씀. from_rear() 가 뒤집으므로 미리 뒤집음
        if self.direction < 0:
            y, c = seen.get("y"), robot.get("rear_cone")
            rear = {**seen, "y": None if y is None else -y, "x_far": None, "cone": c and {**c, "dy": -c["dy"]}}
        goal = self._goal
        if self._avoiding and seen.get("ok"):
            # 라바콘에서 더 멀어진 것은 안전하므로 멈춰서 맞추지 않는다. 목표를 그 근처로 옮기고 달리면서 조금씩 되돌림
            y, far = seen["y"], driving.B_D / 2 if self.state == "AVOID" else 0.028      # A_D(3 cm) 보다 작아야 멈추지 않음
            if self._y is not None and seen.get("lane_mode") != "both":
                y += driving.LANE_WIDTH * round((self._y - y) / driving.LANE_WIDTH)
            if self.side * (goal - y) > far:
                self._goal = y + self.side * far
        near = self._goal
        cmd, st = super().update(seen, rear, dt=dt)
        if self._goal == near:
            self._goal = goal
        if hidden is not None and self._avoiding:
            self._cone_x = driving.ROBOT_HALF_L + driving.CONE_HALF + hidden
        if self.near_cone and cmd:
            self.near_cone[0] -= cmd.vx * dt
            if not -0.05 < self.near_cone[0] < 0.8:
                self.near_cone = None
        if ok and self._y is not None:
            y = self._y - cmd.vy * dt        # 왼쪽·오른쪽 라인을 착각한 것을 바로잡은 값
            if abs(y - robot["y"]) > driving.LANE_WIDTH / 2:
                robot["y"] = y
                self.fixed = y
            self.base = (self.base + [y - moved])[-5:]
        elif not ok and cmd:
            self.gone[0] += abs(cmd.vx) * dt
        if was and not self._avoiding and self.state != "HOLD":
            self.back = True
        elif ok and self.state == "DRIVE":
            self.back = False
        st.lane_ok = ok
        return cmd, st


class ConeShuttle(Shuttle, ConeTracker):
    """왕복하며 라바콘을 피한다. 후진할 때는 뒤를 못 보므로, 전진하며 본 라바콘 위치를 기억했다가 그 자리를 비켜 지나가고
    전방 카메라에 다시 보이면 (= 다 지나옴) 라인으로 돌아간다. look_back 이 있으면 (--back) 후방 카메라로 본 위치가 우선.
    ponytail: 한 번에 하나만 피한다. 라바콘 사이가 1 m 보다 가까우면 부딪힐 수 있음"""
    CLEAR = 0.07                             # 후진하며 라바콘을 지난 뒤 돌아가기 전에 더 가는 거리 [m]
    look_back = None                         # 헤딩 [도] → 후방 카메라가 본 라바콘 {"dist", "dy"} 또는 None
    EARLY, WIDE = 0.10, 0.03                 # 후진할 때 더 일찍 비키는 거리, 더 넓히는 틈 [m]. 넓히는 것은 후방 카메라가 없을 때만
    LATE = 0.0                              # 후방 카메라를 쓰면 늦게 비킴 (--near 보다 이만큼 더 다가감) [m]
    EDGE = driving.ROBOT_HALF_L + driving.CONE_HALF

    def __init__(self, leg):
        super().__init__(leg)
        self.spots = []                      # 최근 5번 본 라바콘의 (앞뒤 위치, 옆 위치) [m]
        self.memo = None                     # 돌아설 때 기억하던 라바콘의 앞뒤 위치 [m] (후방 카메라와 비교해 출력)
        self.passed = None                   # 방금 지난 라바콘의 앞뒤 위치 [m]
        self.dodge = None                    # 후진하며 피하는 중인 라바콘의 앞뒤 위치 [m]
        self.behind = None                   # 이번 후진에서 후방 카메라로 잰 라바콘의 앞뒤 위치 [m]
        self.looks = []                      # 최근 5프레임에서 본 라바콘 위치 (못 봤으면 None)
        self.fresh = False                   # 앞쪽 끝에서 pos 를 맞춘 뒤로 라바콘을 다시 봤는지

    def update(self, robot, dt):
        test_gain.to_pwm.seen = robot["y"] if robot.get("ok") else None
        cone, ok, front = robot.get("cone"), bool(robot.get("ok")), self.front
        robot_in = {**robot, "rear_cone": None}
        y = None
        if ok:
            y = robot["y"]
            if self._y is not None and robot.get("lane_mode") != "both":
                y += driving.LANE_WIDTH * round((self._y - y) / driving.LANE_WIDTH)
        # 일찍 돌아오면 방금 지난 라바콘이 카메라 바로 앞에 남아 라인을 가린다. 그동안은 배워 둔 보정으로 똑바로 후진
        ahead = [x - self.EDGE - self.pos for x in (self.passed, self.spots and self._spot()[0]) if x]
        self.hid = not ok and self.direction < 0 and not self._avoiding and bool(self.base) and any(-0.05 < d < 0.6 for d in ahead)
        if not ok and self.direction < 0 and self.base:      # 앞쪽 라인이 안 보여도 뒤쪽 라바콘은 봐야 함
            y = sorted(self.base)[len(self.base) // 2] + getattr(test_gain.to_pwm, "moved", 0.0)
        new = []
        # 후진 중 후방 카메라로 잰 라바콘이 있으면, 앞에 보이는 (방금 지난) 라바콘으로 그 기억을 덮어쓰지 않음
        if ok and cone and cone["dist"] is not None and not (self.direction < 0 and self.behind is not None):
            new.append((self.pos + self.EDGE + cone["dist"], y + cone["dy"]))
        if y is not None and self.direction < 0 and self.look_back:
            back = self.look_back(robot["psi_deg"] if ok else 0.0)      # 뒤를 보므로 dy 부호가 반대. 너무 가까워 거리를 모르면 15 cm 로 봄
            if back and back["dist"] is not None:
                self.behind = self.pos - self.EDGE - back["dist"]
            if back and (back["dist"] is not None or not self.spots or abs(self.pos - self._spot()[0]) > 0.6):
                new = [(self.pos - self.EDGE - (0.15 if back["dist"] is None else back["dist"]), y - back["dy"])]
        # 한두 프레임 잘못 본 것에 멈추지 않게, 최근 5프레임 중 3번 비슷한 자리에서 봤을 때만 인정 (12-29 실차: 콘 없이 두 번 멈춤)
        self.looks = (self.looks + [new[0] if new else None])[-5:]
        if new and sum(q is not None and math.dist(q, new[0]) < 0.12 for q in self.looks) < 3:
            new = []
        for new in new:
            if self.spots and (not self.fresh or abs(new[0] - self._spot()[0]) > 0.4):
                self.spots = []
            self.fresh = True
            self.spots = (self.spots + [new])[-5:]
        if self.spots:
            x, cy = self._spot()
            ahead = x - self.EDGE - self.pos             # 라바콘까지 앞으로 남은 거리. 음수면 옆이나 뒤
            # 라바콘이 라인을 가려 선이 짧게 보이는 것을 선 끝으로 착각하지 않게 함
            if ahead > -0.05 and (robot.get("x_far") or 0) < ahead + 0.35:
                robot_in["x_far"] = None
            if self.direction < 0:
                behind = self.pos - x - self.EDGE
                if not self._avoiding:
                    self.dodge = None
                elif self.dodge is None or abs(x - self.dodge) < 0.4:
                    self.dodge = x
                if self._avoiding:
                    behind = self.pos - self.dodge - self.EDGE
                    front_sees = cone and abs(self.pos + self.EDGE + (0.15 if cone["dist"] is None else cone["dist"]) - self.dodge) < 0.4
                    tracked = self.behind is not None and abs(self.behind - self.dodge) < 0.4
                    if front_sees or (tracked and self.dodge - self.EDGE - self.pos > self.CLEAR):
                        self._cone_x, self.passed = 1.0, self.dodge               # 다 지나옴. 거리 계산은 후방 카메라로 잰 라바콘일 때만 믿음 (엔코더가 없음)
                    else:
                        self._cone_x = -(self.EDGE + max(0.0, behind - self.EARLY))
                elif y is not None and behind > 0:
                    early = -self.LATE if self.look_back else self.EARLY
                    robot_in["rear_cone"] = {"dist": max(0.0, behind - early), "dy": cy - self.side * (0.0 if self.look_back else self.WIDE) - y}
        elif cone:
            robot_in["x_far"] = None
        if self.direction < 0 and self.look_back:
            self._look = 0.0                 # 후방 카메라로 보므로, 방향을 바꾼 직후 안 보이면 바로 옆에 있다고 가정하지 않음
        before, way, was = self.pos, self.direction, self._avoiding
        cmd, st = super().update(robot_in, dt)
        if self.fixed is not None:
            robot["y"] = self.fixed
        if way < 0 and self._avoiding and not was:
            seen = "못 잼" if self.behind is None else f"{(self.pos - self.EDGE - self.behind) * 100:.0f} cm"
            known = f"{(self.pos - self.EDGE - self._spot()[0]) * 100:.0f} cm" if self.spots else "없음"
            memo = "없음" if self.memo is None else f"{(self.pos - self.EDGE - self.memo) * 100:.0f} cm"
            print(f"  후진 비킴 시작: 뒤쪽 라바콘까지 {known} (후방 카메라로 잰 거리 {seen}, 전진 때 본 위치로는 {memo})")
        if way != self.direction:
            self.behind = None
        if way > 0 > self.direction:         # 앞쪽 끝에서 pos 를 다시 맞춘 만큼 이번에 본 위치도 옮김. 전에 본 것은 이미 맞음
            shift = self.pos - (before + cmd.vx * dt) if front is not None and self.fresh else 0.0
            self.spots, self.fresh = [(a + shift, b) for a, b in self.spots], False
            self.memo = self._spot()[0] if self.spots else None
        return cmd, st

    def _spot(self):
        return tuple(sorted(v)[len(self.spots) // 2] for v in zip(*self.spots))


def sided_detector():
    """테이프가 하나만 보일 때 흰 판이 어느 쪽에 있는지로 왼쪽/오른쪽 테이프를 가리는 LaneDetector.
    원래 것은 둘을 구분하지 못해, 왼쪽 테이프를 오른쪽으로 착각하면 (오차 +58 cm) 왼쪽으로 달려 판 밖으로 나갔다 (12-29 실차)."""
    import coordinate
    import cv2
    import numpy as np
    W, REACH = coordinate.LANE_WIDTH, 0.80   # REACH: 차선 가운데에서 이만큼 벗어나도 찾음 [m] (판 밖으로 나간 경우)

    class Sided(coordinate.LaneDetector):
        def features(self, frame):
            bev, m, score = super().features(frame)
            hsv, c = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV), coordinate.BOARD_COLOR
            white = ((hsv[..., 1] <= c["s_max"]) & (hsv[..., 2] >= c["v_min"])).astype(np.float32)
            n = int(round(0.05 / self.r))    # 테이프에서 1.5~6.5 cm 떨어진 곳의 흰색 비율, 오른쪽 - 왼쪽
            mean, off = cv2.blur(white, (n, 3), borderType=cv2.BORDER_CONSTANT), int(round(0.04 / self.r))
            pad = np.pad(mean, ((0, 0), (off, off)))
            self.white = pad[:, 2 * off:] - pad[:, :-2 * off]
            return bev, m, score

        def _init_guess(self, mask):
            rr, cc = np.nonzero(mask)
            if len(rr) < 10:
                return super()._init_guess(mask)
            xs, ys, side, nb = self.col_x[cc], self.row_y[rr], self.white[rr, cc], len(self.col_x)
            shifts, best = np.arange(-REACH, REACH + 1e-9, self.r), (-1.0, 0.0, 0.0)
            kmax = np.tan(np.radians(coordinate.LANE_FIT["psi_max_deg"] + 3))
            for k in np.arange(-kmax, kmax + 1e-9, 0.01):
                col = np.round((xs - k * ys - self.b["x_min"]) / self.r).astype(int)
                sc = -0.01 * np.abs(shifts)                              # 비기면 차선 가운데에 가까운 쪽
                for x0, use in ((-W / 2, side > -0.5), (W / 2, side < 0.5)):     # 왼쪽 테이프는 오른쪽이, 오른쪽 테이프는 왼쪽이 흼
                    ok = use & (col >= 0) & (col < nb)
                    hist = np.convolve(np.bincount(col[ok], minlength=nb), np.ones(self.kw + 2), "same")
                    i = np.round((x0 + shifts - self.b["x_min"]) / self.r).astype(int)
                    sc = sc + np.where((i >= 0) & (i < nb), hist[np.clip(i, 0, nb - 1)], 0)
                j = int(np.argmax(sc))
                if sc[j] > best[0]:
                    best = (sc[j], k, shifts[j])
            return [np.array([best[1], x0 + best[2]]) for x0 in (-W / 2, W / 2)]

        def _wrong(self, res):
            if not res.ok or res.mode == "both":
                return False
            left = res.mode == "left_only"
            p = res.pts_left if left else res.pts_right
            c = np.clip(np.round((p[:, 0] - self.b["x_min"]) / self.r).astype(int), 0, self.white.shape[1] - 1)
            rows = np.clip(np.round((self.b["y_max"] - p[:, 1]) / self.r).astype(int), 0, self.white.shape[0] - 1)
            v = self.white[rows, c] * (1 if left else -1)
            return np.mean(v < -0.5) > 0.5

        def detect(self, frame):
            res = super().detect(frame)
            if self._wrong(res):             # 이어서 추적하던 것이 반대쪽 테이프였음: 처음부터 다시 찾음
                self.prev = None
                res = super().detect(frame)
                if self._wrong(res):
                    self.prev, res = None, coordinate.LaneResult(bev=res.bev, mask=res.mask)
            return res

    return Sided


def near_detector():
    """가까운 바닥(15 cm 앞)부터 보고 0.15 m 만 이어져도 라인으로 인정하는 LaneDetector.
    라바콘이 라인 옆에 있으면 그 너머가 가려져 원래 조건(35 cm 앞부터 0.3 m)으로는 놓친다 (12-28 실차 사진)."""
    import coordinate
    import numpy as np
    f = coordinate.LANE_FIT

    class Near(sided_detector()):
        def __init__(self, H, img_size):
            super().__init__(H, img_size, {**coordinate.BEV, "y_min": 0.15})

        def _fit(self, xs, ys):              # 원본과 같은 직선 맞추기. 길이 0.3 → 0.15 m, 점 40 → 25 개만 다름
            near = ys <= f["fit_y_max"]
            if near.sum() >= 25:             # 가까운 쪽이 모자라면 (비켜 있어 멀리만 보일 때) 먼 쪽까지 씀
                xs, ys = xs[near], ys[near]
            if xs.size < 25 or np.ptp(ys) < 0.15:
                # 라바콘에 가려 짧게만 남으면 기울기는 못 믿으므로, 직전 기울기를 0 으로 줄여 가며 옆 위치만 잼. 보던 라인을 이어서 볼 때만
                if self.prev is None or not self.prev.ok or xs.size < 10 or ys.mean() > 0.7:
                    return None
                k = 0.8 * self.prev.center[0]
                return np.array([k, np.median(xs - k * ys)])
            poly = np.polyfit(ys, xs, 1)
            res = np.abs(np.polyval(poly, ys) - xs)
            keep = res < max(0.015, 2.5 * np.median(res))
            if keep.sum() >= 25:
                xs, ys = xs[keep], ys[keep]
                poly = np.polyfit(ys, xs, 1)
            k = np.tan(np.radians(f["psi_max_deg"]))
            if abs(poly[0]) > k:
                k = np.copysign(k, poly[0])
                poly = np.array([k, np.median(xs - k * ys)])
            return poly

    return Near


def hide_shape(frame, dets):
    """cone.hide_cones 대신, 네모칸 전체가 아니라 라바콘 모양(위가 좁음)만 가려 옆의 라인을 덜 지운다."""
    import cv2
    import numpy as np
    out = frame.copy()
    for _, _, (x1, y1, x2, y2) in dets:
        w, h, m, c = x2 - x1, y2 - y1, 0.06 * max(x2 - x1, y2 - y1), (x1 + x2) / 2
        top, foot = 0.2 * w + m, y2 - 0.15 * h
        cv2.fillPoly(out, [np.int32([(x1 - m, y2 + m), (x2 + m, y2 + m), (x2 + m, foot), (c + top, y1 - m),
                                     (c - top, y1 - m), (x1 - m, foot)])], (114, 114, 114))
    return out


def use_x_far():
    """CoordinateProcessor 가 선 끝까지의 거리 x_far 도 주고, 더 가까운 바닥(10 cm 부터)까지 보게 한다."""
    import coordinate

    class WithEnd(coordinate.CoordinateProcessor):
        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            self.lane_det = sided_detector()(self.lane_det.H0, self.img_size, {**coordinate.BEV, "y_min": 0.10})

        def process(self, frame, *_):
            res = super().process(frame, None)
            ys = [p[:, 1].max() for p in (res.lane.pts_left, res.lane.pts_right) if p is not None and len(p)]
            res.robot = {**res.robot, "x_far": float(max(ys)) if res.lane.ok and ys else None}
            return res

    coordinate.CoordinateProcessor = WithEnd


def pulse_test(kind):
    """짧게 움직이고 쉬기를 반복. 한 번에 얼마나 움직이는지 잰다."""
    from mecanum import drive, stop          # 로봇에만 있음 (raspbot_setup 의 공용 모듈)
    axis = {"turn": (0, 0, PWM_W), "left": (0, PWM_Y, 0), "right": (0, -PWM_Y, 0)}[kind]
    goal = "90도 돌면" if kind == "turn" else "20 cm 움직이면"
    f, n = FixedPwm(drive, stop), 0
    try:
        input(f"PWM {max(map(abs, axis))} 로 {PULSE * 1000:.0f} ms 씩. 표시를 맞추고 Enter = 출발, {goal} Enter = 정지 ")
        while n < 60 and not select.select([sys.stdin], [], [], 0.4)[0]:
            f.pulse(axis, PULSE)
            n += 1
            print(f"\r  {n}번", end="", flush=True)
    except (KeyboardInterrupt, EOFError):
        print("\n중단")
        n = 0
    finally:
        stop()
    if n:
        print(f"\n{n}번 움직임 → 한 번에 " + (f"{90 / n:.1f} 도 (90도를 돈 경우)" if kind == "turn"
                                       else f"{20 / n:.1f} cm (20 cm 를 간 경우)"))


def load_coordinate():
    """이 저장소의 coordinate.py 를 먼저 불러 둔다. 로봇의 다른 폴더에 같은 이름의 파일이 있으면 test_gain 이 그것을 고르기 때문."""
    sys.path.insert(0, os.path.join(ROOT, "coordinate"))
    import coordinate
    sys.modules["coordinate.coordinate"] = coordinate    # test_gain 은 이 이름으로 import 함


def use_cone():
    """test_gain 이 쓰는 CoordinateProcessor 를, 라바콘을 먼저 찾아 가리고 "cone" 까지 넣어 주는 것으로 바꾼다."""
    sys.path.insert(0, os.path.join(ROOT, "dataset"))
    import cone
    import coordinate
    from coneleng import ConeLength                      # 로봇에만 있음 (hailo_yolo). main, 브로커는 필요 없음
    yolo = ConeLength()
    Near = near_detector()

    class WithCone(coordinate.CoordinateProcessor):
        lost, boxes, missed = 0, [], 0

        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            self.lane_det = Near(self.lane_det.H0, self.img_size)

        def process(self, frame, *_):
            dets = yolo.boxes(frame)
            # YOLO 가 잠깐 놓친 프레임에는 직전 자리를 가림. 안 가리면 빨간 라바콘을 라인으로 착각함
            self.missed = 0 if dets else self.missed + 1
            if dets or self.missed > 3:
                self.boxes = dets
            hidden = hide_shape(frame, self.boxes)
            res = super().process(hidden, None)
            self.lost = 0 if res.robot["ok"] else self.lost + 1
            if self.lost == 5:                           # 계속 놓치기 시작한 순간 한 번
                try:
                    save_lost(frame, hidden, dets, self.lane_det.H0, self.img_size)
                except Exception as err:                 # 진단용이라 실패해도 주행 판단에는 영향이 없게
                    print(f"\n  화면 저장 실패: {err}")
            res.robot = {**res.robot, "cone": cone.find_cone(dets, self.H, res.lane, frame.shape, self.img_size),
                         "seen": len(dets)}
            return res

    coordinate.CoordinateProcessor = WithCone
    test_gain.check = cone_check
    test_gain.GROW_Y = 0.35                              # 비킬 때 라인에서 최대 33 cm 멀어지므로 "오차가 커짐" 정지를 늦춤
    return yolo


class BackCamera(threading.Thread):
    """후방 파이 카메라를 계속 읽어 가장 새 화면만 둔다. 여는 방법은 통합 코드 main/control.py 의 open_rear 와 같음 (보정과 맞아야 함)."""

    # 보정의 0점이 렌즈 아래가 아님 (0점에서 렌즈까지 뒤로 3 cm, 영상 오른쪽으로 1.8 cm: H 에서 계산, 통합 코드 REAR_CALIB_LENS 와 같음).
    # 렌즈는 로봇 뒤끝에서 1.8 cm 안쪽 (통합 코드 REAR_CAM_X)
    AHEAD, RIGHT = 0.030 + 0.018, 0.018

    def __init__(self, yolo):
        super().__init__(daemon=True)
        import numpy as np
        from picamera2 import Picamera2                  # 로봇에만 있음
        d = np.load(os.path.join(ROOT, "coordinate", "calib_rear.npz"))
        self.H, self.size, self.yolo = d["H"], (int(d["img_w"]), int(d["img_h"])), yolo
        self.latest, self.over = (time.monotonic() + 3.0, None), threading.Event()
        self.cam = Picamera2(0)
        self.cam.configure(self.cam.create_video_configuration(main={"size": self.size, "format": "RGB888"}, raw={"size": (2304, 1296)}))
        self.cam.set_controls({"AfMode": 0, "LensPosition": 1.0})
        self.cam.start()
        self.start()

    def run(self):
        import cv2
        while not self.over.is_set():
            small = cv2.resize(self.cam.capture_array(), (640, 360))
            self.latest = time.monotonic(), cv2.rotate(small, cv2.ROTATE_180)        # 거꾸로 달려 있음

    def cone(self, psi_deg):
        import cone
        import coordinate
        import cv2
        import numpy as np
        t, frame = self.latest
        if time.monotonic() - t > 0.5:
            raise SystemExit("후방 카메라 화면이 멈춰 정지합니다.")
        if frame is None:
            return None
        # ConeLength 는 640x480 을 받으므로 위아래를 60 px 씩 채움
        dets = self.yolo.boxes(cv2.copyMakeBorder(frame, 60, 60, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114)))
        dets = [(n, p, (x1, max(0, y1 - 60), x2, min(360, y2 - 60))) for n, p, (x1, y1, x2, y2) in dets]
        psi = math.radians(psi_deg)
        lane = coordinate.LaneResult(ok=True, center=np.array([math.tan(psi), 0.0]), e=0.0, psi=psi)     # 라인은 전방 카메라로 재므로 헤딩만 씀
        c = cone.find_cone(dets, self.H, lane, frame.shape, self.size)
        if c:                                # 보정의 0점 → 로봇 뒤끝, 좌우 가운데
            c["dist"] = None if c["dist"] is None else max(0.0, c["dist"] - self.AHEAD)
            c["dy"] += self.RIGHT
        return c

    def close(self):
        self.over.set()
        self.join(1.0)
        self.cam.stop()


def back_check(back):
    """후방 카메라가 본 라바콘 거리를 화면에 보여 준다. 모터를 쓰지 않음."""
    print("후방 카메라 확인 (모터 안 돎, Ctrl+C 로 끝냄)")
    try:
        while True:
            c = back.cone(0.0)
            far = "없음" if not c else "30 cm 안 (거리 모름)" if c["dist"] is None else f"{c['dist'] * 100:.0f} cm"
            side = f", 로봇의 {'오른쪽' if c['dy'] > 0 else '왼쪽'} {abs(c['dy']) * 100:.0f} cm" if c else ""
            print(f"\r  뒤쪽 라바콘: {far}{side}          ", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()


def save_lost(frame, hidden, dets, H, img_size):
    """라인을 놓친 순간의 화면(원본, 라바콘을 가린 것)을 기록 폴더에 저장하고, 가리기 전에는 보였는지 알려 준다."""
    import coordinate
    import cv2
    raw = coordinate.CoordinateProcessor.__mro__[1](H=H, img_size=img_size).process(frame, None).robot["ok"]
    folder = os.path.expanduser("~/line_tracking_logs")
    os.makedirs(folder, exist_ok=True)
    name = os.path.join(folder, time.strftime("lost_%m%d_%H%M%S"))
    done = cv2.imwrite(name + "_raw.png", frame) and cv2.imwrite(name + "_hidden.png", hidden)
    print(f"\n  라인 놓침: 라바콘을 가리기 전 화면에서는 라인이 {'보임 (가려서 놓침)' if raw else '안 보임 (가리기와 무관)'}"
          f"\n  찾은 네모칸 {[(d[0], round(float(d[1]), 2), [round(float(v)) for v in d[2]]) for d in dets]}, 화면 {frame.shape[1]}x{frame.shape[0]}"
          f"\n  {'저장: ' + name + '_raw.png, _hidden.png' if done else '화면 저장 실패'}")


def cone_check(read, sec):
    """모터 없이 라바콘 거리를 보여 준다."""
    print("모터는 돌지 않습니다. 라바콘을 옮기며 자로 잰 거리와 비교하세요. Ctrl+C 로 끝내기")
    end = last = time.monotonic()
    end += sec
    while last < end:
        r = read()
        if r is None:
            print("카메라에서 프레임이 오지 않습니다.")
            return
        now = time.monotonic()
        c = r["cone"]
        text = (f"거리 {'가까움' if c['dist'] is None else '%.0f cm' % (c['dist'] * 100)}, 옆 {c['dy'] * 100:+.0f} cm (왼쪽 +)" if c
                else f"주행 대상 아님 (화면에는 {r['seen']}개)")
        print(f"\r  차선 {'O' if r['ok'] else 'X'}   라바콘 {text}   초당 {1 / max(1e-3, now - last):.0f}번      ", end="", flush=True)
        last = now


# ---- PC 시험 ------------------------------------------------------------------------------------
class MeasuredRobot:
    """2026-12-23 에 잰 속도로 움직이는 가짜 로봇. 달리면서 보정할 때의 반응(trim), 쏠림, 지연은 가정."""
    FWD = ((0, 0), (4.9, 0), (5, .128), (7, .15), (10, .19), (14, .225), (20, .265))
    LAT = ((0, 0), (11.9, 0), (12, .148), (14, .158), (20, .22))
    ROT = ((0, 0), (4.9, 0), (5, 1.24), (7, 1.34), (10, 1.47), (14, 1.80))

    def __init__(self, e, psi, trim=1.0, drift=(0.0, 0.0), turn=1.0, off=0.0, tau=0.08, delay=0.15, seed=1, cone=None, end=None, side=1.0, back=1.0, hide=0.0, step=0.05, twist=0.0):
        self.twist = twist                                     # 옆으로 1 m 갈 때 몸체가 돌아가는 양 [rad]
        self.hide, self.step = hide, step                      # 라바콘이 이 거리 안이면 라인을 가림 [m], 한 프레임 시간 [s]
        self.side, self.back = side, back                      # 횡이동, 후진이 잰 속도보다 빠른 배율
        self.t, self.y, self.psi = 0.0, 0.14 - e, math.radians(psi)
        self.trim, self.drift, self.turn, self.off, self.tau = trim, drift, turn, off, tau
        self.pwm, self.v, self.seen = (0, 0, 0), [0.0, 0.0, 0.0], []
        self.delay, self.rng = delay, random.Random(seed)
        self.end = end                                         # 선 끝의 앞뒤 위치 [m]
        self.x, self.cone, self.gap = 0.0, cone, math.inf      # cone = 라바콘 (x, y) [m]

    @staticmethod
    def _table(tab, u):
        a = abs(u)
        for (p0, v0), (p1, v1) in zip(tab, tab[1:]):
            if a <= p1:
                return math.copysign(v0 + (v1 - v0) * (a - p0) / (p1 - p0), u)
        return math.copysign(tab[-1][1], u)

    def drive(self, x, y, w):
        self.pwm = (x, y, w)

    def send(self, p):
        self.pwm = ((p["FL"] + p["FR"] + p["RL"] + p["RR"]) / 4, (-p["FL"] + p["FR"] + p["RL"] - p["RR"]) / 4,
                    (-p["FL"] + p["FR"] - p["RL"] + p["RR"]) / 4)

    def sleep(self, sec):
        end = self.t + sec
        while self.t < end - 1e-9:
            h = min(0.005, end - self.t)
            x, y, w = self.pwm
            if x:
                goal = (self._table(self.FWD, x) * (self.back if x < 0 else 1.0), y / TRIM_Y * self.trim + self.drift[0], w / RUN_W * self.trim + self.drift[1])   # 회전은 12-29 실차 기록에서 잰 반응
            else:
                vy = self._table(self.LAT, y) * self.side
                wz = w / TRIM_W * self.trim + self.twist * vy if y else self._table(self.ROT, w) * self.turn
                goal = (0.0, vy + wz * self.off * (not y), wz)       # off: 회전 중심이 벗어난 거리 [m]
            for i in range(3):
                self.v[i] += (goal[i] - self.v[i]) * min(1.0, h / self.tau)
            self.y += (self.v[0] * math.sin(self.psi) + self.v[1] * math.cos(self.psi)) * h
            self.x += (self.v[0] * math.cos(self.psi) - self.v[1] * math.sin(self.psi)) * h
            self.psi += self.v[2] * h
            self.t += h
            if self.cone:
                self.gap = min(self.gap, sim_cone.gap(self.x, self.y, self.psi, self.cone))
        self.seen.append((self.t, self.y, self.psi, self.x))

    def read(self):
        self.sleep(self.step)
        _, y, psi, x = next((s for s in reversed(self.seen) if s[0] <= self.t - self.delay), self.seen[0])
        if self.end and self.end - x < 0.5:                    # 실제 보정값으로 만든 화면에서 약 47 cm 까지 보임
            return {"ok": False, "y": None, "psi_deg": None}
        if self.cone and 0 < self.cone[0] - x - 0.14 < self.hide and abs(y - 0.14) < 0.05:
            return {"ok": False, "y": None, "psi_deg": None}
        far = self.end and min(2.5, self.end - x + self.rng.gauss(0, 0.02))
        return {"ok": True, "x_far": far, "y": y + self.rng.gauss(0, 0.004), "psi_deg": math.degrees(psi) + self.rng.gauss(0, 0.4),
                "lane_width": 0.58, "lane_mode": "left_only", "cone": sim_cone.see_cone(x, y, psi, +1, self.cone)}


    def look_back(self, _):
        _, y, psi, x = next((s for s in reversed(self.seen) if s[0] <= self.t - self.delay), self.seen[0])
        return sim_cone.see_cone(x, y, psi, -1, self.cone) if self.rng.random() > 0.1 else None


def check():
    starts = [("5 cm 떨어짐", -0.05, 0), ("5 cm 가까움", 0.05, 0), ("왼쪽 6도", 0, 6), ("오른쪽 6도", 0, -6), ("5 cm + 6도", -0.05, 6)]
    cases = [("기본", {}), ("달릴 때 보정이 절반만 먹음", dict(trim=0.5)), ("보정이 1.5배로 먹음", dict(trim=1.5)),
             ("오른쪽 쏠림 1 m 에 10 cm", dict(drift=(-0.015, 0))), ("오른쪽 쏠림 1 m 에 20 cm", dict(drift=(-0.03, 0))),
             ("쏠림 10 cm + 오른쪽으로 틀어짐", dict(drift=(-0.015, -0.05))),
             ("회전 중심 10 cm 벗어남", dict(off=0.10)), ("한 번에 절반만 돎", dict(turn=0.5)),
             ("카메라 지연 0.25초", dict(delay=0.25))]
    bad = {}
    for name, kw in cases:
        print(f"\n== {name}")
        for start, e, psi in starts:
            r, states, tries = None, [], []
            for seed in range(20):
                r = MeasuredRobot(-e, psi, seed=seed, **kw)      # e < 0 : 목표보다 라인에서 멂
                test_gain.to_pwm = FixedPwm(r.drive, lambda: r.drive(0, 0, 0), lambda: r.t, r.sleep)
                rows, reason = test_gain.run(r.read, r.send, driving.LineTracker(speed=V_X), 20, 1.0, lambda: r.t)
                err = abs(0.14 - r.y) * 100, abs(math.degrees(r.psi))
                tries.append((reason == "거리 끝" and err[0] < 3 and err[1] < 5, *err, rows[-1]["t"]))
            good = sum(t[0] for t in tries)
            bad[name] = bad.get(name, 0) + 20 - good
            print(f"  {start:10s} 1 m 주행 성공 {good:2d}/20   끝 오차 최대 {max(t[1] for t in tries):.1f} cm, "
                  f"{max(t[2] for t in tries):.1f}도   평균 {sum(t[3] for t in tries) / 20:.1f}초")
    test_gain.GROW_PSI = 9.0
    print("\n== 1.5 m 앞 선 끝까지 왕복 3번 (전방 카메라만)")
    for name, kw in cases:
        ok, off, ends = 0, [], []
        for seed in range(20):
            r = MeasuredRobot(0.05, 0, seed=seed, end=1.5, **kw)
            test_gain.to_pwm = FixedPwm(r.drive, lambda: r.drive(0, 0, 0), lambda: r.t, r.sleep)
            rows, reason = test_gain.run(r.read, r.send, Shuttle(3.0), 80, 99, lambda: r.t)
            way = [q["vx"] > 0 for q in rows if abs(q["vx"]) > 0.1]
            turns = sum(a != b for a, b in zip(way, way[1:]))
            xs = [s[3] for s in r.seen]
            off.append(max(abs(0.14 - s[1]) for s in r.seen[len(r.seen) // 6:]) * 100)
            ends.append((min(xs), max(xs)))
            ok += reason == "시간 끝" and turns >= 5 and off[-1] < 6 and min(xs) > -0.2 and 1.1 < max(xs) < 1.4
        bad[name + " + 왕복"] = 20 - ok
        print(f"  {name:20s} 성공 {ok:2d}/20   라인 간격 오차 최대 {max(off):.1f} cm   앞뒤 범위 {min(e[0] for e in ends):+.2f} ~ {max(e[1] for e in ends):+.2f} m")
    print("\n실패:", {k: v for k, v in bad.items() if v} or "없음")
    assert not bad["기본"] and not bad["기본 + 왕복"]
    print("OK")


def check_cone():
    """횡 → 종 → 횡으로 라바콘을 피하는 시험. 전진만 하는 것과 왕복하는 것."""
    cases = [("기본", {}), ("횡이동 0.6배 느림", dict(side=0.6)), ("횡이동 1.5배 빠름", dict(side=1.5)),
             ("오른쪽 쏠림 1 m 에 10 cm", dict(drift=(-0.015, 0))), ("쏠림 10 cm + 오른쪽으로 틀어짐", dict(drift=(-0.015, -0.05))),
             ("보정이 1.5배로 먹음", dict(trim=1.5)), ("회전 중심 10 cm 벗어남", dict(off=0.10)), ("카메라 지연 0.25초", dict(delay=0.25)),
             ("후진 15% 빠름", dict(back=1.15)), ("후진 15% 느림", dict(back=0.85)), ("후진 25% 느림", dict(back=0.75))]
    test_gain.GROW_Y, test_gain.GROW_PSI, Shuttle.END = 0.35, 12.0, 0.55
    bad = {}
    for both in (False, True):
        print("\n== 라바콘 피하기:", "2.4 m 선을 90초 왕복" if both else "전진만 2.2 m")
        for name, kw in cases:
            if not both and "back" in kw:
                continue
            ok, gaps, wide, n = 0, [], [], 8 if both else 20
            for seed in range(n):
                r = MeasuredRobot(0, 0, seed=seed, cone=(0.9, 0.24 - 0.03 * (seed % 5)), end=2.4 if both else None, **kw)   # 테이프에서 5 ~ 17 cm
                test_gain.to_pwm = FixedPwm(r.drive, lambda: r.drive(0, 0, 0), lambda: r.t, r.sleep)
                with contextlib.redirect_stdout(io.StringIO()):
                    rows, reason = test_gain.run(r.read, r.send, ConeShuttle(3.0) if both else ConeTracker(), 90, 99 if both else 2.2, lambda: r.t)
                way = [q["vx"] > 0 for q in rows if abs(q["vx"]) > 0.1]
                gaps.append(r.gap * 100)
                wide.append(rows[-1]["t"])
                ok += r.gap > 0 and (reason == "시간 끝" and sum(a != b for a, b in zip(way, way[1:])) >= 3 if both
                                     else reason == "거리 끝" and abs(0.14 - r.y) < 0.04)
            bad[name + (" + 왕복" if both else "")] = n - ok
            print(f"  {name:20s} 성공 {ok:2d}/{n}   틈 {min(gaps):.1f} ~ {max(gaps):.1f} cm   평균 {sum(wide) / n:.1f}초")
    print("\n== 테이프에 붙은 라바콘이 라인을 가림 / 지나간 뒤 뒤에 놓은 라바콘 (후방 카메라)")
    for name, kw in [("35 cm 앞부터 가림", dict(hide=0.35)), ("60 cm 앞부터 가림", dict(hide=0.6)), ("35 cm + 쏠림", dict(hide=0.35, drift=(-0.015, 0))),
                     ("뒤에 놓음", {}), ("뒤에 놓음, 후진 25% 느림", dict(back=0.75)), ("뒤에 놓음, 초당 7번", dict(step=0.14)),
                     ("뒤에 놓음, 카메라 지연 0.3초", dict(delay=0.3)), ("뒤에 놓음, 쏠림", dict(drift=(-0.015, 0)))]:
        ok, gaps, n, late = 0, [], 10, "뒤에" in name
        for seed in range(n):
            y = 0.26 - 0.03 * (seed % 4)
            r = MeasuredRobot(0, 0, seed=seed, cone=None if late else (0.9, y), end=2.4 if late else None, **kw)
            test_gain.to_pwm = FixedPwm(r.drive, lambda: r.drive(0, 0, 0), lambda: r.t, r.sleep)
            trk = ConeShuttle(3.0) if late else ConeTracker()
            trk.look_back = r.look_back

            def read():
                if late and r.cone is None and trk.direction < 0:
                    r.cone = (0.8 + 0.1 * (seed % 5), y)
                return r.read()
            with contextlib.redirect_stdout(io.StringIO()):
                rows, reason = test_gain.run(read, r.send, trk, 60, 99 if late else 2.0, lambda: r.t)
            gaps.append(r.gap * 100)
            ok += r.gap > 0 and (reason == "시간 끝" and trk.direction and max(q["t"] for q in rows if abs(q["vx"]) > 0.1) > 50 if late
                                 else reason == "거리 끝" and abs(0.14 - r.y) < 0.04)
        bad[name] = n - ok
        print(f"  {name:20s} 성공 {ok:2d}/{n}   틈 {min(gaps):.1f} ~ {max(gaps):.1f} cm")
    print("\n라바콘 실패:", {k: v for k, v in bad.items() if v} or "없음")
    assert not bad["기본"] and not bad["기본 + 왕복"]
    print("OK")


def main():
    global PULSE
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--pulse", choices=("turn", "left", "right"))
    ap.add_argument("--ms", type=int, default=round(PULSE * 1000))
    ap.add_argument("--shuttle", type=float, nargs="?", const=6.0)
    ap.add_argument("--end", type=float)
    ap.add_argument("--cone", action="store_true")
    ap.add_argument("--back", action="store_true")
    ap.add_argument("--gap", type=float, default=0.02)
    ap.add_argument("--near", type=float, default=0.30)
    ap.add_argument("--check", nargs="?", const="line", choices=("line", "cone"))
    a, rest = ap.parse_known_args()
    if not 20 <= a.ms <= PULSE_MAX * 1000:
        ap.error(f"--ms 는 20 ~ {PULSE_MAX * 1000:.0f} 사이로")
    PULSE = a.ms / 1000
    if not 0.01 <= a.gap <= 0.05 or not 0.30 <= a.near <= 0.60:
        ap.error("--gap 은 0.01 ~ 0.05, --near 는 0.30 ~ 0.60 [m] 사이로")
    # 라바콘만 살짝 피해 가게 여유를 줄임 (driving.py 는 틈 0.05, 지나간 뒤 0.20 더 감). 끝의 -0.02: 콘 대각선 반폭으로 셈한 자리보다 2 cm 일찍 돌아와도 바닥판(반폭 4 cm)은 지남
    driving.CONE_GAP, driving.PATH_MARGIN, driving.AVOID_DIST, driving.PASS_EXTRA = a.gap, a.gap / 2, a.near, -0.02
    driving.BLIND_X = driving.ROBOT_HALF_L + driving.CONE_HALF + a.near
    if a.cone or a.check == "cone":
        # 제자리 회전은 한 번에 6도쯤 돌아서, 작은 오차까지 맞추려 하면 좌우로 계속 왔다 갔다 함 (12-29 실차)
        driving.A_PSI, driving.B_PSI = math.radians(7), math.radians(3.5)
    if a.check:
        return check() if a.check == "line" else check_cone()
    if a.pulse:
        return pulse_test(a.pulse)
    test_gain.LineTracker = ConeTracker if a.cone else lambda: driving.LineTracker(speed=V_X)
    if a.cone or a.shuttle is not None:
        # 8도까지 틀어져도 제자리 회전으로 고쳐지는 것을 실차에서 확인 (12-28). 라바콘 모드는 라인을 못 본 동안 더 돌 수 있어 늘림
        test_gain.GROW_PSI = 12.0 if a.cone else 9.0
    if a.shuttle is not None:
        if not 0.2 <= a.shuttle <= 6.0 or "--drive" not in rest:
            ap.error("--shuttle 은 0.2 ~ 6.0 [m], --drive 와 함께")
        end = a.end or (0.55 if a.cone else Shuttle.END)
        if not 0.25 <= end <= 1.5:
            ap.error("--end 는 0.25 ~ 1.5 [m]")
        Shuttle.END = end
        test_gain.LineTracker = lambda: (ConeShuttle if a.cone else Shuttle)(a.shuttle)
    if "--drive" in rest:
        from mecanum import drive, stop
        test_gain.to_pwm = FixedPwm(drive, stop)
        driving.PWM_MIN = PWM_X              # test_gain 의 "미측정" 검사 통과용. 이 시험의 PWM 계산에는 안 쓰임
    sys.argv = [sys.argv[0], *rest]
    load_coordinate()
    if a.shuttle is not None:
        use_x_far()
    if a.back and (not a.cone or ("--drive" in rest and a.shuttle is None)):
        ap.error("--back 은 --cone 과 함께, 주행할 때는 --shuttle 도 함께")
    yolo, back = use_cone() if a.cone else None, None
    try:
        if a.back:
            back = BackCamera(yolo)
            if "--drive" not in rest:
                return back_check(back)
            ConeShuttle.look_back = staticmethod(back.cone)
        test_gain.main()
    finally:
        if back:
            back.close()
        if yolo:
            yolo.close()


if __name__ == "__main__":
    main()
