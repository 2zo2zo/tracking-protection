# 김주형 : 자리 복귀

# 12.17 최초 생성

# driving.py — 모드 2 라인 추적 (종방향 왕복 주행 + 헤딩·거리 보정 + 방호 후 복귀)
#
# 하드웨어·카메라 import 없음 → PC에서 그대로 시험 가능 (fake_input.py).
# 좌표 규약은 coordinate.py를 따름:
#   y   = 차선 중앙에서 로봇까지 옆 거리 [m], 왼쪽 +
#   psi = 차선 대비 헤딩 오차, 왼쪽(반시계) +   (입력은 psi_deg)
#   명령 vx 정면 +, vy 왼쪽 +, wz 반시계 +   [m/s, m/s, rad/s]
#
# 쓰는 법
#     tracker = LineTracker()                              # 왼쪽 라인, d0 = 0.15 m
#     cmd, status = tracker.update(res.robot, rear_x_far, takeover, resume, guard_cmd, dt)
#     if cmd is not None: mecanum.drive(*to_pwm(cmd))      # None = 방호 중, 방호 명령 사용
#
# 상태
#   DRIVE      종방향 주행 (vx만). 차선 끝이면 방향 반전
#   ALIGN_YAW  헤딩 보정 (wz만)
#   ALIGN_LAT  거리 보정 (vy만)
#   HOLD       차선 소실 → 정지
#   YIELD      방호 중 → 명령 None, 방호 횡이동량 적분
#   RETURN     방호 해제 → 가장 가까운 라인의 d0로 복귀 (안 보이면 방호 횡이동만큼 되돌아가며 찾기)

import math
from dataclasses import dataclass

# ---- 설정 (임시값, 실차 시험으로 조정) ----
FOLLOW_SIDE = +1                     # +1 왼쪽 라인, -1 오른쪽 라인
D0 = 0.15                            # 따라가는 라인(테이프 중심선)과의 목표 간격 [m]
SPEED = 0.15                         # 종방향 속도 [m/s]
A_D, B_D = 0.03, 0.01                # 거리 보정 시작 / 끝 [m]
A_PSI, B_PSI = math.radians(5), math.radians(2)   # 헤딩 보정 시작 / 끝
K_Y, K_PSI = 1.5, 2.0                # 횡 게인 [1/s], 요 게인 [1/s]
V_LAT_MAX = 0.15                     # 횡이동 최대 속도 [m/s]
WZ_MAX = 0.8                         # 회전 최대 속도 [rad/s]
X_END = 0.50                         # 진행 방향 라인이 이 거리[m]보다 짧게 보이면 차선 끝
END_FRAMES = 5                       # 차선 끝으로 보기 위한 연속 프레임 수
V_SEARCH = 0.05                      # 복귀 중 차선을 못 찾을 때 되돌아가는 횡속도 [m/s]
LANE_WIDTH = 0.58                    # lane_width가 없을 때 쓰는 값 (coordinate.LANE_WIDTH)

# ---- PWM 변환 (mecanum.drive 입력 -255~255). 줄자·스톱워치로 측정해서 고칠 것 ----
PWM_PER_MPS = 400.0                  # 1 m/s 에 해당하는 PWM
PWM_PER_RADPS = 120.0                # 1 rad/s 에 해당하는 PWM


@dataclass
class DriveCommand:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


@dataclass
class DriveStatus:
    state: str
    direction: int
    returned: bool
    lane_ok: bool
    alarm: bool


def _clamp(v, lim):
    return max(-lim, min(lim, v))


def to_pwm(cmd):
    """DriveCommand(m/s, rad/s) → mecanum.drive(vx, vy, wz) 인자 (PWM)."""
    return (cmd.vx * PWM_PER_MPS, cmd.vy * PWM_PER_MPS, cmd.wz * PWM_PER_RADPS)


class LineTracker:
    def __init__(self, follow_side=FOLLOW_SIDE, d0=D0, speed=SPEED):
        self.side = follow_side
        self.d0 = d0
        self.speed = speed
        self.state = "DRIVE"
        self.direction = +1          # +1 전진, -1 후진
        self.alarm = False           # 복귀 실패로 멈췄을 때 True (차선 다시 보이면 해제)
        self._end_count = 0
        self._guard_dy = 0.0         # 방호 중 누적 횡이동 [m] (명령값 적분 — 슬립만큼 오차)
        self._search_dy = 0.0        # 복귀 중 되돌아간 횡이동 [m]
        self._return_side = None

    # ------------------------------------------------------------------
    def update(self, robot, rear_x_far=None, takeover=False, resume=False,
               guard_cmd=(0.0, 0.0), dt=0.033):
        lane_ok = bool(robot) and bool(robot.get("ok")) \
            and robot.get("y") is not None and robot.get("psi_deg") is not None
        returned = False

        # ① 방호가 제어권을 가짐 (resume = mode 3 은 takeover 도 True 이므로 제외)
        if takeover and not resume:
            if self.state != "YIELD":
                self.state, self._guard_dy = "YIELD", 0.0
            self._guard_dy += guard_cmd[1] * dt
            return None, self._status(lane_ok, False)

        # ② 방호 해제 → 복귀 시작 (resume 프레임을 놓쳐도 takeover 가 꺼지면 복귀)
        if self.state == "YIELD":
            self.state, self._search_dy, self._return_side = "RETURN", 0.0, None

        if self.state == "RETURN":
            cmd, returned = self._return(robot, lane_ok, dt)
            return cmd, self._status(lane_ok, returned)

        # ③ 차선 소실 → 정지
        if not lane_ok:
            self.state, self._end_count = "HOLD", 0
            return DriveCommand(), self._status(False, False)
        self.alarm = False

        y, psi, W = self._read(robot)
        e = self.side * (W / 2 - self.d0) - y          # y0 - y

        # ④ 상태 바꾸기 (시작은 A, 끝은 B 로 나눠 경계에서 떨지 않게)
        if self.state in ("DRIVE", "HOLD"):
            if abs(psi) > A_PSI:
                self.state = "ALIGN_YAW"
            elif abs(e) > A_D:
                self.state = "ALIGN_LAT"
            else:
                self.state = "DRIVE"
        elif self.state == "ALIGN_YAW" and abs(psi) < B_PSI:
            self.state = "ALIGN_LAT" if abs(e) > A_D else "DRIVE"
        elif self.state == "ALIGN_LAT":
            if abs(psi) > A_PSI:
                self.state = "ALIGN_YAW"
            elif abs(e) < B_D:
                self.state = "DRIVE"

        # ⑤ 상태별 명령
        if self.state == "ALIGN_YAW":
            return DriveCommand(0, 0, _clamp(-K_PSI * psi, WZ_MAX)), self._status(True, False)
        if self.state == "ALIGN_LAT":
            return DriveCommand(0, _clamp(K_Y * e, V_LAT_MAX), 0), self._status(True, False)

        self._check_end(robot.get("x_far") if self.direction > 0 else rear_x_far)
        return DriveCommand(self.direction * self.speed, 0, 0), self._status(True, False)

    # ------------------------------------------------------------------
    def _return(self, robot, lane_ok, dt):
        if not lane_ok:
            # 방호 때 움직인 횡이동만큼 반대로 천천히 되돌아가며 차선을 찾음
            remaining = -self._guard_dy - self._search_dy
            if abs(remaining) > 0.005:
                vy = math.copysign(V_SEARCH, remaining)
                self._search_dy += vy * dt
                return DriveCommand(0, vy, 0), False
            self.state, self.alarm = "HOLD", True       # 다 되돌아가도 차선 없음
            return DriveCommand(), False

        y, psi, W = self._read(robot)
        if self._return_side is None:                   # 진입 순간 가장 가까운 라인 고정
            self._return_side = (1 if y >= 0 else -1) if abs(y) > 0.02 else self.side
            self.side = self._return_side
        e = self.side * (W / 2 - self.d0) - y
        if abs(e) < B_D and abs(psi) < B_PSI:
            self.state, self.alarm, self._end_count = "DRIVE", False, 0
            return DriveCommand(), True
        v_lat = _clamp(K_Y * e, V_LAT_MAX)              # 라인 법선 방향 + 동시에 요 정렬
        return DriveCommand(-v_lat * math.sin(psi), v_lat * math.cos(psi),
                            _clamp(-K_PSI * psi, WZ_MAX)), False

    def _check_end(self, x_far):
        self._end_count = self._end_count + 1 if (x_far is not None and x_far < X_END) else 0
        if self._end_count >= END_FRAMES:
            self.direction *= -1
            self._end_count = 0

    @staticmethod
    def _read(robot):
        return robot["y"], math.radians(robot["psi_deg"]), robot.get("lane_width") or LANE_WIDTH

    def _status(self, lane_ok, returned):
        return DriveStatus(self.state, self.direction, returned, lane_ok, self.alarm)
