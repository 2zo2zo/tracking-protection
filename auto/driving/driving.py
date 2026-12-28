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
#     cmd, status = tracker.update(front, rear, takeover, resume, guard_cmd, dt)
#     front, rear = 전방·후방 카메라를 각각 coordinate.py 로 처리한 res.robot 그대로.
#     진행 방향의 카메라를 쓴다 (전진 = front, 후진 = rear). 차선 끝 가까이에서 그 카메라가 라인을 놓치면
#     반대쪽 카메라로 옆 위치·헤딩을 재므로 매번 둘 다 넣을 것. 반대쪽이 None 이면 라인을 놓친 곳에서 바로 방향을 바꿈
#     라바콘 회피: front = {**res.robot, "cone": cone.find_cone(...)}  (rear 도 같음. 없거나 못 봤으면 None)
#     if cmd is not None:                                  # None = 방호 중, 방호 명령 사용
#         for wheel, v in to_pwm(cmd).items():             # from mecanum import bot, MOTOR
#             bot.Ctrl_Muto(MOTOR[wheel], v)
#
# 상태
#   DRIVE      종방향 주행 (vx) + 작은 오차는 달리면서 보정 (vy, wz). 차선 끝이면 방향 반전
#   ALIGN_YAW  헤딩 보정 (wz만)
#   ALIGN_LAT  거리 보정 (vy) + 옆으로 가는 동안 헤딩 유지 (wz)
#   AVOID      라바콘이 AVOID_DIST 안 → 전진을 끊고 라인 안쪽으로 비킴 (vy + wz)
#   PASS       비킨 간격을 유지하며 라바콘 옆을 지나감. 다 지나가면 ALIGN_LAT 으로 원래 간격 복귀
#   HOLD       차선 소실, 또는 라바콘을 비킬 자리가 없음(alarm) → 정지
#   YIELD      방호 중 → 명령 None, 방호 횡이동량 적분
#   RETURN     방호 해제 → 따라가던 라인의 d0로 복귀 (안 보이면 방호 횡이동만큼 되돌아가며 찾기)

import math
from dataclasses import dataclass

# ---- 설정 (임시값, 실차 시험으로 조정) ----
FOLLOW_SIDE = +1                     # +1 왼쪽 라인, -1 오른쪽 라인
D0 = 0.15                            # 따라가는 라인(테이프 중심선)과의 목표 간격 [m]
SPEED = 0.15                         # 종방향 속도 [m/s]
A_D, B_D = 0.03, 0.01                # 거리 보정 시작 / 끝 [m]
A_PSI, B_PSI = math.radians(5), math.radians(2)   # 헤딩 보정 시작 / 끝
K_Y, K_PSI = 1.5, 2.0                # P 게인: 횡 [1/s], 요 [1/s]
KI_Y, KI_PSI = 0.4, 0.8              # I 게인: 횡, 요 [1/s^2]. 출렁이지 않게 K^2/4 보다 작게
I_Y_MAX, I_PSI_MAX = 0.06, 0.2       # 적분항 상한 [m/s], [rad/s] = 없앨 수 있는 쏠림의 최대 크기
V_LAT_MAX = 0.15                     # 횡이동 최대 속도 [m/s]
WZ_MAX = 0.8                         # 회전 최대 속도 [rad/s]
ACC_MAX = 0.5                        # vx, vy 변화율 제한 [m/s^2] (0 → 0.15 m/s 에 0.3초)
ALPHA_MAX = 2.0                      # wz 변화율 제한 [rad/s^2]
X_END = 0.80                         # 진행 방향 라인이 이 거리[m]보다 짧게 보이면 차선 끝이 가까움 → 남은 거리를 세기 시작.
                                     # coordinate.py 는 0.35 m 부터 0.3 m 이상 이어져야(약 0.65 m) 차선으로 인정하므로 그보다 커야 함
END_STOP = 0.25                      # 카메라(로봇 앞뒤 끝)에서 차선 끝까지 이만큼 남으면 방향 반전 [m]. 엔코더가 없어 여유를 둠
X_LEARN = 1.5                        # 라인이 이보다 짧게 보이면(coordinate.py 의 상한 1.8 보다 작게) 실제 속도를 배움 [m]
X_SKIP = 0.10                        # 방향을 바꾼 뒤 이만큼은 가속과 카메라 지연 때문에 배우지 않음. 배우는 최소 거리이기도 함 [m]
LOST_SEC = 0.15                      # 차선을 이 시간[s]까지 놓친 것은 직전 명령으로 넘기고, 넘으면 HOLD
END_FRAMES = 5                       # 차선 끝이 가깝다고(또는 아니라고) 보기 위한 연속 프레임 수
V_SEARCH = 0.05                      # 복귀 중 차선을 못 찾을 때 되돌아가는 횡속도 [m/s]
LANE_WIDTH = 0.58                    # lane_width가 없을 때 쓰는 값 (coordinate.LANE_WIDTH)

# ---- 라바콘 회피 (임시값, 실차 시험으로 조정) ----
AVOID_DIST = 0.30                    # 카메라에서 라바콘까지 이 거리[m] 안이면 피하기 시작
CONE_GAP = 0.05                      # 지나갈 때 로봇과 라바콘 사이 틈 [m]
CONE_HALF = 0.057                    # 라바콘 바닥판 8x8 cm 가 비스듬히 놓였을 때의 반폭 [m]
ROBOT_HALF_W, ROBOT_HALF_L = 0.083, 0.105   # 로봇 폭, 길이의 절반 [m] (카메라는 앞뒤 끝에 있다고 봄)
PATH_MARGIN = 0.02                   # 로봇 폭보다 이만큼 더 넓은 길 안의 라바콘만 피함. CONE_GAP 보다 작아야 함 [m]
BLIND_X = ROBOT_HALF_L + CONE_HALF + AVOID_DIST      # 이보다 멀면 카메라에 보인다고 봄. 로봇 중심 기준 [m]
PASS_EXTRA = 0.20                    # 다 지나갔다고 보기 전에 더 가는 거리 [m]. 엔코더가 없어 전진 거리가 틀리는 만큼의 여유
LINE_GAP = 0.02                      # 비킬 때 반대쪽 라인과 남길 틈 [m]
BLOCK_SEC = 1.0                      # 비킬 자리가 없어 멈춘 뒤, 라바콘이 이 시간[s] 동안 안 보이면 다시 주행
KEEP_SEC = 2.0                       # 다가가던 라바콘을 YOLO 가 놓쳐도 이 시간[s] 동안은 위치를 기억
LOOK_SEC = 1.0                       # 방금 지난 라바콘 쪽으로 방향을 바꾼 뒤, 서서 카메라로 찾는 시간 [s]. YOLO 가 두세 번은 돌아야 함

# ---- PWM 변환 (바퀴별 -255~255). 실차에서 측정해서 고칠 것 ----
PWM_MIN = 0                          # 바퀴가 돌기 시작하는 최소 PWM. 미측정(0 = 보정 안 함) → test_pwm.py 로 측정해서 입력
# 아래 셋은 PWM_MIN 위로 더할 PWM (임시값). PWM_MIN 을 정한 뒤 test_speed.py 로 측정해서 입력
PWM_PER_MPS_X = 400.0                # 전진·후진 1 m/s 당
PWM_PER_MPS_Y = 400.0                # 횡이동 1 m/s 당 (롤러가 미끄러져 전진과 다름)
PWM_PER_RADPS = 16.0                 # 회전 1 rad/s 당. 너무 크면 좌우로 크게 흔들리다 돌고, 작으면 헤딩 보정에서 모터가 안 움직임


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


def _deadband(v):
    """바퀴 하나의 PWM 에 데드밴드 보정: 0 은 0 그대로, 나머지는 PWM_MIN 만큼 밀어 올림."""
    if abs(v) < 1:
        return 0
    return int(math.copysign(min(255, PWM_MIN + abs(v)), v))


def to_pwm(cmd):
    """DriveCommand(m/s, rad/s) → 바퀴별 PWM {"FL", "FR", "RL", "RR"} (-255~255).

    바퀴로 나누는 식은 mecanum.drive() 와 같다. 데드밴드는 바퀴마다 생기므로
    나눈 뒤에 보정해야 해서 mecanum.drive() 대신 여기서 계산한다.
    """
    vx, vy, wz = cmd.vx * PWM_PER_MPS_X, cmd.vy * PWM_PER_MPS_Y, cmd.wz * PWM_PER_RADPS
    return {"FL": _deadband(vx - vy - wz), "FR": _deadband(vx + vy + wz),
            "RL": _deadband(vx + vy - wz), "RR": _deadband(vx - vy + wz)}


def from_rear(robot):
    """후방 카메라의 res.robot → 로봇 기준. 뒤를 보므로 좌우(y, 라바콘 dy)만 뒤집히고, 헤딩 부호는 같다."""
    if not robot:
        return robot
    y, cone = robot.get("y"), robot.get("cone")          # 라인을 놓친 프레임에도 라바콘은 있을 수 있음
    return {**robot, "y": None if y is None else -y, "cone": cone and {**cone, "dy": -cone["dy"]}}


class LineTracker:
    def __init__(self, follow_side=FOLLOW_SIDE, d0=D0, speed=SPEED):
        self.side = follow_side
        self.d0 = d0
        self.speed = speed
        self.state = "DRIVE"
        self.direction = +1          # +1 전진, -1 후진
        self.alarm = False           # 복귀 실패로 멈췄을 때 True (차선 다시 보이면 해제)
        self._lost = math.inf        # 차선을 마지막으로 본 뒤 지난 시간 [s]
        self._end_count = 0
        self._left = None            # 차선 끝까지 남은 거리 [m], 진행 방향 카메라 기준. None = 아직 멂
        self._learn = [None, 0.0]    # 배우기 시작한 때의 x_far, 그 뒤(시작 전이면 방향을 바꾼 뒤) 명령한 거리 [m]
        self._scale = 1.5            # 실제로 간 거리 / 명령한 거리. 배우기 전에는 빨리 간다고 보고 일찍 돎. 방향을 바꿔도 이어서 씀
        self._guard_dy = 0.0         # 방호 중 누적 횡이동 [m] (명령값 적분 — 슬립만큼 오차)
        self._search_dy = 0.0        # 복귀 중 되돌아간 횡이동 [m]
        self._y = None               # 로봇의 옆 위치 추정 [m]. 측정값의 좌우 라인 착각을 가려내는 용도
        self._avoiding = False       # 라바콘을 피하는 중 (AVOID, PASS). HOLD, YIELD 를 거쳐도 유지
        self._goal = 0.0             # 피하는 동안의 목표 옆 위치 y [m]
        self._cone_x = None          # 마지막으로 피한 라바콘의 앞뒤 위치, 로봇 중심 기준 [m], 정면 + (명령값 적분)
        self._ahead = None           # 다가가는 중인 라바콘 [남은 거리 m, 옆 위치 y m, 안 보인 시간 s]
        self._look = 0.0             # 방향을 바꾼 뒤 서서 라바콘을 찾을 남은 시간 [s]
        self._blocked = 0.0          # 비킬 자리가 없어 멈춰 있을 남은 시간 [s]
        self._prev = DriveCommand()  # 직전에 내보낸 명령 (변화율 제한용)
        self._i = {}                 # (상태, 방향)별 적분항 [횡 m/s, 요 rad/s]
        self._i_key = None           # 지금 쌓고 있는 (상태, 방향)

    # ------------------------------------------------------------------
    def update(self, front, rear=None, takeover=False, resume=False,
               guard_cmd=(0.0, 0.0), dt=0.033):
        robot = self._fix_side(self._pick(front, from_rear(rear)))
        cmd, status = self._decide(robot, takeover, resume, guard_cmd, dt)
        if self.state in ("HOLD", "YIELD"):  # 다시 시작할 때 보정 상태의 적분항을 새로 쌓게
            self._i_key = None
        if cmd is None:                      # 방호 중: 모터를 넘겼으므로 돌아올 때 0 부터 시작
            self._prev = DriveCommand()
            self._move(guard_cmd[0] * dt, guard_cmd[1] * dt)
            return None, status
        if self.state == "HOLD":             # HOLD 는 안전 정지라 제한 없이 바로 0
            self._y = None                   # 멈춘 동안 사람이 옮길 수 있으므로 위치 추정을 버림
        else:
            cmd = self._ramp(cmd, dt)
        self._move(cmd.vx * dt, cmd.vy * dt)
        if self.state == "RETURN":
            self._search_dy += cmd.vy * dt   # 실제로 내보낸 명령만큼 되돌아간 것으로 계산
        self._prev = cmd
        return cmd, status

    def _pick(self, front, rear):
        """진행 방향의 카메라. 차선 끝 가까이에서 라인을 놓쳤으면 반대쪽 카메라의 옆 위치·헤딩을 대신 쓴다."""
        ahead, behind = (front, rear) if self.direction > 0 else (rear, front)
        if self._left is None or (ahead and ahead.get("ok")) or not (behind and behind.get("ok")):
            return ahead
        return {**behind, "x_far": None, "cone": (ahead or {}).get("cone")}     # 차선 끝과 라바콘은 진행 방향 것만

    def _move(self, dx, dy):
        if self._left is not None:
            self._left -= self.direction * dx * self._scale
        self._learn[1] += self.direction * dx
        if self._y is not None:
            self._y += dy
        if self._cone_x is not None:
            self._cone_x -= dx
        if self._ahead:
            self._ahead[0] -= self.direction * dx

    def _fix_side(self, robot):
        """라인 바깥에서는 한쪽 라인만 보여 coordinate.py 가 왼쪽·오른쪽을 착각할 수 있고, 그러면 y 가
        차선 폭만큼 틀린다. 지금까지 움직인 양으로 추정한 위치와 가장 가까운 쪽으로 바로잡는다."""
        if not robot or not robot.get("ok") or robot.get("y") is None:
            return robot
        y, w = robot["y"], robot.get("lane_width") or LANE_WIDTH
        if self._y is not None and robot.get("lane_mode") != "both":     # 두 라인이 다 보이면 착각하지 않음
            y += w * round((self._y - y) / w)
        self._y = y
        return {**robot, "y": y}

    def _ramp(self, cmd, dt):
        """직전 명령에서 한 프레임에 바뀔 수 있는 양을 제한."""
        dt = min(dt, 0.1)                    # 프레임이 밀려도 한 번에 크게 뛰지 않게
        p, a, w = self._prev, ACC_MAX * dt, ALPHA_MAX * dt
        return DriveCommand(p.vx + _clamp(cmd.vx - p.vx, a),
                            p.vy + _clamp(cmd.vy - p.vy, a),
                            p.wz + _clamp(cmd.wz - p.wz, w))

    def _pi(self, e, psi, dt):
        """거리·헤딩 오차 → (횡속도, wz). 적분항이 바퀴 편차 같은 일정한 쏠림을 상쇄한다."""
        key = ("DRIVE" if self.state == "PASS" else self.state, self.direction)     # PASS 도 주행이라 배운 쏠림을 같이 씀
        if key != self._i_key:
            self._i_key = key
            if key[0] != "DRIVE":            # 보정 상태는 매번 0 부터. DRIVE 는 방향별로 배운 쏠림을 기억
                self._i[key] = [0.0, 0.0]
        i = self._i.setdefault(key, [0.0, 0.0])
        dt = min(dt, 0.1)
        if abs(K_Y * e) < V_LAT_MAX:         # 출력이 이미 상한이면 쌓지 않음 (와인드업 방지)
            i[0] = _clamp(i[0] + KI_Y * e * dt, I_Y_MAX)
        if abs(K_PSI * psi) < WZ_MAX:
            i[1] = _clamp(i[1] - KI_PSI * psi * dt, I_PSI_MAX)
        return (_clamp(K_Y * e + i[0], V_LAT_MAX),
                _clamp(-K_PSI * psi + i[1], WZ_MAX))

    def _decide(self, robot, takeover, resume, guard_cmd, dt):
        """상태를 정하고 변화율 제한 전의 목표 명령을 돌려준다."""
        lane_ok = bool(robot) and bool(robot.get("ok")) \
            and robot.get("y") is not None and robot.get("psi_deg") is not None
        returned = False
        self._lost = 0.0 if lane_ok else self._lost + dt
        self._blocked = max(0.0, self._blocked - dt)

        # ① 방호가 제어권을 가짐 (resume = mode 3 은 takeover 도 True 이므로 제외)
        if takeover and not resume:
            if self.state != "YIELD":
                self.state, self._guard_dy = "YIELD", 0.0
            self._guard_dy += guard_cmd[1] * dt
            return None, self._status(lane_ok, False)

        # ② 방호 해제 → 복귀 시작 (resume 프레임을 놓쳐도 takeover 가 꺼지면 복귀)
        if self.state == "YIELD":
            self.state, self._search_dy = "RETURN", 0.0

        # 잠깐 놓친 프레임은 직전 명령 유지 (한 프레임 인식 실패마다 급정지하지 않게)
        if not lane_ok and self._lost <= LOST_SEC and self.state != "HOLD":
            return self._prev, self._status(False, False)

        if self.state == "RETURN":
            cmd, returned = self._return(robot, lane_ok, dt)
            return cmd, self._status(lane_ok, returned)

        # ③ 차선 소실 → 정지
        if not lane_ok:
            self.state, self._end_count = "HOLD", 0
            if self._left is not None:                 # 끝 가까이에서 두 카메라 모두 놓침 → 더 가지 않고 돌아감
                self._turn()
            return DriveCommand(), self._status(False, False)
        self.alarm = False

        y, psi, W = self._read(robot)
        self._watch_cone(self._remember(robot.get("cone"), y, dt), y, W)
        if self._look > 0:                             # 방향을 바꾼 직후: 보이면 평소대로, 끝까지 안 보이면 사각지대에 있다고 봄
            cone = robot.get("cone")                   # 더 멀리 보이는 것은 방금 지난 라바콘이 아님
            found = self._avoiding or (cone and (cone["dist"] or 0) < AVOID_DIST + 2 * PASS_EXTRA)
            self._look = 0.0 if found else self._look - dt
            if self._look <= 0 and not found:
                self._assume_blind()
        if self._blocked > 0:                          # 라바콘을 비킬 자리가 없음 → 정지 + 경고
            self.state, self.alarm, self._end_count = "HOLD", True, 0
            return DriveCommand(), self._status(True, False)
        e = (self._goal if self._avoiding else self.side * (W / 2 - self.d0)) - y      # y0 - y

        # ④ 상태 바꾸기 (시작은 A, 끝은 B 로 나눠 경계에서 떨지 않게)
        if self._avoiding:
            close = abs(e) < B_D and abs(psi) < B_PSI
            far = abs(e) > A_D or abs(psi) > A_PSI
            self.state = "PASS" if close or (self.state == "PASS" and not far) else "AVOID"
        elif self.state in ("DRIVE", "HOLD", "AVOID", "PASS"):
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
        if self.state in ("DRIVE", "PASS"):
            self._check_end(robot.get("x_far"))
        vy, wz = self._pi(e, psi, dt)
        if self.state == "ALIGN_YAW":
            return DriveCommand(0, 0, wz), self._status(True, False)
        if self.state in ("ALIGN_LAT", "AVOID"):
            return DriveCommand(0, vy, wz), self._status(True, False)    # 옆으로 가는 동안 헤딩 유지
        # DRIVE, PASS: 달리면서 미세 보정. |e| <= A_D, |psi| <= A_PSI 라 보정량도 작다.
        # 메카넘은 vy, wz 가 vx 와 독립이라 후진할 때도 부호가 같다.
        vx = 0.0 if self._look > 0 else self.direction * self.speed
        return DriveCommand(vx, vy, wz), self._status(True, False)

    # ------------------------------------------------------------------
    def _remember(self, cone, y, dt):
        """YOLO 가 라바콘을 놓친 프레임에는, 마지막으로 본 위치에서 움직인 만큼 뺀 값을 대신 돌려준다."""
        if cone:
            self._ahead = [cone["dist"], y + cone["dy"], 0.0] if cone["dist"] is not None else None
        elif self._ahead:
            self._ahead[2] += dt
            if self._avoiding or self._ahead[2] > KEEP_SEC:
                self._ahead = None
            else:
                return {"dist": max(0.0, self._ahead[0]), "dy": self._ahead[1] - y}
        return cone

    def _watch_cone(self, cone, y, W):
        """라바콘을 보고 피할지(_avoiding), 어디로 비킬지(_goal), 못 비키는지(_blocked) 정한다."""
        edge = ROBOT_HALF_L + CONE_HALF                 # 라바콘이 카메라 바로 앞에 있을 때의 앞뒤 거리
        side_gap = ROBOT_HALF_W + CONE_HALF             # 라바콘이 옆면에 닿을 때의 옆 거리
        off, dist = (abs(cone["dy"]), cone["dist"]) if cone else (math.inf, None)     # dist None = 가까워서 거리 모름
        if self._avoiding:
            if off < side_gap + CONE_GAP + 0.05 and (dist or 0) < 2 * AVOID_DIST:     # 비킨 뒤에도 보이면 위치를 고침
                self._cone_x = self.direction * (max(self.direction * self._cone_x, edge) if dist is None else edge + dist)
            if self.direction * self._cone_x < -(edge + PASS_EXTRA):
                self._avoiding = False                  # 다 지나감
        if off > side_gap + PATH_MARGIN or (dist or 0) > AVOID_DIST:
            return                                      # 못 봤거나, 지나갈 길 밖이거나, 아직 멂
        # 라인 안쪽을 - 로 놓고 계산 (왼쪽 라인이면 오른쪽으로 비킴)
        goal = self.side * (y + cone["dy"]) - (side_gap + CONE_GAP)
        limit = -(W / 2 - ROBOT_HALF_W - LINE_GAP)
        if goal < limit - PATH_MARGIN:                  # 틈을 조금 줄여도 비킬 자리가 없음
            self._blocked, self._avoiding = BLOCK_SEC, False
            return
        goal = min(max(goal, limit), W / 2 - self.d0)
        if self._avoiding:
            goal = min(goal, self.side * self._goal)    # 피하는 중에는 라인 쪽으로 되돌아가지 않음
        else:                                           # 거리를 모르면 멀다고 보고 더 길게 지나감
            self._cone_x = self.direction * (edge + (AVOID_DIST if dist is None else dist))
        self._avoiding, self._goal = True, self.side * goal

    def _return(self, robot, lane_ok, dt):
        if not lane_ok:
            # 방호 때 움직인 횡이동만큼 반대로 천천히 되돌아가며 차선을 찾음
            remaining = -self._guard_dy - self._search_dy
            if abs(remaining) > 0.005:
                return DriveCommand(0, math.copysign(V_SEARCH, remaining), 0), False
            self.state, self.alarm = "HOLD", True       # 다 되돌아가도 차선 없음
            return DriveCommand(), False

        y, psi, W = self._read(robot)
        # 피하던 라바콘이 아직 옆에 있고 로봇이 그 안쪽에 있으면, 비킨 위치로 돌아가서 이어서 지나간다
        # ponytail: 방호로 라바콘 바깥쪽에 가 있었으면 바로 복귀하므로 부딪힐 수 있음. 필요하면 앞뒤로 비킨 뒤 복귀하게
        if self._avoiding and (abs(self._cone_x) > ROBOT_HALF_L + CONE_HALF + PASS_EXTRA
                               or self.side * (y - self._goal) > CONE_GAP):
            self._avoiding = False
        e = (self._goal if self._avoiding else self.side * (W / 2 - self.d0)) - y
        if abs(e) < B_D and abs(psi) < B_PSI:
            self.state, self.alarm, self._end_count = "DRIVE", False, 0
            return DriveCommand(), True
        v_lat, wz = self._pi(e, psi, dt)                # 라인 법선 방향 + 동시에 요 정렬
        return DriveCommand(-v_lat * math.sin(psi), v_lat * math.cos(psi), wz), False

    def _check_end(self, x_far):
        """라인이 X_END 보다 짧게 보이면 남은 거리를 세기 시작하고, END_STOP 까지 가면 방향을 바꾼다.
        라인이 보이는 동안은 잰 값을, 안 보이면 움직인 만큼 뺀 값을 쓴다. 엔코더가 없어 명령한 거리와
        실제 거리가 다르므로, 라인이 보이는 동안 x_far 가 줄어든 양과 비교해 그 비율(_scale)을 배워 둔다."""
        if x_far is not None:
            start, gone = self._learn
            if x_far < X_LEARN and (gone > X_SKIP if start is None else x_far > start):
                self._learn = [x_far, 0.0]
            elif start is not None and gone > X_SKIP:
                self._scale = max(0.5, min(2.0, (start - x_far) / gone))
            near = x_far < X_END
            self._end_count = self._end_count + 1 if near == (self._left is None) else 0
            if self._end_count >= END_FRAMES:
                self._end_count, self._left = 0, x_far if near else None
            elif near and self._left is not None:
                self._left = x_far
        if self._left is not None and self._left <= END_STOP:
            self._turn()

    def _turn(self):
        self.direction *= -1
        self._end_count, self._left, self._learn, self._ahead = 0, None, [None, 0.0], None
        # 지나는 중이거나 방금 지나친 라바콘은 이제 진행 방향 카메라의 사각지대에 있을 수 있고,
        # 계산한 위치는 엔코더가 없어 틀릴 수 있다. 비킨 채면 그대로 다시 지나가고, 라인에 돌아왔으면 서서 찾아본다
        if self._avoiding:
            self._assume_blind()
        elif self._cone_x is not None and 0 < self.direction * self._cone_x < BLIND_X + PASS_EXTRA:
            self._look = LOOK_SEC

    def _assume_blind(self):
        """라바콘이 사각지대의 가장 먼 끝에 있다고 보고 피함 (더 멀면 카메라에 보여서 고쳐짐)"""
        self._avoiding, self._cone_x = True, self.direction * BLIND_X

    @staticmethod
    def _read(robot):
        return robot["y"], math.radians(robot["psi_deg"]), robot.get("lane_width") or LANE_WIDTH

    def _status(self, lane_ok, returned):
        return DriveStatus(self.state, self.direction, returned, lane_ok, self.alarm)
