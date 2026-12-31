# 막은 뒤 후진 (BACK, LINE): 모드 2의 라인 추적으로 바퀴를 움직여 왼쪽 테이프를 따라 끝까지 간 뒤, 오른쪽으로 옮겨 차선 가운데에 섬 (CENTER). cutin.py의 back_wheels()가 씀
#
# auto/driving/driving.py(김주형)를 그대로 베껴 온 것 (2026-12-31). 원본을 고쳐도 여기는 안 바뀜.
# 새로 쓴 것은 맨 아래 "끼어들기에 연결"의 BackDrive뿐이고, with_late와 from_rear_end는 auto/driving/auto_drive.py에서 베낌.
# 좌표: y 차선 가운데가 0·왼쪽 +, 각도 왼쪽(반시계) +, 명령 vx 앞 +·vy 왼쪽 +·wz 반시계 +

import math
import time
from dataclasses import dataclass, field

from .config import CENTER_LINE, LINE_MIN, REAR_BACK, REAR_RIGHT

# ---- 설정 (임시값, 실차 시험으로 조정) ----
FOLLOW_SIDE = +1                     # +1 왼쪽 라인, -1 오른쪽 라인
D0 = 0.15                            # 따라가는 라인(테이프 중심선)과의 목표 간격 [m]
SPEED = 0.2166                       # 종방향 속도 [m/s] = 전진 PWM 10 의 실제 속도 (속도표 0.19 x 1.14)
A_D, B_D = 0.045, 0.01               # 거리 보정 시작 / 끝 [m]
B_D_RUN = 0.025                      # LineTracker 의 끝 [m]. 남은 것은 달리면서 맞춤 (실차: 마지막 1~2 cm 를 서서 맞추느라 1~2초씩 멈춤)
B_D_CONE = 0.015                     # 비키기를 끝내는 기준 [m]. 더 좁히면 마지막 1 cm 를 서서 맞추느라 몇 초씩 걸림 (실차)
A_D_CONE = 0.03                      # 라바콘을 피하는 동안의 거리 보정 시작 [m]
A_PSI, B_PSI = math.radians(7), math.radians(3.5)   # 헤딩 보정 시작 / 끝. 제자리 회전은 한 번에 5~6도 돌아서 더 좁히면 좌우로 왔다 갔다 함 (실차)
K_Y, K_PSI = 1.5, 2.0                # P 게인: 횡 [1/s], 요 [1/s]
KI_Y, KI_PSI = 0.4, 0.8              # I 게인: 횡, 요 [1/s^2]. 출렁이지 않게 K^2/4 보다 작게
I_Y_MAX, I_PSI_MAX = 0.06, 0.2       # 적분항 상한 [m/s], [rad/s] = 없앨 수 있는 쏠림의 최대 크기
V_LAT_MAX = 0.15                     # 횡이동 최대 속도 [m/s]
WZ_MAX = 0.8                         # 회전 최대 속도 [rad/s]
ACC_MAX = 0.5                        # vx, vy 변화율 제한 [m/s^2] (0 → 0.15 m/s 에 0.3초)
ALPHA_MAX = 2.0                      # wz 변화율 제한 [rad/s^2]
X_END = 0.80                         # 진행 방향 라인이 이 거리[m]보다 짧게 보이면 차선 끝이 가까움 → 남은 거리를 세기 시작.
                                     # coordinate.py 는 보통 0.3 m 이상 이어져야 차선으로 인정하므로 (가까운 바닥은 화면 밖이라 약 0.65 m) 그보다 커야 함
END_STOP = 0.30                      # 카메라(로봇 앞뒤 끝)에서 차선 끝까지 이만큼 남으면 방향 반전 [m]. 엔코더가 없어 여유를 둠
X_LEARN = 1.5                        # 라인이 이보다 짧게 보이면(coordinate.py 의 상한 1.8 보다 작게) 실제 속도를 배움 [m]
X_SKIP = 0.10                        # 방향을 바꾼 뒤 이만큼은 가속과 카메라 지연 때문에 배우지 않음. 배우는 최소 거리이기도 함 [m]
LOST_SEC = 0.15                      # 차선을 이 시간[s]까지 놓친 것은 직전 명령으로 넘기고, 넘으면 HOLD
END_FRAMES = 5                       # 차선 끝이 가깝다고(또는 아니라고) 보기 위한 연속 프레임 수
V_SEARCH = 0.05                      # 복귀 중 차선을 못 찾을 때 되돌아가는 횡속도 [m/s]
LANE_WIDTH = 0.58                    # lane_width가 없을 때 쓰는 값 (coordinate.LANE_WIDTH)

# ---- 라바콘 회피 (임시값, 실차 시험으로 조정) ----
AVOID_DIST = 0.30                    # 카메라에서 라바콘까지 이 거리[m] 안이면 피하기 시작
CONE_GAP = 0.03                      # 지나갈 때 로봇과 라바콘 사이 틈 [m]
CONE_HALF = 0.057                    # 라바콘 바닥판 8x8 cm 가 비스듬히 놓였을 때의 반폭 [m]
ROBOT_HALF_W, ROBOT_HALF_L = 0.083, 0.105   # 로봇 폭, 길이의 절반 [m] (카메라는 앞뒤 끝에 있다고 봄)
GAP_LATE = 0.10                      # 화면이 0.2초보다 늦으면, 더 늦은 1초당 틈을 이만큼 (지나가는 거리는 그 두 배) 넓힘 [m/s]. 옆을 지나며 흔들리는 것을 늦게 알아챔
PATH_MARGIN = 0.015                   # 로봇 폭보다 이만큼 더 넓은 길 안의 라바콘만 피함. CONE_GAP 보다 작아야 함 [m]
BLIND_X = ROBOT_HALF_L + CONE_HALF + AVOID_DIST      # 이보다 멀면 카메라에 보인다고 봄. 로봇 중심 기준 [m]
PASS_EXTRA = -0.02                   # 다 지나갔다고 보기 전에 더 가는 거리 [m]. 라바콘 대각선 반폭으로 셈하므로 2 cm 일러도 바닥판(반폭 4 cm)은 지남
PASS_BACK = 0.07                     # 후진할 때의 값. 후진 속도는 재지 않아 여유를 더 둠
LOOK_MORE = 0.40                     # 방향을 바꾼 직후, AVOID_DIST 보다 이만큼 먼 것까지는 방금 지난 라바콘으로 봄 [m]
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
# 위의 식은 LineCore 와 가상 로봇 시험에만 쓴다. LineTracker 는 아래의 실측한 고정 PWM 을 쓴다

# ---- LineTracker: 실차에서 정한 값 (2026-12-23 ~ 29) ----
PWM_X, PWM_BACK, PWM_Y = 10, 16, 12  # 전진, 후진, 횡이동. 이보다 작으면 바퀴가 안 돌거나 제각각 돎
PWM_W, PWM_W_MIN = 40, 10            # 제자리 회전 (짧게 끊을 때). 50 ms 에는 40 이 필요하지만 화면이 느려 더 길게 돌면 지나치므로, 돈 양을 보고 이 사이에서 조절
SPEED_X = ((0, 0), (4.9, 0), (5, .128), (7, .15), (10, .19), (14, .225), (20, .265))   # 전진 PWM → 속도 [m/s] 실측. 후진은 같다고 봄 (미측정)
FASTER = 1.14                        # 자로 다시 잰 속도(PWM 17 에 0.28 m/s) / 위의 표
V_Y, V_SIDE = 0.15, 0.083            # 이어서 / 끊어서 횡이동할 때의 속도 [m/s]
SPEED_W = ((0, 0), (10, 1.47), (14, 1.80), (20, 2.12), (50, 2.67))    # 제자리 회전 PWM → [rad/s]. 14 까지 실차 실측, 그 위는 팀 속도표 (실차에서 40 으로 50 ms 에 5~6도)
PWM_Y_KICK, SIDE_MIN = 16, 0.20      # 옆으로 가기 시작할 때와 끊어 갈 때의 PWM, 이어서 갈 때 최소한 미는 시간 [s]. 12 로 0.13초 밀면 73% 는 안 움직임 (실차 기록)
SIDE_TWIST = 2.3                     # 왼쪽으로 가면 오른쪽으로 (오른쪽이면 왼쪽으로) 초당 7도쯤 도는 것을 미리 막는 회전 PWM (12-29, 30 실차 기록)
FAST = 0.075                         # 횡속도 명령이 이보다 크면(약 5 cm 넘게 남음) 끊지 않고 이어서 옆으로 감 [m/s]
TRIM = 6                             # 달리면서 바퀴별로 줄 수 있는 최대 PWM 보정
TRIM_Y, TRIM_W, RUN_W = 80.0, 16.0, 30.0            # 1 m/s 당 횡 보정, 1 rad/s 당 회전 보정 PWM (옆으로 갈 때, 달릴 때)
KICK, KICK_SEC = 20, 0.1             # 출발하거나 방향을 바꿀 때 네 바퀴를 같은 세기로 잠깐 밀어 줌 (제각각 돌기 시작해 헤딩이 틀어지는 것 방지)
PULSE, PULSE_MAX, SIDE_MAX = 0.05, 0.15, 0.25       # 끊어 움직이는 최소 시간, 회전의 최대, 횡이동의 최대 [s]
REST = 0.30                          # 끊어 움직인 뒤 카메라가 새 위치를 볼 때까지 쉬는 시간 [s]
STUCK, PUSH, PUSH_MAX = 0.7, 3, 9    # 옆으로 가라고 했는데 이 시간 [s] 동안 1 cm 도 안 움직이면 횡 PWM 을 3씩, 최대 9 올림
LEAN_MAX, LEARN = 5.0, 30            # 비스듬히 가는 것을 상쇄하려고 틀어 둘 헤딩의 상한 [도], 배우는 빠르기 [도/(m s)]
GONE_X, GONE_Y = 0.90, 0.30          # 라바콘 옆에서 라인을 못 본 채 가는 최대 거리 (앞뒤, 옆) [m]
MOTOR_LAG = 0.08                     # 바퀴 속도가 따라오는 시간 [s] (가정, 미측정). 멈출 때 밀려 나가는 거리까지 셈
CAM_DELAY = 0.15                     # 화면이 찍히고 나서 여기까지 오는 시간 [s] (가정, 미측정). 그동안 더 간 만큼 라바콘과 차선 끝을 가깝게 봄
BACK_EARLY, BACK_WIDE = 0.10, 0.03   # 후방에서 라바콘을 찾지 않을 때, 기억한 위치보다 더 일찍 비키는 거리와 더 넓히는 틈 [m]


@dataclass
class DriveCommand:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    pwm: dict = field(default=None, compare=False, repr=False)      # 바퀴별 PWM (LineTracker 가 채움)


@dataclass
class DriveStatus:
    state: str
    direction: int
    returned: bool
    lane_ok: bool
    alarm: bool


def _clamp(v, lim):
    return max(-lim, min(lim, v))


def _table(tab, u):
    for (p0, v0), (p1, v1) in zip(tab, tab[1:]):
        if u <= p1:
            return v0 + (v1 - v0) * (u - p0) / (p1 - p0)
    return tab[-1][1]


def _deadband(v):
    """바퀴 하나의 PWM 에 데드밴드 보정: 0 은 0 그대로, 나머지는 PWM_MIN 만큼 밀어 올림."""
    if abs(v) < 1:
        return 0
    return int(math.copysign(min(255, PWM_MIN + abs(v)), v))


def to_pwm(cmd):
    """DriveCommand(m/s, rad/s) → 바퀴별 PWM {"FL", "FR", "RL", "RR"} (-255~255).

    바퀴로 나누는 식은 mecanum.drive() 와 같다. 데드밴드는 바퀴마다 생기므로
    나눈 뒤에 보정해야 해서 mecanum.drive() 대신 여기서 계산한다.
    LineTracker 가 만든 명령이면 실측한 고정 PWM 이 이미 들어 있으므로 그대로 돌려준다.
    """
    if cmd.pwm is not None:
        return dict(cmd.pwm)
    vx, vy, wz = cmd.vx * PWM_PER_MPS_X, cmd.vy * PWM_PER_MPS_Y, cmd.wz * PWM_PER_RADPS
    return {"FL": _deadband(vx - vy - wz), "FR": _deadband(vx + vy + wz),
            "RL": _deadband(vx + vy - wz), "RR": _deadband(vx - vy + wz)}


def from_rear(robot):
    """후방 카메라의 res.robot → 로봇 기준. 뒤를 보므로 좌우(y, 라바콘 dy)만 뒤집히고, 헤딩 부호는 같다."""
    if not robot:
        return robot
    y, cone = robot.get("y"), robot.get("cone")          # 라인을 놓친 프레임에도 라바콘은 있을 수 있음
    return {**robot, "y": None if y is None else -y, "cone": cone and {**cone, "dy": -cone["dy"]}}


class LineCore:
    """상태 머신. 실차 주행에는 아래의 LineTracker 를 쓴다."""
    def __init__(self, follow_side=FOLLOW_SIDE, d0=D0, speed=SPEED):
        self.side = follow_side
        self.d0 = d0
        self.speed = speed
        self.a_d, self.b_d, self.b_psi = A_D, B_D, B_PSI     # 거리 보정을 시작 / 끝내는 기준 [m], 헤딩 보정을 끝내는 기준 [rad]
        self.gap = CONE_GAP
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
        return {**behind, "opposite": True, "x_far": None, "cone": (ahead or {}).get("cone")}     # 차선 끝과 라바콘은 진행 방향 것만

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
            found = self._avoiding or (cone and (cone["dist"] or 0) < AVOID_DIST + LOOK_MORE)
            self._look = 0.0 if found else self._look - dt
            if self._look <= 0 and not found:
                self._assume_blind()
        if self._blocked > 0:                          # 라바콘을 비킬 자리가 없음 → 정지 + 경고
            self.state, self.alarm, self._end_count = "HOLD", True, 0
            return DriveCommand(), self._status(True, False)
        e = (self._goal if self._avoiding else self.side * (W / 2 - self.d0)) - y      # y0 - y

        # ④ 상태 바꾸기 (시작은 A, 끝은 B 로 나눠 경계에서 떨지 않게)
        if self._avoiding:
            close = abs(e) < B_D_CONE and abs(psi) < self.b_psi
            far = abs(e) > self.a_d or abs(psi) > A_PSI
            self.state = "PASS" if close or (self.state == "PASS" and not far) else "AVOID"
        elif self.state in ("DRIVE", "HOLD", "AVOID", "PASS"):
            if abs(psi) > A_PSI:
                self.state = "ALIGN_YAW"
            elif abs(e) > self.a_d:
                self.state = "ALIGN_LAT"
            else:
                self.state = "DRIVE"
        elif self.state == "ALIGN_YAW" and abs(psi) < self.b_psi:
            self.state = "ALIGN_LAT" if abs(e) > self.a_d else "DRIVE"
        elif self.state == "ALIGN_LAT":
            if abs(psi) > A_PSI:
                self.state = "ALIGN_YAW"
            elif abs(e) < self.b_d:
                self.state = "DRIVE"

        # ⑤ 상태별 명령
        if self.state in ("DRIVE", "PASS"):
            self._check_end(robot.get("x_far"))
        vy, wz = self._pi(e, psi, dt)
        if self.state == "ALIGN_YAW":
            return DriveCommand(0, 0, wz), self._status(True, False)
        if self.state in ("ALIGN_LAT", "AVOID"):
            return DriveCommand(0, vy, wz), self._status(True, False)    # 옆으로 가는 동안 헤딩 유지
        # DRIVE, PASS: 달리면서 미세 보정. |e| <= a_d, |psi| <= A_PSI 라 보정량도 작다.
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
            if self.direction * self._cone_x < -(edge + (PASS_EXTRA if self.direction > 0 else PASS_BACK) + 2 * (self.gap - CONE_GAP)):
                self._avoiding = False                  # 다 지나감
        if off > side_gap + PATH_MARGIN or (dist or 0) > AVOID_DIST:
            return                                      # 못 봤거나, 지나갈 길 밖이거나, 아직 멂
        # 라인 안쪽을 - 로 놓고 계산 (왼쪽 라인이면 오른쪽으로 비킴)
        goal = self.side * (y + cone["dy"]) - (side_gap + self.gap)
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
        if abs(e) < B_D and abs(psi) < self.b_psi:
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


class LineTracker(LineCore):
    """LineCore 에 실차에서 나온 문제를 고친 것을 더한 것. AUTO 모드(auto_drive.py)가 쓴다.
      PWM      실측한 고정 PWM. 멈춰서 맞출 때는 짧게 움직이고 쉬기를 반복 (느리게 돌거나 옆으로 가는 것이 안 되므로)
      쏠림     비스듬히 가는 만큼 몸을 몇 도 틀어 둠. 달리면서 배움
      라인     라바콘에 가려 안 보이면, 움직인 양으로 옆 위치를 이어서 계산해 피하고 돌아옴
      라바콘   본 위치를 기억해 두고, 후방에서 찾지 못해도 후진할 때 비켜 감. 라바콘에 가린 곳을 차선 끝으로 보지 않음
    ponytail: 위치는 PWM 별 실측 속도로 어림한다 (엔코더 없음). 앞쪽 차선 끝에 올 때마다 다시 맞춘다"""
    EDGE = ROBOT_HALF_L + CONE_HALF          # 라바콘이 카메라 바로 앞에 있을 때의 앞뒤 거리 [m]

    def __init__(self, follow_side=FOLLOW_SIDE, d0=D0, speed=SPEED):
        super().__init__(follow_side, d0, speed)
        self.b_d = B_D_RUN
        self._v = {1: speed, -1: FASTER * _table(SPEED_X, PWM_BACK)}     # 실제로 보낸 평균 PWM 의 속도 [m/s] (전진, 후진)
        # 바퀴
        self._way, self._kick = 0, 0.0       # 달리는 방향(0 = 멈춤), 밀어 줄 남은 시간 [s]
        self._pulse, self._rest = None, 0.0  # 끊어 움직이는 중인 [바퀴 PWM, 남은 시간, 횡속도], 쉴 남은 시간 [s]
        self._run = 0.0                      # 이어서 옆으로 간 시간, 방향이 부호 [s]
        self._turning = False                # 마지막으로 끊어 움직인 것이 회전인지
        self._debt, self._carry = [0.0, 0.0], [0.0, 0.0]     # 아직 못 움직인 양 [m, rad], 정수 PWM 으로 못 낸 나머지 (횡, 회전)
        self._spin, self._spun = None, None  # 지금 쓰는 회전 PWM, 직전에 회전을 시작할 때의 헤딩 [도]
        self._vy, self._mark, self._push = 0.0, None, 0      # 지금 내보내는 횡속도 [m/s], 멈췄는지 보는 기준 [위치, 시간], 올린 횡 PWM
        self._clock, self._odo, self._late = 0.0, 0.0, CAM_DELAY       # 시각 [s], 앞뒤로 간 양의 합 [m], 화면이 늦은 시간 [s]
        self._timed = False                  # 늦은 시간을 한 번이라도 쟀는지
        self._path = [(0.0, 0.0, 0.0)]       # 최근의 (시각, _odo, _moved)
        # 라인
        self._moved = 0.0                    # 옆으로 움직인 양의 합, 왼쪽 + [m]
        self._base = []                      # 최근 5번 라인을 봤을 때의 (옆 위치 - _moved)
        self._seen_y, self._psi = None, None # 이번 프레임에 카메라로 잰 옆 위치 [m], 맞추려는 헤딩까지 남은 각도 [도]
        self._gone, self._lost_at = [0.0, 0.0], 0.0          # 라인을 못 본 채 간 거리 (앞뒤, 옆), 놓쳤을 때의 _moved
        self._back = False                   # 라바콘을 지났고 아직 라인으로 돌아가지 못함
        self._hold = 0.0                     # 멈춰 있은 시간 [s]
        self._ends = []                      # 최근 3번 본 라인의 먼 끝까지의 거리 [m] (라바콘에 가린 것은 뺌)
        self._lean = {1: 0.0, -1: None}      # 방향별로 틀어 둘 헤딩 [도]. 후진은 처음에 전진에서 배운 값으로 시작
        # 라바콘. 앞뒤 위치는 출발한 곳이 0, 처음의 정면이 +
        self._x_pwm, self._vx = 0.0, 0.0     # 지금 내보내는 앞뒤 평균 PWM, 그때의 실제 속도 [m/s]
        self._pos, self._front, self._trip = 0.0, None, 0    # 지금 위치, 앞쪽 끝의 위치 [m], 방향을 바꾼 횟수
        self._cones = []                     # 기억한 라바콘 [앞뒤 위치, 옆 위치, 마지막으로 본 때의 _trip]
        self._looks = []                     # 최근 5번 본 라바콘 (앞뒤 위치, 옆 위치). 3번 비슷한 곳에서 봐야 기억함
        self._near, self._near_age = None, 0.0               # 진행 방향 카메라로 마지막에 본 라바콘 (앞뒤 위치, 옆 위치), 그 뒤 지난 시간 [s]
        self._rear_eye = False               # 후방에서도 라바콘을 찾아 주는지 (한 번이라도 들어왔는지)

    # ------------------------------------------------------------------
    def update(self, front, rear=None, takeover=False, resume=False, guard_cmd=(0.0, 0.0), dt=0.033):
        self._moved += self._vy * min(dt, 0.3)               # 직전 명령으로 지금까지 움직인 양
        v = math.copysign(FASTER * _table(SPEED_X, abs(self._x_pwm)), self._x_pwm)
        k = math.exp(-dt / MOTOR_LAG)
        self._advance(v * dt + (self._vx - v) * MOTOR_LAG * (1 - k))
        self._vx = v + (self._vx - v) * k
        self._clock += dt
        self._path = [p for p in self._path if p[0] > self._clock - 2.0] + [(self._clock, self._odo, self._moved)]
        self.b_psi = min(0.9 * A_PSI, max(B_PSI, 0.6 * 1.34 * min(dt, 0.3)))      # 화면이 느리면 한 번에 더 많이 돌므로 그만큼 일찍 끝냄
        cmd, st = super().update(front, rear, takeover, resume, guard_cmd, dt)
        self._hold = self._hold + dt if self.state == "HOLD" else 0.0
        if self._hold > 1.0:                 # 오래 멈춘 동안에는 사람이 옮겼을 수 있음
            self._base, self._cones, self._looks, self._near, self._back = [], [], [], None, False
        if cmd is None:                      # 방호 중
            self._advance(guard_cmd[0] * dt)
            self._moved += guard_cmd[1] * dt
            self._stand()
            self._x_pwm = 0.0
            return None, st
        pwm = self._wheels(cmd, dt)
        self._x_pwm = sum(pwm.values()) / 4
        return DriveCommand(cmd.vx, cmd.vy, cmd.wz, pwm), st

    def _fix_side(self, robot):
        """화면이 찍힌 뒤 움직인 만큼을 넣어 지금 위치로 고친다. 안 그러면 늦게 보이는 만큼 지나친다 (실차: 출발할 때 왼쪽 바퀴가 선 밖으로 빠짐)."""
        robot = super()._fix_side(robot)
        if not robot or not robot.get("ok") or robot.get("y") is None:
            return robot
        late = min(1.0, robot.get("late", CAM_DELAY))
        self._late += (0.2 if self._timed else 1.0) * (late - self._late)      # 화면마다 들쭉날쭉해서 고르게. 처음에는 잰 값 그대로
        self._timed = True
        self.gap = CONE_GAP + GAP_LATE * max(0.0, self._late - 0.2)
        dx, dy = self._since(self._late)
        self._y, far, cone = robot["y"] + dy, robot.get("x_far"), robot.get("cone")
        if cone:                             # 라바콘은 라인보다 먼저 찍힌 화면에서 찾은 것일 수 있음
            cx, cy = self._since(min(1.0, cone.get("late", self._late)))
            cone = {**cone, "dist": None if cone["dist"] is None else max(0.0, cone["dist"] - self.direction * cx), "dy": cone["dy"] - cy}
        return {**robot, "y": self._y, "cone": cone, "x_far": None if far is None else far - self.direction * dx}

    def _since(self, late):
        """late 초 전부터 지금까지 움직인 양 (앞뒤, 옆) [m]."""
        out = []
        for i, t in ((1, self._clock - late), (2, self._clock - late - MOTOR_LAG)):       # 앞뒤(_odo)에는 모터가 늦는 것이 이미 들어 있음
            a = max((p for p in self._path if p[0] <= t), default=self._path[0])
            b = min((p for p in self._path if p[0] > t), default=a)
            k = min(1.0, max(0.0, (t - a[0]) / (b[0] - a[0]))) if b[0] > a[0] else 0.0
            out.append(self._path[-1][i] - a[i] - k * (b[i] - a[i]))
        return out

    def _move(self, dx, dy):                 # 앞뒤는 명령이 아니라 실제로 보낸 PWM 으로 셈 (_advance)
        super()._move(0.0, dy)

    def _advance(self, dx):
        super()._move(dx, 0.0)
        self._pos += dx
        self._odo += dx
        self._gone[0] += abs(dx)

    def _decide(self, robot, takeover, resume, guard_cmd, dt):
        ok = bool(robot and robot.get("ok")) and robot.get("y") is not None and robot.get("psi_deg") is not None
        self._seen_y, self._psi = robot["y"] if ok else None, None
        self._near_age += dt
        if self._near_age > KEEP_SEC and not self._avoiding:
            self._near = None
        if ok:
            self._base = (self._base + [robot["y"] - self._moved])[-5:]
            self._gone, self._lost_at = [0.0, 0.0], self._moved
        else:
            self._gone[1] = abs(self._moved - self._lost_at)
        self.speed, was = self._v[self.direction], self._avoiding
        if (takeover and not resume) or self.state in ("YIELD", "RETURN"):
            self._back = False
            return super()._decide(robot, takeover, resume, guard_cmd, dt)

        use, memo, goal = robot, None, self._goal
        if ok:
            self._notice(robot)
            use = self._steer(robot, dt)
            cone = robot.get("cone")
            if use.get("x_far") is not None and self._hides(cone, robot["x_far"]):
                use["x_far"] = None
            self._ends = (self._ends + [use.get("x_far") or 9.0])[-3:]
            if not cone and not was and self.direction < 0:
                memo = self._ahead_cone()
                if memo:
                    early, wide = (0.0, 0.0) if self._rear_eye else (BACK_EARLY, BACK_WIDE)
                    use["cone"] = {"dist": max(0.0, self._far(memo) - early), "dy": memo[1] - self.side * wide - robot["y"]}
            if was:                          # 라바콘에서 더 멀어진 것은 안전하므로 멈춰서 맞추지 않고, 달리면서 조금씩 되돌림
                far = B_D / 2 if self.state == "AVOID" else 0.028
                if self.side * (goal - robot["y"]) > far:
                    self._goal = robot["y"] + self.side * far
        elif self._left is None and len(self._ends) == 3 and max(self._ends) < X_END:
            self._left = self._ends[-1]      # 끝 가까이에서 멈춰 맞추다 놓침 → 반대쪽 카메라로 이어 감 (안 보이면 돌아섬)
        elif robot is not None and self._base:       # None = 카메라가 끊김 → 이어서 가지 않고 정지
            use, memo = self._blind(robot, was, dt)
        self.a_d, near = A_D_CONE if self._avoiding else A_D, self._goal
        cmd, st = super()._decide(use, takeover, resume, guard_cmd, dt)
        if self._goal == near:
            self._goal = goal
        if memo and self._avoiding and not was:
            self._cone_x = memo[0] - self._pos
        if was and not self._avoiding and self.state != "HOLD":
            self._back = True
        elif ok and self.state == "DRIVE":
            self._back = False
        st.lane_ok = ok
        return cmd, st

    # ---- 라인 ---------------------------------------------------------
    def _home(self, robot):
        return self.side * ((robot.get("lane_width") or LANE_WIDTH) / 2 - self.d0)

    def _steer(self, robot, dt):
        """배워 둔 만큼 몸을 틀고 가도록 헤딩을 고쳐 돌려준다. 바퀴별 횡 보정은 PWM 1 에 초당 0.15 cm 밖에 안 들어서 (실차)."""
        d, turn = self.direction, 0.0
        if self._lean[d] is None:            # 처음 후진: 전진에서 배운 값으로 시작
            self._lean[d] = self._lean[-d]
        e = self._home(robot) - robot["y"]
        if self.state == "DRIVE" and not self._avoiding and abs(e) < 0.06 and not robot.get("opposite"):     # 라바콘 옆에서는 배운 만큼만
            if abs(self._prev.vx) > 0.1:
                self._lean[d] = _clamp(self._lean[d] + d * LEARN * e * min(dt, 0.1), LEAN_MAX)
            turn = d * _clamp(100 * e, 2.5)  # 벗어난 쪽의 반대로 조금 더 틂
        self._psi = robot["psi_deg"] - self._lean[d] - turn
        return {**robot, "psi_deg": self._psi}

    def _blind(self, robot, was, dt):
        """라인이 안 보일 때. 라바콘 때문이면 움직인 양으로 계산한 위치를 넣어 이어 가고, 아니면 그대로(→ 정지)."""
        y = sorted(self._base)[len(self._base) // 2] + self._moved
        e, cone = self._home(robot) - y, None
        if was or self._back:
            if self._gone[0] >= GONE_X or self._gone[1] >= GONE_Y or not (was or abs(e) > self.b_d):
                return robot, None
            if was and self.state == "PASS":
                y = self._goal               # 지나가는 동안은 배워 둔 쏠림 보정만으로 똑바로
                if self._left is None and self._lost + dt > LOST_SEC and self.direction * self._cone_x < self.EDGE - 0.05:
                    self._left = END_STOP + 0.10     # 카메라가 라바콘을 지났는데도 안 보임 = 가려진 것이 아니라 차선이 끝남
            elif not was:
                self.state = "ALIGN_LAT"     # 앞으로 가지 않고 옆으로만 돌아가며 찾음
        else:                                # 테이프에 붙은 라바콘이 그 너머의 라인을 가림 → 기억한 위치로 바로 피하기 시작
            cone = self._near if self._near and -0.05 < self._far(self._near) < 0.8 else self._ahead_cone()
            if self._lost + dt <= LOST_SEC or not cone or self._far(cone) > 0.8 \
                    or abs(cone[1] - y) > ROBOT_HALF_W + CONE_HALF + PATH_MARGIN:
                return robot, None
        return {"ok": True, "y": y, "psi_deg": 0.0, "lane_mode": "both", "x_far": None,
                "cone": cone and {"dist": max(0.0, min(self._far(cone), AVOID_DIST)), "dy": cone[1] - y}}, cone

    # ---- 라바콘 -------------------------------------------------------
    def _far(self, cone):
        """진행 방향 카메라에서 라바콘까지 [m]. 음수면 옆이나 뒤."""
        return self.direction * (cone[0] - self._pos) - self.EDGE

    def _ahead_cone(self):
        return min((c for c in self._cones if self._far(c) > -0.05), key=self._far, default=None)

    def _notice(self, robot):
        """본 라바콘의 위치를 기억한다. 한두 번 잘못 본 것은 기억하지 않는다 (실차: 콘 없이 두 번 멈춤)."""
        cone = robot.get("cone")
        if self.direction > 0:               # 앞을 보며 지나왔는데 이번에 못 본 것은 치운 것
            self._cones = [c for c in self._cones if c[2] == self._trip or self._far(c) > -2 * self.EDGE]
        if not cone:
            return
        self._rear_eye |= self.direction < 0
        dist = cone["dist"]
        spot = self._pos + self.direction * (self.EDGE + (0.25 if dist is None else dist)), robot["y"] + cone["dy"]
        if dist is not None or self._near is None:
            self._near, self._near_age = spot, 0.0
        if dist is None:
            return
        self._looks = (self._looks + [spot])[-5:]
        same = [q for q in self._looks if math.dist(q, spot) < 0.12]
        old = min(self._cones, key=lambda c: abs(c[0] - spot[0]), default=None)
        if old and abs(old[0] - spot[0]) < 0.4:
            mid = [sorted(v)[len(same) // 2] for v in zip(*same)]
            if len(same) >= 3 or old[2] == self._trip:
                old[:] = [*mid, self._trip]
        elif len(same) >= 3:
            self._cones.append([*(sorted(v)[len(same) // 2] for v in zip(*same)), self._trip])

    def _hides(self, cone, x_far):
        """라바콘이 라인을 가려 짧게 보이는 것인지. 차선 끝으로 착각하지 않게 (실차: 1 m 만 왕복)."""
        if cone and cone["dist"] is None:
            return True
        spots = [self._far(c) for c in (*self._cones, self._near) if c]
        return x_far is not None and any(d > -0.05 and x_far < d + 0.35 for d in spots)

    def _turn(self):
        if self.direction > 0:               # 앞쪽 끝은 늘 같은 곳이므로 위치를 다시 맞추고, 이번에 본 라바콘도 같이 옮김
            end = self._pos + max(0.0, (self._left or 0.0) - END_STOP)     # 라인을 놓쳐 일찍 돌아섰으면 남은 거리를 더한 곳이 끝
            if self._front is None or abs(self._front - end) > 0.5:
                self._front = end
            shift = self._front - end
            self._pos += shift
            for c in self._cones:
                if c[2] == self._trip:
                    c[0] += shift
        super()._turn()
        self._trip, self._near, self._looks, self._ends = self._trip + 1, None, [], []
        if self._ahead_cone():               # 어디 있는지 알므로 서서 찾지 않음
            self._look = 0.0

    # ---- 바퀴 ---------------------------------------------------------
    def _stand(self):
        self._way, self._pulse, self._vy, self._run, self._debt, self._carry = 0, None, 0.0, 0.0, [0.0, 0.0], [0.0, 0.0]

    def _wait(self, dt):                     # 회전한 것이 화면에 다 보일 때까지. 짧게 돌면 도는 양이 들쭉날쭉해서 계산으로 넣지 않음
        return max(REST, self._late + MOTOR_LAG) + 1.5 * dt

    def _wheels(self, cmd, dt):
        """명령 → 바퀴 PWM. 다음 프레임까지 그대로 나간다고 보고 정한다."""
        zero = dict.fromkeys(("FL", "FR", "RL", "RR"), 0)
        if cmd == DriveCommand():
            self._stand()
            return zero
        if abs(cmd.vx) > SPEED / 2:
            if self._way == 0 and self._turning and (self._pulse or self._rest > 0):       # 회전이 화면에 다 보일 때까지 서 있음. 바로 출발하면 넘어간 것을 늦게 알아 좌우로 흔들림
                self._rest, self._pulse = self._wait(dt) if self._pulse else self._rest - dt, None
                return zero
            way = 1 if cmd.vx > 0 else -1
            self._spun = None
            if way != self._way:
                self._stand()
                self._way, self._kick, self._mark, self._push = way, KICK_SEC, None, 0
            if self._kick > dt / 2:
                self._kick -= dt
                return dict.fromkeys(zero, way * KICK)
            return self._trim(cmd)
        self._way, self._carry = 0, [0.0, 0.0]
        self._unstick(cmd, dt)
        if self._pulse:                      # 끊어 움직이는 중: 남은 시간이 반 프레임을 넘으면 한 프레임 더
            self._pulse[1] -= dt
            if self._pulse[1] > dt / 2:
                return self._pulse[0]
            slow = self._turning or self.side * self._vy > 0           # 선 쪽으로 간 것도 화면에 다 보일 때까지 기다림. 어림보다 빨리 갔으면 다음에 선을 넘음
            self._pulse, self._vy, self._rest = None, 0.0, self._wait(dt) if slow else REST
        elif self._rest > 0:
            self._rest -= dt
        self._vy, run = 0.0, self._run if self._run * cmd.vy > 0 else 0.0
        self._run = 0.0
        if (abs(cmd.vy) > FAST or 0 < abs(run) < SIDE_MIN - dt / 2) and abs(cmd.wz) < K_PSI * math.radians(7):
            self._run = run + math.copysign(dt, cmd.vy)
            self._debt, self._turning = [0.0, 0.0], False
            self._rest = self._wait(dt) if self.side * cmd.vy > 0 else REST        # 멈춘 뒤 한 번 쉬며 화면이 따라오게 함
            self._vy = math.copysign(V_Y, cmd.vy)
            return self._side((PWM_Y_KICK if abs(run) < KICK_SEC else PWM_Y) + self._push, cmd.vy, _clamp(2 * cmd.wz * TRIM_W, 4.0))
        return self._align(cmd, dt) or zero

    def _side(self, pwm, way, w=0.0):
        """옆으로 가는 바퀴 PWM. 몸이 도는 것을 미리 막고, 약한 바퀴도 pwm 아래로 내려가지 않게 한다."""
        w = round(w + math.copysign(SIDE_TWIST, way))
        return self._mix(0, math.copysign(pwm + abs(w), way), w)

    @staticmethod
    def _mix(x, y, w):
        return {"FL": int(x - y - w), "FR": int(x + y + w), "RL": int(x + y - w), "RR": int(x - y + w)}

    def _trim(self, cmd):
        """달리면서 보정. 회전이 먼저, 횡은 남는 만큼만. 한쪽을 늦추면 바퀴가 멈추므로 다른 쪽을 세게 한다."""
        w = _clamp(cmd.wz * RUN_W, TRIM)
        y = _clamp(cmd.vy * TRIM_Y, TRIM - abs(w))
        out = []
        for i, want in enumerate((y, w)):
            self._carry[i] += want
            out.append(round(self._carry[i]))
            self._carry[i] -= out[i]
        y, w = out
        x = (PWM_X if cmd.vx > 0 else PWM_BACK) + abs(y) + abs(w)
        self._v[self._way] += (FASTER * _table(SPEED_X, x) - self._v[self._way]) * 0.2      # 보정하느라 평균 PWM 이 커지면 더 빨리 감
        return self._mix(self._way * x, y, w)

    def _unstick(self, cmd, dt):
        if self._seen_y is None or abs(cmd.vy) <= K_Y * B_D:
            return
        if self._mark is None or abs(self._seen_y - self._mark[0]) > 0.01:
            self._mark = [self._seen_y, 0.0]
        self._mark[1] += dt
        if self._mark[1] > STUCK:
            self._mark, self._push = None, min(PUSH_MAX, self._push + PUSH)

    def _align(self, cmd, dt):
        """멈춰서 맞추기: 못 움직인 양이 쌓이면 짧게 움직이고 쉰다. 끝내는 기준 안의 작은 오차에는 움직이지 않음."""
        for i, (v, dead) in enumerate(((cmd.vy, K_Y * B_D), (cmd.wz, K_PSI * B_PSI))):
            self._debt[i] = self._debt[i] + v * dt if abs(v) > dead else 0.0
        if self._rest > 0:
            return None
        y, w = self._debt
        if abs(w) >= 0.067:                  # 회전 먼저. 쌓인 양이 남은 각도보다 클 수 있어 그 80% 까지만
            pwm = self._spin_pwm(dt)
            self._turning = True
            turn = min(abs(w), 0.8 * math.radians(abs(self._psi))) if self._psi is not None else abs(w)
            sec = max(PULSE, min(PULSE_MAX, turn / _table(SPEED_W, pwm)))
            self._pulse = [self._mix(0, 0, math.copysign(pwm, w)), sec]
        elif abs(y) / V_Y >= PULSE:          # 조금씩 여러 번 가면 느려서 남은 거리의 70% 를 한 번에 감
            self._turning = False
            sec = max(min(abs(y) / V_Y, PULSE_MAX), min(SIDE_MAX, 0.7 * abs(cmd.vy) / K_Y / V_Y))
            self._pulse, self._vy = [self._side(PWM_Y_KICK + self._push, y), sec], math.copysign(V_SIDE, y)
        else:
            return None
        self._debt = [0.0, 0.0]
        return self._pulse[0]

    def _spin_pwm(self, dt):
        """직전 회전에서 거의 안 돌았으면 세게, 반대로 넘어갔으면 약하게."""
        if self._spin is None:
            self._spin = PWM_W if dt < 0.08 else 25      # 20 으로는 절반이 안 돎 (12-30 실차 기록)
        elif self._spun is not None and self._psi is not None:
            if abs(self._psi - self._spun) < 1.5:
                self._spin = min(PWM_W, self._spin + 5)
            elif self._psi * self._spun < 0 and abs(self._psi) > math.degrees(B_PSI):
                self._spin = max(PWM_W_MIN, round(self._spin * 0.7))
        self._spun = self._psi
        return self._spin


# ---- 끼어들기에 연결 ---------------------------------------------------
CAM_INSIDE = 0.10      # 카메라가 찍어서 넘겨줄 때까지 늦는 시간 [s] (가정, 미측정)
STALE = 0.4            # 보고 있는 카메라의 새 화면이 이 시간 동안 없으면 정지 [s]


def with_late(robot, now):
    """찍은 시각(shot)이 있으면 지금까지 늦은 시간(late)을 넣는다. 라바콘은 따로 찍힌 화면에서 찾은 것이라 따로 센다."""
    if not robot or not robot.get("shot"):
        return robot
    c = robot["cone"]
    return {**robot, "late": now - robot["shot"] + CAM_INSIDE, "cone": c and {**c, "late": now - c.get("shot", robot["shot"]) + CAM_INSIDE}}


def from_rear_end(robot):
    """후방 값의 기준을 보정의 0점에서 로봇 뒤끝의 가운데로 옮김."""
    if robot is None:
        return None
    y, x_far, c = robot["y"], robot["x_far"], robot["cone"]
    if c:
        c = {**c, "dist": None if c["dist"] is None else max(0.0, c["dist"] - REAR_BACK), "dy": c["dy"] + REAR_RIGHT}
    return {**robot, "cone": c, "y": None if y is None else y - REAR_RIGHT, "x_far": None if x_far is None else x_far - REAR_BACK}


class BackDrive:
    def __init__(self):
        self.reset()

    def reset(self):
        """후진 시작 준비. 후진하지 않는 동안 계속 부름."""
        self.tracker = LineTracker(d0=LINE_MIN)      # 왼쪽 테이프에서 LINE_MIN 안쪽
        self.tracker.direction = -1
        self.centering = self.arrived = False
        self.values, self.t, self.last = [0] * 4, None, time.monotonic()

    def center(self):
        """후진 끝 → 전방 카메라를 보며 옆으로만 옮겨 차선 가운데로."""
        self.reset()
        self.tracker, self.centering = LineTracker(d0=CENTER_LINE), True

    @property
    def done(self):
        """후진: 테이프 끝까지 와서 추적기가 앞으로 돌아서려고 하는지. 가운데로 옮기는 중: 가운데에 섰는지."""
        return self.arrived if self.centering else self.tracker.direction > 0

    def step(self, front, rear, stop=False):
        """front, rear = lane_robot() 결과. 모터값 4개 (좌전, 좌후, 우전, 우후)를 돌려줌. stop = 끼어들기가 멈추라고 하는 중 (뒤에 사람 등)."""
        now = time.monotonic()
        front, rear = (with_late(r, now) for r in (front, from_rear_end(rear)))
        if self.centering:                           # 옆으로만 가므로 앞의 라바콘은 안 봄
            front = front and {**front, "cone": None}
        eye = front if self.centering else rear
        new = eye is not None and eye["t"] != self.t and now - eye["t"] < STALE
        if new or now - self.last >= STALE:          # 새 화면마다 한 번. 끊기면 차선을 놓친 것으로 → 정지
            cmd, st = self.tracker.update(*((front, rear) if new else (None, None)), takeover=stop, dt=now - self.last)
            pwm = to_pwm(cmd) if cmd is not None else {}
            self.values, self.last = [pwm.get(w, 0) for w in ("FL", "RL", "FR", "RR")], now
            if new:
                self.t = eye["t"]
            self.arrived = self.centering and not stop and st.lane_ok and st.state == "DRIVE"      # 다 옮겨서 달리려고 함
        return [0] * 4 if stop or self.done else self.values
