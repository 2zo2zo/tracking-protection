# 김예은 : 끼어들기

# 12.17 최초 생성
# 12.18 코드 작성
# 12.21 문서 기반 검토 및 수정
# 12.22 초음파 센서 + 칼만 필터 통한 작업자 추적 기능 구현

# 좌표: 차량 좌표계(coordinate.py), x = 앞쪽 +, y = 차선 중앙선 0, 왼쪽 +. 로봇·작업자는 중앙선 안쪽(y < 0)
# main에 추가할 코드:
#     cut = CutIn()
#     cmd = cut.update(robot_d, worker_d, dy, worker_y, worker_x, side_d, t, worker_id)   # 매 프레임, PPC가 잰 값
#         t = 프레임 시간[s] (coordinate.process에 넘기는 값), worker_id = 작업자 추적 id (coordinate Worker.id)
#         끼어들기 중(cut.active, cut.target_id 있음)이면 res.workers에서 id가 cut.target_id인 사람 값을 넘김(없으면 None),
#         평소엔 res.primary
#     if cmd is not None: PPC가 cmd(목표 x, 목표 y, 속도)로 주행   ← 정지(speed 0) 또는 끼어들기·방호·복귀
#                         (목표 x가 있으면 그 점으로 대각선, None이면 기본 전방 주시 거리로 목표 y 추종)
#     else:               PPC 작업자 추종 (cutin 해제 = PPC가 주도권)

import math
from dataclasses import dataclass

# 변수
LANE_MARGIN = 0.15    # 위협거리 기준 [m]
FAST_SPEED = 0.5      # 끼어들 때 과속 속도 [m/s]
NORMAL_SPEED = 0.2    # 방호 때 평소 속도 [m/s]
LANE_OK_FRAMES = 3    # 차선 유실 후 정지를 풀기 위한 연속 정상 인식 프레임 수
RETURN_GAP = 0.15     # 복귀 조건: 작업자가 로봇 오른쪽(차선 반대쪽)으로 이 거리 초과 [m]
RETURN_FRAMES = 3     # 복귀 조건이 이만큼 연속이어야 복귀
EPS = 1e-9            # 계산 오차 무시용 : 부동소수점을 15cm 초과로 보지 않게
RETURN_MARGIN = 0.03  # 복귀 목표 여유 : 차선 15cm를 확실히 넘도록 [m]
RETURN_Y = -(LANE_MARGIN + RETURN_MARGIN)   # 복귀 목표 y (-0.18)
WORKER_LOST_FRAMES = 30  # 끼어들기·방호 중 작업자를 이만큼 연속 놓치면 복귀 (15 fps면 약 2 s)

# 옆 방호 변수 (임시값 — 실제 로봇 폭·센서 위치에 맞춰 조정)
SIDE_OFFSET = 0.15    # 작업자 중심 → 로봇 중심 왼쪽 간격 [m]
SIDE_DETECT = 0.30    # 오른쪽 초음파가 이 거리 이내면 작업자가 옆에 있음 [m]
GUARD_SIDE_D = 0.05   # 방호 중 유지할 초음파 거리 (로봇 오른쪽 면 ↔ 작업자) [m]
HANDOFF_X = 0.50      # 카메라가 마지막으로 본 작업자 x가 이 이내면 바로 앞까지 다가온 것 [m]

# 작업자 추적 (칼만 필터, 축별) — 카메라 잡음·가속 잡음은 coordinate.py TRACK 값
KF_Q_ACC = 1.0               # 가속도 잡음 [m/s^2] (TRACK q_acc)
KF_CAM_R_LAT = (0.03, 0.02)  # 카메라 옆(y) 잡음 표준편차 = a + b·d, d = 작업자 x [m] (TRACK r_x)
KF_CAM_R_FWD = (0.05, 0.06)  # 카메라 앞(x) 잡음 표준편차 = a + b·d² [m] (TRACK r_y)
SIDE_NOISE = 0.02            # 초음파 잡음 표준편차 [m] (임시값 — 실측 필요)
GATE_CAM = 13.8              # 카메라 걸러내기 기준 (마할라노비스², 2축 99.9%, TRACK gate_chi2)
GATE_SIDE = 10.83            # 초음파 걸러내기 기준 (마할라노비스², 1축 99.9%)
KF_MAX_DT = 1.5              # 프레임 사이가 이보다 길면 추적 필터를 지움 [s] (TRACK max_lost)

@dataclass
class Command:
    target_x: float | None    # 목표점까지 앞쪽 거리 [m], None이면 PPC 기본 전방 주시 거리
    target_y: float | None    # 이동할 목표 횡위치 [m], None이면 그 자리 정지
    speed: float              # 이동 속도 [m/s], 0이면 정지


class _Kalman1D:
    """한 축 칼만 필터. 상태 = [위치 p, 속도 v], 등속 모델, 측정 = 위치."""
    def __init__(self, p, r):
        self.p, self.v = p, 0.0
        self.P = [[r, 0.0], [0.0, 0.5]]       # 초기 속도 분산 0.5 (coordinate KalmanTrack과 같음)

    def predict(self, dt, q_acc):
        (a, b), (c, d) = self.P
        q = q_acc * q_acc
        self.p += self.v * dt
        self.P = [[a + dt * (b + c) + dt * dt * d + q * dt ** 4 / 4, b + dt * d + q * dt ** 3 / 2],
                  [c + dt * d + q * dt ** 3 / 2, d + q * dt * dt]]

    def innov(self, z, r):
        """(측정 − 예측, 그 분산 S)."""
        return z - self.p, self.P[0][0] + r

    def update(self, z, r):
        e, S = self.innov(z, r)
        (a, b), (c, d) = self.P
        k0, k1 = a / S, c / S                 # 칼만 이득
        self.p += k0 * e
        self.v += k1 * e
        self.P = [[a - k0 * a, b - k0 * b], [c - k1 * a, d - k1 * b]]


def _valid(v):
    """쓸 수 있는 측정값인지 (None·NaN·무한대·숫자 아닌 값·True/False → False)."""
    try:
        return v is not None and not isinstance(v, bool) and math.isfinite(v)
    except TypeError:
        return False


# 끼어들기 상태 머신
#   IDLE ──작업자-차선 ≤ 15cm (카메라)──▶ CUTIN(과속, 목표 = 작업자 왼쪽 옆 지점, 대각선)
#   CUTIN: 작업자가 위험구역 밖이면 기다림(넘겨받기보다 먼저). 바로 앞(x ≤ 0.5)·위험구역 안에서 카메라에서 사라지면 마지막 목표 y로 천천히 전진
#   CUTIN ──오른쪽 초음파 ≤ 0.30 + 마지막 작업자 x ≤ 0.5·위험구역 안──▶ GUARD
#   GUARD: 초음파 잡힘 → 옆 간격 유지하며 평소 속도 / 끊김 + 카메라 → 다시 접근 / 둘 다 없음 → 정지
#   CUTIN·GUARD ──작업자가 로봇 오른쪽으로 15cm 초과, 3프레임 연속──▶ RETURN
#                 (GUARD: 초음파 0.30 이내면 초음파 거리, 아니면 카메라 / CUTIN: 카메라)
#                 (카메라가 작업자를 위험구역 안으로 보면 복귀 안 함)
#   CUTIN·GUARD 중 카메라·초음파 모두 놓침 30프레임 연속 → RETURN (RETURN 중 놓침은 복귀 계속)
#   RETURN: 로봇이 스스로 차선에서 멀어짐(목표 y = -0.18)
#   RETURN ──작업자가 다시 위험구역──▶ CUTIN (복귀 완료보다 먼저 검사)
#   RETURN ──로봇-차선 ≥ 15cm──▶ IDLE (해제 → PPC가 주도권)
#   차선 유실 → 정지(state 유지, 카운트·마지막 작업자 초기화), 3프레임 연속 인식 후 재판단 — 모든 상태보다 우선
#   작업자 추적: 끼어들기 시작 때 카메라 값으로 칼만 필터 시작·id 고정 → 카메라(x·y)·방호 중 초음파(y) 갱신,
#               고정 id 아니거나(id 없음 포함) 예측과 너무 다른 측정은 걸러냄. 복귀·해제 때 지움(차선 유실 땐 유지).
#               프레임 사이 1.5 s 초과면 필터만 지움 → 카메라로 고정 id를 다시 볼 때까지 초음파는 놓침
class CutIn:
    def __init__(self):
        self.state = "IDLE"
        self.lane_stop = False    # 차선 유실 정지 (모든 상태보다 우선)
        self._lane_ok = 0         # 유실 후 연속 정상 인식 프레임 수
        self._ret = 0             # 복귀 조건 연속 프레임 수
        self._lost = 0            # 작업자 연속 놓침 프레임 수
        self._last_wx = None      # 카메라에 작업자가 보인 마지막 프레임의 작업자 x
        self._last_ty = None      # 그때의 목표 y (작업자 y + SIDE_OFFSET)
        self._last_danger = False # 그때 작업자가 위험구역(차선 15cm 이내) 안이었는지
        self.target_id = None     # 끼어들기 시작 때 고정한 작업자 id
        self._kx = self._ky = None  # 작업자 추적 칼만 필터 (x 앞, y 옆)
        self._t = None            # 마지막 프레임 시간 [s]

    @property
    def active(self):
        return self.state != "IDLE"     # 인터럽트 (PPC 추종보다 우선) — IDLE이 아니면 켜짐

    def _forget(self, keep_track=False):
        self._ret = self._lost = 0
        self._last_wx = self._last_ty = None
        self._last_danger = False
        if not keep_track:                    # 차선 유실 때는 고정 id·추적 필터 유지
            self.target_id = None
            self._kx = self._ky = None

    @property
    def worker_est(self):
        """추적 중인 작업자 추정값 (x, y, vx, vy) 또는 None."""
        if self._kx is None:
            return None
        return self._kx.p, self._ky.p, self._kx.v, self._ky.v

    @staticmethod
    def _cam_r(wx):
        """카메라 측정 분산 (앞 x, 옆 y)."""
        d = max(0.2, wx)
        return (KF_CAM_R_FWD[0] + KF_CAM_R_FWD[1] * d * d) ** 2, (KF_CAM_R_LAT[0] + KF_CAM_R_LAT[1] * d) ** 2

    def _track(self, cam, beside, robot_d, worker_x, worker_y, side_d, wid):
        """CUTIN·GUARD 중 작업자 추적: 카메라 → x·y 갱신(없으면 시작·id 고정), 방호 중 초음파 → y만 갱신."""
        if cam:
            rx, ry = self._cam_r(worker_x)
            if self._kx is None:
                self._kx, self._ky = _Kalman1D(worker_x, rx), _Kalman1D(worker_y, ry)
                self.target_id = wid
            else:
                self._kx.update(worker_x, rx)
                self._ky.update(worker_y, ry)
        if beside and self.state == "GUARD" and self._ky is not None:
            self._ky.update(self._side_y(robot_d, side_d), SIDE_NOISE ** 2)

    @staticmethod
    def _side_y(robot_d, side_d):
        """초음파 거리로 본 작업자 y (목표 위치에서 초음파 = GUARD_SIDE_D인 관계)."""
        return -robot_d - side_d - (SIDE_OFFSET - GUARD_SIDE_D)

    def _release(self):
        self.state = "IDLE"
        self._forget()
        return None

    def _start_return(self, robot_d):   # 복귀 시작. 이미 차선에서 15cm 이상이면 바로 해제
        if robot_d >= LANE_MARGIN:
            return self._release()
        self.state = "RETURN"
        self._forget()
        return Command(None, RETURN_Y, NORMAL_SPEED)

    def update(self, robot_d, worker_d, dy, worker_y, worker_x, side_d, t, worker_id):
        """매 프레임 호출. PPC가 잰 값 [m]:
        robot_d  로봇-차선 거리 (None = 차선 유실)     worker_d 작업자-차선 거리 (None = 카메라에 작업자 없음)
        dy       로봇-작업자 y거리 (입력 확인용)          worker_y, worker_x  작업자 위치 (카메라)
        side_d   오른쪽 초음파 거리, 로봇 오른쪽 면 기준 (None = 반사 없음)
        t        프레임 시간 [s] (None·NaN·거꾸로 → 그 프레임 예측 건너뜀)
        worker_id 카메라 작업자의 추적 id. 끼어들기 시작 때 target_id로 고정, 이후 다른 id·None은 작업자 없음
        추적: 칼만 필터로 작업자 위치·속도 추정(worker_est), 예측과 너무 다른 카메라·초음파 값은 없던 것으로 처리.
        None·NaN·무한대·숫자 아닌 값·True/False, 음수 dy·side_d·worker_x는 못 잰 값으로 본다.
        반환: Command 또는 None (해제 상태 → PPC 작업자 추종)."""
        if _valid(t):                                # 프레임 시간: 앞으로 갔을 때만 예측 (None·NaN·거꾸로 → 건너뜀), 차선 유실 중에도
            if self._t is not None and t > self._t and self._kx is not None:
                dt = t - self._t
                if dt > KF_MAX_DT:                   # 너무 오래 비었음 → 예측을 못 믿음, 카메라로 다시 시작
                    self._kx = self._ky = None
                else:
                    self._kx.predict(dt, KF_Q_ACC)
                    self._ky.predict(dt, KF_Q_ACC)
            if self._t is None or t > self._t:
                self._t = t
        if not _valid(robot_d):                      # 차선 유실 → 정지, 카운트·마지막 작업자 초기화 (state 유지)
            self.lane_stop, self._lane_ok = True, 0
            self._forget(keep_track=True)
            return Command(None, None, 0.0)
        if self.lane_stop:                           # 연속 3프레임 정상 인식 후 해제 → 이번 값으로 재판단
            self._lane_ok += 1
            if self._lane_ok < LANE_OK_FRAMES:
                return Command(None, None, 0.0)
            self.lane_stop, self._lane_ok = False, 0

        wid = worker_id if isinstance(worker_id, int) and not isinstance(worker_id, bool) else None

        cam = (_valid(worker_d) and _valid(dy) and dy >= 0 and _valid(worker_y) and _valid(worker_x) and worker_x >= 0)
        beside = _valid(side_d) and 0 <= side_d <= SIDE_DETECT   # 오른쪽에 무언가 있음
        if cam and self.target_id is not None and wid != self.target_id:   # id 없음(None)도 고정한 사람 아님
            cam = False                              # 고정한 작업자가 아님 → 카메라에 작업자 없음
        if self._kx is None and self.state in ("CUTIN", "GUARD"):
            beside = False                           # 추적이 끊긴 동안 초음파는 누구인지 모름 → 카메라로 다시 잡을 때까지 놓침
        if self._kx is not None:                     # 걸러내기: 예측과 너무 다른 측정은 이번 프레임에 없던 것으로
            if cam:
                rx, ry = self._cam_r(worker_x)
                ex, sx = self._kx.innov(worker_x, rx)
                ey, sy = self._ky.innov(worker_y, ry)
                if ex * ex / sx + ey * ey / sy > GATE_CAM:
                    cam = False
            if beside:
                e, S = self._ky.innov(self._side_y(robot_d, side_d), SIDE_NOISE ** 2)
                if e * e / S > GATE_SIDE:
                    beside = False

        if self.state == "RETURN":
            if cam and worker_d <= LANE_MARGIN:
                self.state = "CUTIN"                 # 다시 위험 → 즉시 끼어들기 (복귀 완료보다 먼저, 아래에서 처리)
            elif robot_d >= LANE_MARGIN:             # 복귀 완료 → 해제
                return self._release()
            else:                                    # 복귀 계속 (작업자 놓침·안전)
                return Command(None, RETURN_Y, NORMAL_SPEED)

        if self.state == "IDLE":
            if not cam or worker_d > LANE_MARGIN:    # IDLE은 PPC 담당
                return None
            self.state = "CUTIN"
            self._forget()

        self._track(cam, beside, robot_d, worker_x, worker_y, side_d, wid)

        # 복귀 조건: 작업자가 로봇 오른쪽으로 15cm 초과 (방호 중 초음파가 있으면 초음파가 먼저)
        # 초음파는 감지 거리(0.30) 안의 값만 씀 — 그보다 멀면 작업자인지 몰라 놓침으로 처리
        if cam and worker_d <= LANE_MARGIN + EPS:    # 카메라로 작업자가 아직 위험구역 → 복귀 안 함
            far = False
        elif self.state == "GUARD" and beside:
            far = side_d > RETURN_GAP + EPS
        elif cam:
            far = -robot_d - worker_y > RETURN_GAP + EPS   # 로봇 y - 작업자 y
        else:
            far = False
        self._ret = self._ret + 1 if far else 0
        if self._ret >= RETURN_FRAMES:
            return self._start_return(robot_d)

        if cam:
            self._lost = 0
            self._last_wx, self._last_ty = worker_x, worker_y + SIDE_OFFSET
            self._last_danger = worker_d <= LANE_MARGIN
        # 바로 앞까지 다가갔었고, 그때 작업자가 위험구역 안이었음 (근접 구간 전진·넘겨받기 조건)
        near = self._last_danger and self._last_wx is not None and self._last_wx <= HANDOFF_X

        if self.state == "CUTIN":
            if cam and worker_d > LANE_MARGIN:       # 위험구역 밖: 그 자리에서 기다림 (넘겨받기보다 먼저)
                return Command(None, None, 0.0)
            if beside and near:                      # 옆에 작업자 → 초음파로 넘겨받아 방호
                self.state = "GUARD"
            elif cam:
                return Command(worker_x, self._last_ty, FAST_SPEED)
            else:
                return self._lost_frame(robot_d, Command(None, self._last_ty, NORMAL_SPEED) if near
                                        else Command(None, None, 0.0))

        # GUARD
        if beside:                                   # 옆 간격 유지하며 같이 감 (가까우면 왼쪽, 멀면 오른쪽)
            self._lost = 0
            return Command(None, -robot_d - (side_d - GUARD_SIDE_D), NORMAL_SPEED)
        if cam:                                      # 작업자가 앞서감 → 다시 왼쪽 옆으로 접근
            return Command(worker_x, self._last_ty, NORMAL_SPEED)
        return self._lost_frame(robot_d, Command(None, None, 0.0))   # 뒤처졌거나 놓침 → 정지

    def _lost_frame(self, robot_d, cmd):
        """카메라·초음파 모두 놓친 프레임. 30프레임 연속이면 복귀."""
        self._lost += 1
        if self._lost >= WORKER_LOST_FRAMES:
            return self._start_return(robot_d)
        return cmd
