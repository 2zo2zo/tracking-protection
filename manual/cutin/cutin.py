# 김예은 : 끼어들기

# 12.17 최초 생성
# 12.18 코드 작성
# 12.21 문서 기반 검토 및 수정
# 12.22 초음파 센서 + 칼만 필터 통한 작업자 추적 기능 구현

# 좌표: 차량 좌표계(coordinate.py), x = 앞쪽 +, y = 차선 중앙선 0, 왼쪽 +. 로봇·작업자는 중앙선 안쪽(y < 0)
# 파일 구성: config(상수) · command(명령·입력 확인) · kalman(칼만) · tracker(작업자 추적) · cutin(상태 머신)
# main에 추가할 코드:
#     from manual.cutin.cutin import CutIn   # 레포 루트 기준
#     cut = CutIn()
#     cmd = cut.update(robot_d, worker_d, dy, worker_y, worker_x, side_d, t, worker_id)   # 매 프레임, PPC가 잰 값
#         t = 프레임 시간[s] (coordinate.process에 넘기는 값), worker_id = 작업자 추적 id (coordinate Worker.id)
#         끼어들기 중(cut.active, cut.target_id 있음)이면 res.workers에서 id가 cut.target_id인 사람 값을 넘김(없으면 None),
#         평소엔 res.primary
#     if cmd is not None: PPC가 cmd(목표 x, 목표 y, 속도)로 주행   ← 정지(speed 0) 또는 끼어들기·방호·복귀
#                         (목표 x가 있으면 그 점으로 대각선, None이면 기본 전방 주시 거리로 목표 y 추종)
#     else:               PPC 작업자 추종 (cutin 해제 = PPC가 주도권)

from .command import Command, valid
from .config import (LANE_MARGIN, FAST_SPEED, NORMAL_SPEED, LANE_OK_FRAMES, RETURN_GAP, RETURN_FRAMES, EPS,
                     RETURN_Y, WORKER_LOST_FRAMES, SIDE_OFFSET, SIDE_DETECT, GUARD_SIDE_D, HANDOFF_X)
from .tracker import WorkerTracker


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
        self._trk = WorkerTracker()  # 작업자 추적 (id 고정·칼만·걸러내기)

    @property
    def active(self):
        return self.state != "IDLE"     # 인터럽트 (PPC 추종보다 우선) — IDLE이 아니면 켜짐

    def _forget(self, keep_track=False):
        self._ret = self._lost = 0
        self._last_wx = self._last_ty = None
        self._last_danger = False
        if not keep_track:                    # 차선 유실 때는 고정 id·추적 필터 유지
            self._trk.clear()

    @property
    def target_id(self):
        return self._trk.target_id      # 끼어들기 시작 때 고정한 작업자 id

    @property
    def worker_est(self):
        return self._trk.est            # 추적 중인 작업자 추정값 (x, y, vx, vy) 또는 None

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
        self._trk.tick(t)
        if not valid(robot_d):                      # 차선 유실 → 정지, 카운트·마지막 작업자 초기화 (state 유지)
            self.lane_stop, self._lane_ok = True, 0
            self._forget(keep_track=True)
            return Command(None, None, 0.0)
        if self.lane_stop:                           # 연속 3프레임 정상 인식 후 해제 → 이번 값으로 재판단
            self._lane_ok += 1
            if self._lane_ok < LANE_OK_FRAMES:
                return Command(None, None, 0.0)
            self.lane_stop, self._lane_ok = False, 0

        cam = (valid(worker_d) and valid(dy) and dy >= 0 and valid(worker_y) and valid(worker_x) and worker_x >= 0)
        beside = valid(side_d) and 0 <= side_d <= SIDE_DETECT   # 오른쪽에 무언가 있음
        cam, beside = self._trk.check(cam, beside, robot_d, worker_x, worker_y, side_d, worker_id,
                                      self.state in ("CUTIN", "GUARD"))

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

        self._trk.update(cam, beside and self.state == "GUARD", robot_d, worker_x, worker_y, side_d, worker_id)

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
