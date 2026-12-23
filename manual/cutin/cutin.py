# 김예은 : 끼어들기

# 12.17 최초 생성
# 12.18 코드 작성
# 12.21 문서 기반 검토 및 수정
# 12.22 초음파 센서 + 칼만 필터 통한 작업자 추적 기능 구현

# 좌표: 차량 좌표계(coordinate.py), x = 앞쪽 +, y = 두 테이프의 가운데 0, 왼쪽 +
# 차선 = 위험한 쪽인 왼쪽 빨간 테이프. 로봇·작업자는 그 오른쪽에 있음. 작업자-차선 거리 = 왼쪽 테이프 y - 작업자 y (테이프를 넘으면 음수)
# 파일 구성: config(상수) · command(명령·입력 확인) · kalman(칼만) · tracker(작업자 추적) · ultrasonic(오른쪽 초음파) · cutin(상태 머신)
# main에 추가할 코드:
#     from manual.cutin.cutin import CutIn   # 레포 루트 기준
#     cut = CutIn()                          # 오른쪽 초음파는 cutin이 직접 켜고 읽음. 끝날 때 cut.close()
#     cmd = cut.update(worker_x, worker_y, worker_d, robot_y, t, worker_id)   # 매 프레임, PPC가 잰 값
#         끼어들기 중(cut.active)에는 작업자가 차선 20cm 밖으로 나가도 계속 넘김 (안 넘기면 놓친 것으로 봄)
#         cut.target_id가 있으면 그 id인 사람 값을 넘김(없으면 None), 아니면 res.primary
#     if cmd is not None: PPC가 cmd(목표 x, 목표 y, 속도)로 주행   ← 정지(speed 0) 또는 끼어들기·방호·복귀
#                         (목표 x가 0이면 앞으로 가지 않고 옆으로만, None이면 기본 전방 주시 거리로 목표 y 추종)
#     else:               PPC 작업자 추종 (cutin 해제 = PPC가 주도권)

from .command import Command, valid
from .config import (LANE_MARGIN, FAST_SPEED, NORMAL_SPEED, LANE_OK_FRAMES, RETURN_GAP, RETURN_FRAMES, RETURN_MARGIN,
                     ARRIVE_TOL, SLOW_DIST, WORKER_LOST_FRAMES, SIDE_OFFSET, SIDE_DETECT, HANDOFF_X)
from .tracker import WorkerTracker
from .ultrasonic import Ultrasonic


# 끼어들기 상태 머신
#   막는 줄 = 차선. 작업자가 차선에서 10cm보다 가까우면 작업자 왼쪽 10cm (차선 너머). 작업자 쪽으로는 붙지 않음
#   IDLE ──작업자-차선 ≤ 20cm (카메라)──▶ CUTIN
#   CUTIN: ① 옆 이동 — 앞으로 가지 않고 막는 줄까지 (작업자가 잠깐 안 보여도 계속)
#          ② 전진 — 막는 줄을 유지하며 작업자 옆까지. 바로 앞(x ≤ 0.5)에서 카메라에서 사라지면 천천히 전진
#          작업자가 위험구역 밖이면 그 자리에서 기다림
#   CUTIN ② ──오른쪽 초음파 ≤ 0.30 + 마지막 작업자 x ≤ 0.5·위험구역 안──▶ GUARD
#   GUARD: 초음파 잡힘 → 옆에 멈춰서 막음 / 끊김 + 카메라 → 다시 전진 / 둘 다 없음 → 막는 줄을 따라 천천히 전진
#   CUTIN·GUARD ──작업자-차선 > 20cm, 3프레임 연속──▶ RETURN (카메라가 위험구역 안으로 보면 복귀 안 함)
#   CUTIN·GUARD 중 카메라·초음파 모두 놓침 30프레임 연속 → RETURN
#   RETURN: 앞으로 가지 않고 옆으로만 차선에서 23cm까지. 오른쪽 초음파 20cm 이내에 무언가 있으면 멈춰서 기다림
#   RETURN ──작업자가 다시 위험구역──▶ CUTIN(카메라) / GUARD(초음파) (복귀 완료보다 먼저 검사)
#   RETURN ──로봇-차선 ≥ 20cm──▶ IDLE (해제 → PPC가 주도권)
#   차선 유실 → 정지(state 유지, 카운트·마지막 작업자 초기화), 3프레임 연속 인식 후 재판단 — 모든 상태보다 우선
#   작업자 추적: 끼어들기 시작 때 카메라 값으로 칼만 필터 시작·id 고정 → 카메라(x·y)·방호 중 초음파(y) 갱신,
#               고정 id 아니거나(id 없음 포함) 예측과 너무 다른 측정은 걸러냄. 복귀·해제 때 지움(차선 유실 땐 유지).
#               프레임 사이 1.5 s 초과면 필터만 지움 → 카메라로 고정 id를 다시 볼 때까지 초음파는 놓침
class CutIn:
    def __init__(self, read_side=None):
        """read_side: 오른쪽 거리 [m]를 돌려주는 함수 (PC 테스트용). 없으면 로봇의 초음파를 직접 읽음."""
        self._sensor = Ultrasonic() if read_side is None else None
        self._read_side = read_side or self._sensor.read
        self.side_d = None        # 이번 프레임 초음파 거리 [m]
        self.state = "IDLE"
        self.lane_stop = False    # 차선 유실 정지 (모든 상태보다 우선)
        self._lane_ok = 0         # 유실 후 연속 정상 인식 프레임 수
        self._ret = 0             # 복귀 조건 연속 프레임 수
        self._lost = 0            # 작업자 연속 놓침 프레임 수
        self._last_wx = None      # 카메라에 작업자가 보인 마지막 프레임의 작업자 x
        self._last_wy = None      # 마지막으로 잰 작업자 y (카메라 또는 방호 중 초음파)
        self._lane_y = 0.0        # 차선 y (작업자 y + 작업자-차선 거리, 마지막 값)
        self._arrived = False     # 끼어들기: 막는 줄에 도착했는지 (옆 이동 끝)
        self._last_danger = False # 그때 작업자가 위험구역(차선 20cm 이내) 안이었는지
        self._trk = WorkerTracker()  # 작업자 추적 (id 고정·칼만·걸러내기)

    def close(self):
        """초음파 끄기."""
        if self._sensor is not None:
            self._sensor.close()

    @property
    def active(self):
        return self.state != "IDLE"     # 인터럽트 (PPC 추종보다 우선) — IDLE이 아니면 켜짐

    def _forget(self, keep_track=False):
        self._ret = self._lost = 0
        self._last_wx = self._last_wy = None
        self._last_danger = self._arrived = False
        if not keep_track:                    # 차선 유실 때는 고정 id·추적 필터 유지
            self._trk.clear()

    @property
    def target_id(self):
        return self._trk.target_id      # 끼어들기 시작 때 고정한 작업자 id

    def _release(self):
        self.state = "IDLE"
        self._forget()
        return None

    def _start_return(self, robot_y, side_d):   # 복귀 시작. 이미 차선에서 20cm 이상이면 바로 해제
        if self._lane_y - robot_y >= LANE_MARGIN:
            return self._release()
        self.state = "RETURN"
        self._forget()
        return self._return_cmd(side_d)

    def _return_cmd(self, side_d):
        if valid(side_d) and 0 <= side_d <= RETURN_GAP:   # 오른쪽에 작업자 → 부딪히지 않게 기다림
            return Command(None, None, 0.0)
        return Command(0.0, self._lane_y - LANE_MARGIN - RETURN_MARGIN, NORMAL_SPEED)

    def update(self, worker_x, worker_y, worker_d, robot_y, t, worker_id):
        """매 프레임 호출. 오른쪽 초음파(side_d)는 여기서 직접 읽음. PPC가 잰 값 [m]:
        worker_x, worker_y  작업자 위치 (카메라)      worker_d 작업자-왼쪽 테이프 거리 (None = 카메라에 작업자 없음)
        robot_y  로봇 y (None = 차선 유실)
        t        프레임 시간 [s] (None·NaN·거꾸로 → 그 프레임 예측 건너뜀)
        worker_id 카메라 작업자의 추적 id. 끼어들기 시작 때 target_id로 고정, 이후 다른 id·None은 작업자 없음
        추적: 칼만 필터로 작업자 위치·속도를 예측해, 예측과 너무 다른 카메라·초음파 값은 없던 것으로 처리.
        None·NaN·무한대·숫자 아닌 값·True/False, 음수 side_d·worker_x는 못 잰 값으로 본다.
        반환: Command 또는 None (해제 상태 → PPC 작업자 추종)."""
        self.side_d = side_d = self._read_side()
        self._trk.tick(t)
        if not valid(robot_y):                      # 차선 유실 → 정지, 카운트·마지막 작업자 초기화 (state 유지)
            self.lane_stop, self._lane_ok = True, 0
            self._forget(keep_track=True)
            return Command(None, None, 0.0)
        if self.lane_stop:                           # 연속 3프레임 정상 인식 후 해제 → 이번 값으로 재판단
            self._lane_ok += 1
            if self._lane_ok < LANE_OK_FRAMES:
                return Command(None, None, 0.0)
            self.lane_stop = False

        cam = valid(worker_d) and valid(worker_y) and valid(worker_x) and worker_x >= 0
        beside = valid(side_d) and 0 <= side_d <= SIDE_DETECT   # 오른쪽에 무언가 있음
        cam, beside = self._trk.check(cam, beside, robot_y, worker_x, worker_y, side_d, worker_id,
                                      self.state in ("CUTIN", "GUARD"))
        if cam:
            self._lane_y = worker_y + worker_d
        side_y = self._trk.side_y(robot_y, side_d) if beside else None          # 초음파로 본 작업자 y
        side_out = beside and self._lane_y - side_y > LANE_MARGIN                # 초음파로 본 작업자가 위험구역 밖

        if self.state == "RETURN":                   # 다시 위험한지를 복귀 완료보다 먼저 검사
            if cam and worker_d <= LANE_MARGIN:
                self.state = "CUTIN"
            elif beside and not side_out:            # 카메라에 안 보이는 옆에서 다시 들어옴
                self.state = "GUARD"
                self._trk.start_side(side_y)
            elif self._lane_y - robot_y >= LANE_MARGIN:   # 복귀 완료 → 해제
                return self._release()
            else:                                    # 복귀 계속 (작업자 놓침·안전)
                return self._return_cmd(side_d)

        if self.state == "IDLE":
            if not cam or worker_d > LANE_MARGIN:    # IDLE은 PPC 담당
                return None
            self.state = "CUTIN"

        self._trk.update(cam, beside and self.state == "GUARD", robot_y, worker_x, worker_y, side_d, worker_id)

        # 복귀 조건: 작업자가 위험구역 밖 (방호 중엔 초음파가 먼저, 단 카메라가 위험구역 안으로 보면 복귀 안 함)
        if cam and worker_d <= LANE_MARGIN:
            out = False
        elif self.state == "GUARD" and beside:
            out = side_out
        else:
            out = cam
        self._ret = self._ret + 1 if out else 0
        if self._ret >= RETURN_FRAMES:
            return self._start_return(robot_y, side_d)

        if cam:
            self._lost = 0
            self._last_wx, self._last_wy = worker_x, worker_y
            self._last_danger = worker_d <= LANE_MARGIN
        elif self.state == "GUARD" and beside:
            self._last_wy = side_y
        # 막는 줄: 차선. 작업자가 차선에 너무 가까우면 차선 너머로 (작업자를 모르면 차선)
        line = self._lane_y if self._last_wy is None else max(self._lane_y, self._last_wy + SIDE_OFFSET)
        # 바로 앞까지 다가갔었고, 그때 작업자가 위험구역 안이었음 (근접 구간 전진·넘겨받기 조건)
        near = self._last_danger and self._last_wx <= HANDOFF_X

        if self.state == "CUTIN":
            if cam and worker_d > LANE_MARGIN:       # 위험구역 밖: 그 자리에서 기다림 (넘겨받기보다 먼저)
                return Command(None, None, 0.0)
            gap = abs(line - robot_y)
            self._arrived = self._arrived or gap <= ARRIVE_TOL
            if not self._arrived:                    # ① 옆 이동 (작업자를 본 적 없으면 정지)
                if self._last_wy is None:
                    return self._lost_frame(robot_y, side_d, Command(None, None, 0.0))
                cmd = Command(0.0, line, FAST_SPEED if gap > SLOW_DIST else NORMAL_SPEED)
                return cmd if cam else self._lost_frame(robot_y, side_d, cmd)
            if beside and near:                      # ② 옆에 작업자 → 초음파로 넘겨받아 방호
                self.state = "GUARD"
            elif cam:
                return Command(worker_x, line, FAST_SPEED)
            else:
                return self._lost_frame(robot_y, side_d, Command(None, line, NORMAL_SPEED) if near
                                        else Command(None, None, 0.0))

        # GUARD
        if beside:                                   # 초음파로 옆에 작업자 → 멈춰서 막음 (막는 줄이 옮겨졌으면 옆으로만)
            self._lost = 0
            if abs(line - robot_y) > ARRIVE_TOL:
                return Command(0.0, line, NORMAL_SPEED)
            return Command(None, None, 0.0)
        if cam:                                      # 작업자가 앞서감 → 다시 옆까지 전진
            return Command(worker_x, line, NORMAL_SPEED)
        return self._lost_frame(robot_y, side_d, Command(None, line, NORMAL_SPEED))   # 옆에서 사라짐 → 천천히 따라감

    def _lost_frame(self, robot_y, side_d, cmd):
        """카메라·초음파 모두 놓친 프레임. 30프레임 연속이면 복귀."""
        self._lost += 1
        if self._lost >= WORKER_LOST_FRAMES:
            return self._start_return(robot_y, side_d)
        return cmd
