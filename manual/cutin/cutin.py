# 김예은 : 끼어들기

# 12.17 최초 생성
# 12.18 코드 작성
# 12.21 문서 기반 검토 및 수정
# 12.22 초음파 센서 + 칼만 필터 통한 작업자 추적 기능 구현
# 12.24 옆 초음파 핀 수정, 옆 접근 경고 (LED + 정지)

# 좌표: 차량 좌표계(coordinate.py), x = 앞쪽 +, y = 두 테이프의 가운데 0, 왼쪽 +
# 차선 = 위험한 쪽인 왼쪽 빨간 테이프. 로봇·작업자는 그 오른쪽에 있음. 작업자-차선 거리 = 왼쪽 테이프 y - 작업자 y (테이프를 넘으면 음수)
# 파일 구성: config(상수) · command(명령·입력 확인) · kalman(칼만) · tracker(작업자 추적) · ultrasonic(오른쪽 초음파) · warning(LED 경고) · cutin(상태 머신)
# main에 추가할 코드:
#     from manual.cutin.cutin import CutIn, motor_values   # 레포 루트 기준
#     cut = CutIn()                          # 오른쪽 초음파는 cutin이 직접 켜고 읽음. 끝날 때 cut.close()
#     cmd = cut.update(worker_x, worker_y, worker_d, robot_y, t, worker_id)   # 매 프레임, PPC가 잰 값
#         끼어들기 중(cut.active)에는 작업자가 차선 20cm 밖으로 나가도 계속 넘김 (안 넘기면 놓친 것으로 봄)
#         누구 값을 넘길지는 cut.pick(people, lane_y, robot_y)이 정함. people = {id: (x, y)} 보이는 작업자 전부, None이면 작업자 없음으로 넘김
#         작업자를 전면 카메라에 다시 담으면 끝남. 5초 동안 못 찾아도 끝남. 바로 끝내려면 cut.release()
#     if cmd is not None: PPC가 cmd(목표 x, 목표 y, 속도)로 주행   ← 정지(speed 0) 또는 끼어들기·방호·복귀
#                         (목표 x가 음수면 뒤로. 0이면 앞으로 가지 않고 옆으로만, None이면 기본 전방 주시 거리로 목표 y 추종)
#                         motor_values(cmd, cut.robot_y, psi) → 모터값 4개. 그대로 Ctrl_Muto(0~3, 값)에 넣으면 테스트와 똑같이 움직임
#                         (cut.robot_y = 잰 값, 차선을 잠깐 놓친 동안은 추정값. psi는 놓친 동안 마지막 값을 씀)
#     else:               PPC 작업자 추종 (cutin 해제 = PPC가 주도권)

import math
from dataclasses import dataclass

from .command import Command, valid
from .config import (LANE_MARGIN, FAST_SPEED, NORMAL_SPEED, LANE_OK_FRAMES, LANE_COAST, RETURN_GAP, RETURN_FRAMES, RETURN_MARGIN,
                     ARRIVE_TOL, WORKER_LOST_FRAMES, SIDE_OFFSET, SIDE_DETECT, HANDOFF_X,
                     SIDE_AWAY, BESIDE_X, BACK_TIME, BACK_MORE,
                     MARK_DIST, MARK_SEEN, VIEW_DIST, SEEK_TIME, WAIT_FRAMES, LOOKAHEAD, PSI_GAIN, PSI_MAX, LOW_PWM, SIDE_PWM)
from .tracker import WorkerTracker
from .ultrasonic import Ultrasonic
from .warning import SideWarning


# 끼어들기 상태 머신
#   막는 줄 = 차선. 작업자가 차선에서 10cm보다 가까우면 작업자 왼쪽 10cm (차선 너머). 작업자 쪽으로는 붙지 않음
#   IDLE ──작업자-차선 ≤ 20cm (카메라)──▶ CUTIN
#   CUTIN: ① 옆 이동 — 앞으로 가지 않고 막는 줄까지 저속으로 (작업자가 잠깐 안 보여도 계속)
#          ② 전진 — 막는 줄을 유지하며 작업자 옆까지. 바로 앞(x ≤ 0.5)에서 카메라에서 사라지면 천천히 전진
#          작업자가 위험구역 밖이면 그 자리에서 기다림
#   CUTIN ② ──오른쪽 초음파 ≤ 0.30 + 마지막 작업자 x ≤ 0.5·위험구역 안──▶ GUARD
#   GUARD: 초음파 잡힘 → 옆에 멈춰서 막음 / 끊김 + 카메라 → 다시 전진 / 둘 다 없음 → 막는 줄을 따라 천천히 전진
#   GUARD ──오른쪽 초음파 ≥ 10cm, 3프레임 연속──▶ BACK (카메라가 위험구역 안으로 보면 안 물러남. 뒤쪽은 확인 못 함)
#   BACK: ① 오른쪽 뒤 대각선 1초 ② 작업자가 안 보이면 뒤로만 최대 2초 더
#   마킹: 끼어든 작업자를 id + 위치로 기억. 전면 카메라에 3프레임 연속 안전하게 보여야 확인 끝 (id가 바뀌어도 위치가 가까우면 같은 사람)
#   BACK ② 끝까지 안 보임 → SEARCH: 멈춰서 기다림
#   BACK·FIND·SEARCH를 합쳐 5초 동안 못 찾음 → 그 마킹을 지움. 먼저 마킹한 사람이 남았으면 FIND(다시 5초), 없으면 RETURN
#   BACK ②·FIND·SEARCH·RETURN 중 누구든 위험구역 → CUTIN. 다른 작업자면 마킹을 추가하고 그 사람부터 보호
#   확인 끝 ──먼저 마킹한 작업자가 남음──▶ FIND: 차선 위로 가서 기억한 위치 50cm 뒤까지 앞이나 뒤로 → SEARCH
#          ──남은 사람 없음──▶ RETURN
#   CUTIN·GUARD ──작업자-차선 > 20cm (카메라), 3프레임 연속──▶ 확인 끝 (카메라가 위험구역 안으로 보면 복귀 안 함)
#   CUTIN·GUARD 중 카메라·초음파 모두 놓침 30프레임 연속 → 앞에 있었으면 FIND, 아니면 BACK
#   RETURN: 앞으로 가지 않고 옆으로만 차선에서 23cm까지. 오른쪽 초음파 20cm 이내에 무언가 있으면 멈춰서 기다림 (15프레임이면 BACK)
#   RETURN ──작업자가 다시 위험구역──▶ CUTIN(카메라) / GUARD(초음파) (복귀 완료보다 먼저 검사)
#   RETURN ──로봇-차선 ≥ 20cm + 작업자가 아직 보임(또는 찾기를 포기함)──▶ IDLE (해제 → PPC가 주도권). 안 보이면 BACK ②
#   차선을 0.5초 이하로 놓침 → 끼어들기·방호·복귀 중이면 위치를 추정해 저속으로 하던 동작 계속, 보이면 바로 이어 감
#       (추정 위치가 막는 줄·복귀 줄에 닿거나, 오른쪽 초음파에 작업자가 잡히면 멈춤. IDLE은 정지)
#   오른쪽 초음파 ≤ 5cm → 빨간 LED 깜빡임 + 바퀴 정지 (IDLE 포함 모든 상태. state는 유지, 멀어지면 이어 감)
#   0.5초 넘게 놓침 → 정지(state 유지, 카운트·마지막 작업자 초기화), 3프레임 연속 인식 후 재판단 — 모든 상태보다 우선
#   작업자 추적: 끼어들기 시작 때 카메라 값으로 칼만 필터 시작·id 고정 → 카메라(x·y)·방호 중 초음파(y) 갱신,
#               고정 id 아니거나(id 없음 포함) 예측과 너무 다른 측정은 걸러냄. 복귀·해제 때 지움(차선 유실 땐 유지).
#               프레임 사이 1.5 s 초과면 필터만 지움 → 카메라로 고정 id를 다시 볼 때까지 초음파는 놓침
@dataclass
class Mark:
    """기억한 작업자. x = 끼어들기 시작 위치 기준 앞쪽 거리 (로봇이 움직인 거리는 명령으로 추정)."""
    id: object
    x: float
    y: float
    t: float


class CutIn:
    def __init__(self, read_side=None, set_led=None):
        """read_side: 오른쪽 거리 [m]를 돌려주는 함수, set_led: LED를 켜고 끄는 함수 (PC 테스트용).
        read_side가 없으면 로봇의 초음파와 LED를 직접 씀."""
        self._sensor = Ultrasonic() if read_side is None else None
        self._read_side = read_side or self._sensor.read
        self._warning = SideWarning(set_led or (None if read_side is None else lambda on: None))
        self.side_d = None        # 이번 프레임 초음파 거리 [m]
        self.near = False         # 오른쪽 5cm 이내 경고 중 (LED 깜빡임 + 정지)
        self.state = "IDLE"
        self.lane_stop = False    # 차선 유실 정지 (모든 상태보다 우선)
        self.robot_y = None       # 이번 프레임에 쓴 로봇 y (차선을 잠깐 놓치면 추정값, 모르면 None)
        self._cmd = None          # 마지막 명령 (놓친 동안 이어 갈 동작)
        self._t = self._seen_t = None   # 마지막 프레임 시간, 차선이 마지막으로 보인 시간 [s]
        self._lane_ok = 0         # 유실 후 연속 정상 인식 프레임 수
        self._back_t = 0.0        # 물러나기 시작한 시간 [s]
        self._seek_t = 0.0        # 작업자를 찾기 시작한 시간 [s]
        self._clock = 0.0         # 마지막으로 받은 정상 시간 [s]
        self._ox = 0.0            # 끼어들기 시작 뒤 앞으로 간 거리 (명령으로 추정) [m]
        self._marks = []          # 확인해야 할 작업자들. 맨 뒤가 지금 보는 사람
        self._done = set()        # 이번 끼어들기에서 이미 확인한 id
        self._ret = 0             # 복귀 조건 연속 프레임 수
        self._lost = 0            # 작업자 연속 놓침 프레임 수
        self._last_wx = None      # 카메라에 작업자가 보인 마지막 프레임의 작업자 x
        self._last_wy = None      # 마지막으로 잰 작업자 y (카메라 또는 방호 중 초음파)
        self._lane_y = 0.0        # 차선 y (작업자 y + 작업자-차선 거리, 마지막 값)
        self._arrived = False     # 끼어들기: 막는 줄에 도착했는지 (옆 이동 끝)
        self._last_danger = False # 그때 작업자가 위험구역(차선 20cm 이내) 안이었는지
        self._trk = WorkerTracker()  # 작업자 추적 (id 고정·칼만·걸러내기)

    def close(self):
        """초음파와 LED 끄기."""
        self._warning.close()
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

    def release(self):
        """끼어들기 끝. 찾는 중에 바로 끝내고 싶을 때 직접 불러도 됨."""
        self.state = "IDLE"
        self._forget()
        self._marks, self._done = [], set()
        return None

    def _is_mark(self, m, wid, x, y):
        """보이는 사람이 기억한 작업자 m인지 (id가 같거나 기억한 위치 근처)."""
        if wid is not None and wid == m.id:
            return True
        return wid not in self._done and math.hypot(self._ox + x - m.x, y - m.y) <= MARK_DIST

    def _remember(self, wid, x, y):
        """위험해진 작업자를 맨 뒤에 마킹. 이미 기억한 사람이면 그 마킹을 옮김."""
        same = next((m for m in reversed(self._marks) if self._is_mark(m, wid, x, y)), None)
        if same is not None:
            self._marks.remove(same)
        self._done.discard(wid)
        self._marks.append(Mark(wid, self._ox + x, y, self._clock))

    def pick(self, people, lane_y, robot_y):
        """보이는 작업자들 {id: (x, y)} 중 update()에 넘길 사람의 id. 없으면 None."""
        if self.state in ("CUTIN", "GUARD") and self.target_id is not None:
            return self.target_id
        ahead = {i: math.hypot(x, y - robot_y) for i, (x, y) in people.items() if x >= 0}
        danger = [i for i in ahead if lane_y - people[i][1] <= LANE_MARGIN]
        if danger or not self._marks:
            return min(danger or ahead, key=ahead.get, default=None)
        m = self._marks[-1]                           # 찾는 중: 기억한 작업자
        mine = [i for i in ahead if self._is_mark(m, i, *people[i])]
        return min(mine, key=lambda i: (i != m.id, math.hypot(self._ox + people[i][0] - m.x, people[i][1] - m.y)), default=None)

    def _start_back(self, t, straight=False):
        self.state, self._back_t = "BACK", self._clock - (BACK_TIME if straight else 0.0)
        self._seek_t = self._clock
        self._forget()
        return self._wait_if_none(self._back_cmd(t))

    def _start_find(self, t):
        self.state, self._seek_t = "FIND", self._clock
        self._forget()
        return self._wait_if_none(self._find_cmd(t))

    def _wait_if_none(self, cmd):
        """더 갈 곳이 없으면 멈춰서 기다림."""
        if cmd is not None:
            return cmd
        self.state = "SEARCH"
        return Command(None, None, 0.0)

    def _find_cmd(self, t):
        """기억한 위치 VIEW_DIST 뒤로 가는 명령. 도착했으면 None."""
        dx = self._marks[-1].x - self._ox - VIEW_DIST
        if not valid(t) or abs(dx) <= 0.05:
            return None
        self._arrived = self._arrived or abs(self._lane_y - self.robot_y) <= ARRIVE_TOL
        return Command(math.copysign(LOOKAHEAD, dx) if self._arrived else 0.0, self._lane_y, NORMAL_SPEED)

    def _confirmed(self, robot_y, side_d, t):
        """지금 보는 작업자가 안전한 것을 확인함 → 먼저 마킹한 사람이 남았으면 찾아가고, 없으면 복귀."""
        if len(self._marks) > 1:
            self._done.add(self._marks.pop().id)
            return self._start_find(t)
        return self._start_return(robot_y, side_d)

    def _after(self, cam, beside, side_y, side_out, worker_x, worker_y, worker_d, robot_y, t, worker_id):
        """막은 뒤 (BACK·FIND·SEARCH·RETURN). None이면 해제했거나, 다시 막으러 감 (state가 CUTIN·GUARD)."""
        if self.state == "BACK" and valid(t) and 0 <= t - self._back_t < BACK_TIME:
            return self._back_cmd(t)                 # 대각선 1초는 끝까지
        if cam and worker_d <= LANE_MARGIN:          # 누구든 위험하면 먼저 보호
            self._remember(worker_id, worker_x, worker_y)
            self._forget()
            self.state = "CUTIN"
            return None
        on_line = abs(robot_y - self._lane_y) <= ARRIVE_TOL
        if beside and (not side_out if self.state == "RETURN"
                       else self.state != "BACK" and on_line and self.side_d < SIDE_AWAY):
            if not self._marks or abs(self._marks[-1].x - self._ox) > MARK_DIST:      # 기억한 곳이 아님 → 다른 사람
                self._marks.append(Mark(None, self._ox, side_y, self._clock))
            self._forget()
            self.state = "GUARD"                     # 카메라에 안 보이는 옆에 위험한 작업자
            self._trk.start_side(side_y)
            return None

        m = self._marks[-1] if self._marks else None      # None = 찾기를 포기하고 복귀하는 중
        mine = cam and m is not None and self._is_mark(m, worker_id, worker_x, worker_y)
        if mine:
            m.id, m.x, m.y, m.t = worker_id, self._ox + worker_x, worker_y, self._clock
        if self.state == "RETURN":
            if self._lane_y - robot_y >= LANE_MARGIN:         # 작업자가 아직 보이거나 포기했으면 해제
                return self.release() if m is None or self._clock - m.t <= MARK_SEEN else self._start_back(t, straight=True)
            cmd = self._return_cmd(self.side_d)
            self._lost = self._lost + 1 if cmd.speed == 0 else 0
            return cmd if self._lost < WAIT_FRAMES else self._start_back(t)
        if m is None:                                # 복귀가 막혀서 비켜났음 → 다시 복귀
            return self._start_return(robot_y, self.side_d)
        if not mine and self._clock - self._seek_t >= SEEK_TIME:      # 못 찾음 → 이 작업자는 포기
            self._marks.pop()
            return self._start_find(t) if self._marks else self._start_return(robot_y, self.side_d)
        self._ret = self._ret + 1 if mine else 0
        if self._ret >= RETURN_FRAMES:
            return self._confirmed(robot_y, self.side_d, t)
        if mine or self.state == "SEARCH":
            return Command(None, None, 0.0)
        return self._wait_if_none(self._back_cmd(t) if self.state == "BACK" else self._find_cmd(t))

    def _start_return(self, robot_y, side_d):   # 복귀 시작. 이미 차선에서 20cm 이상이면 바로 해제
        if self._lane_y - robot_y >= LANE_MARGIN:
            return self.release()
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
        self.side_d = self._read_side()
        self.near = self._warning.update(self.side_d if valid(self.side_d) and self.side_d >= 0 else None)
        self._trk.tick(t)
        c = self._cmd
        if valid(t):
            if c is not None and c.speed and self._t is not None and t > self._t:      # 지난 명령으로 앞으로 간 거리
                tx, dy = LOOKAHEAD if c.target_x is None else c.target_x, c.target_y - (self.robot_y or 0.0)
                self._ox += c.speed * min(t - self._t, 0.5) * tx / max(math.hypot(tx, dy), 1e-6)
            self._clock = t
        cmd = None if valid(robot_y) else self._coast(t)     # 차선을 잠깐 놓침 → 하던 동작 계속
        if cmd is None:
            self.robot_y = robot_y if valid(robot_y) else None
            cmd = self._judge(worker_x, worker_y, worker_d, robot_y, t, worker_id)
            if self.robot_y is not None:
                self._seen_t = t if valid(t) else None
        if self.near:                                # 옆에 너무 가까움 → 바퀴 정지
            cmd = Command(None, None, 0.0)
        self._t = t if valid(t) else None
        self._cmd = cmd
        return cmd

    def _coast(self, t):
        """차선을 놓친 프레임: LANE_COAST까지는 로봇 y를 추정하며 하던 동작을 저속으로. 더 오래면 None (정지)."""
        if self.lane_stop or None in (self._seen_t, self._t, self.robot_y) or not valid(t) \
                or not self._t <= t <= self._seen_t + LANE_COAST:
            return None
        stop, cmd = Command(None, None, 0.0), self._cmd
        if self.state == "IDLE" or cmd is None or cmd.speed == 0:
            return stop
        dy, ahead = cmd.target_y - self.robot_y, LOOKAHEAD if cmd.target_x is None else cmd.target_x
        step = cmd.speed * (t - self._t) * abs(dy) / max(math.hypot(ahead, dy), 1e-6)     # 그동안 옆으로 간 거리
        self.robot_y += math.copysign(min(step, abs(dy)), dy)
        if self.state == "BACK":
            return self._back_cmd(t) or stop
        near = valid(self.side_d) and 0 <= self.side_d <= (RETURN_GAP if self.state == "RETURN" else SIDE_DETECT)
        if ahead == 0 and abs(cmd.target_y - self.robot_y) <= ARRIVE_TOL:      # 옆 이동: 목표 줄에 닿음
            return stop
        if near and (self.state == "RETURN" or ahead != 0):                    # 오른쪽에 작업자
            return stop
        return Command(cmd.target_x, cmd.target_y, min(cmd.speed, NORMAL_SPEED))

    def _back_cmd(self, t):
        """물러나기 명령. 시간이 다 됐으면 None."""
        dt = t - self._back_t if valid(t) else -1.0
        if not 0 <= dt < BACK_TIME + BACK_MORE:
            return None
        right = LOOKAHEAD if dt < BACK_TIME \
            and self._lane_y - self.robot_y < LANE_MARGIN + RETURN_MARGIN else 0.0      # 복귀 줄보다 더 오른쪽으로는 안 감
        return Command(-LOOKAHEAD, self.robot_y - right, NORMAL_SPEED)

    def _judge(self, worker_x, worker_y, worker_d, robot_y, t, worker_id):
        """이번 프레임에 잰 값으로 상태와 명령을 정함."""
        side_d = self.side_d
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

        if self.state in ("BACK", "FIND", "SEARCH", "RETURN"):
            cmd = self._after(cam, beside, side_y, side_out, worker_x, worker_y, worker_d, robot_y, t, worker_id)
            if cmd is not None or self.state == "IDLE":
                return cmd

        if self.state == "IDLE":
            if not cam or worker_d > LANE_MARGIN:    # IDLE은 PPC 담당
                return None
            self.state, self._ox = "CUTIN", 0.0
            self._marks, self._done = [Mark(worker_id, worker_x, worker_y, self._clock)], set()

        self._trk.update(cam, beside and self.state == "GUARD", robot_y, worker_x, worker_y, side_d, worker_id)

        # 끝내는 조건: 작업자가 위험구역 밖 (방호 중엔 초음파가 먼저, 단 카메라가 위험구역 안으로 보면 계속 막음)
        if cam and worker_d <= LANE_MARGIN:
            out = False
        elif self.state == "GUARD" and beside:
            out = side_d >= SIDE_AWAY and robot_y - self._lane_y <= ARRIVE_TOL     # 차선 너머에 있으면 먼저 차선으로
        else:
            out = cam
        self._ret = self._ret + 1 if out else 0
        if self._ret >= RETURN_FRAMES:
            if self.state == "GUARD" and beside:     # 옆에 있던 작업자가 멀어짐 → 물러나서 다시 봄
                return self._start_back(t)
            return self._confirmed(robot_y, side_d, t)

        if cam:
            self._lost = 0
            self._last_wx, self._last_wy = worker_x, worker_y
            self._last_danger = worker_d <= LANE_MARGIN
            self._marks[-1] = Mark(worker_id, self._ox + worker_x, worker_y, self._clock)
        elif self.state == "GUARD" and beside:
            self._last_wy = side_y
            self._marks[-1] = Mark(self._marks[-1].id, self._ox, side_y, self._clock)
        # 막는 줄: 차선. 작업자가 차선에 너무 가까우면 차선 너머로 (작업자를 모르면 차선)
        line = self._lane_y if self._last_wy is None else max(self._lane_y, self._last_wy + SIDE_OFFSET)
        # 바로 앞까지 다가갔었고, 그때 작업자가 위험구역 안이었음 (근접 구간 전진·넘겨받기 조건)
        near = self._last_danger and self._last_wx <= HANDOFF_X

        # 작업자가 아직 앞에 보이는데 옆에 잡힌 것 = 안전하게 서 있는 다른 사람 → 무시하고 계속 전진
        other = beside and side_d >= SIDE_AWAY and cam and worker_x >= BESIDE_X

        if self.state == "CUTIN":
            if cam and worker_d > LANE_MARGIN:       # 위험구역 밖: 그 자리에서 기다림 (넘겨받기보다 먼저)
                return Command(None, None, 0.0)
            self._arrived = self._arrived or line - robot_y <= ARRIVE_TOL      # 막는 줄을 지나쳤어도 도착으로 봄
            if not self._arrived:                    # ① 옆 이동 (작업자를 본 적 없으면 정지)
                if self._last_wy is None:
                    return self._lost_frame(t, Command(None, None, 0.0))
                cmd = Command(0.0, line, NORMAL_SPEED)    # 옆으로는 항상 저속
                return cmd if cam else self._lost_frame(t, cmd)
            if beside and near and not other:        # ② 옆에 작업자 → 초음파로 넘겨받아 방호
                self.state = "GUARD"
            elif cam:
                return Command(worker_x, line, FAST_SPEED)
            else:
                return self._lost_frame(t, Command(None, line, NORMAL_SPEED) if near
                                        else Command(None, None, 0.0))

        # GUARD
        if beside and not other:                     # 초음파로 옆에 작업자 → 멈춰서 막음 (막는 줄이 옮겨졌으면 옆으로만)
            self._lost = 0
            if abs(line - robot_y) > ARRIVE_TOL:
                return Command(0.0, line, NORMAL_SPEED)
            return Command(None, None, 0.0)
        if cam:                                      # 작업자가 앞서감 → 다시 옆까지 전진
            return Command(worker_x, line, NORMAL_SPEED)
        return self._lost_frame(t, Command(None, line, NORMAL_SPEED))   # 옆에서 사라짐 → 천천히 따라감

    def _lost_frame(self, t, cmd):
        """카메라·초음파 모두 놓친 프레임. 30프레임 연속이면 찾기 시작."""
        self._lost += 1
        if self._lost >= WORKER_LOST_FRAMES:
            return self._start_find(t) if self._marks[-1].x - self._ox > VIEW_DIST else self._start_back(t)
        return cmd


def wheel_speeds(tx, dy, speed, psi):
    """차선 기준 목표 방향(앞 tx, 왼쪽 dy)과 속도 → 바퀴 속도 [m/s] (좌전, 좌후, 우전, 우후)."""
    dist = math.hypot(tx, dy)
    if speed == 0 or dist < 1e-6:
        return [0.0] * 4
    lx, ly = speed * tx / dist, speed * dy / dist
    vx = math.cos(psi) * lx + math.sin(psi) * ly          # 차선 기준 → 로봇 기준
    vy = -math.sin(psi) * lx + math.cos(psi) * ly
    w = max(-PSI_MAX, min(PSI_MAX, -PSI_GAIN * psi))
    return [vx - vy - w, vx + vy - w, vx + vy + w, vx - vy + w]


def wheel_pwm(speeds):
    """바퀴 속도 [m/s] 4개 → 모터값 4개 (-255~255, Ctrl_Muto 순서). 옆걸음은 SIDE_PWM, 나머지는 LOW_PWM 기준."""
    fl, rl, fr, rr = speeds
    sideways = abs(-fl + rl + fr - rr) > 0.8 * abs(fl + rl + fr + rr)      # 45도 대각선도 옆걸음으로 봄
    pwm = [v / NORMAL_SPEED * (SIDE_PWM if sideways else LOW_PWM) for v in speeds]
    k = min(1.0, 255 / max(1.0, *map(abs, pwm)))          # 255를 넘으면 네 바퀴를 같은 비율로 줄임 (방향 유지)
    return [int(v * k) for v in pwm]


def motor_values(cmd, robot_y, psi=0.0):
    """update()의 명령 → 모터값 4개 (좌전, 좌후, 우전, 우후). psi = 로봇이 차선에서 왼쪽으로 틀어진 각도 [rad].
    목표 x가 0이면 옆으로만, 음수면 뒤로, 양수면 앞으로 가면서 막는 줄을 유지. 정지 명령이면 모두 0."""
    if cmd.speed == 0 or cmd.target_y is None or not valid(robot_y):
        return [0] * 4
    tx = LOOKAHEAD if cmd.target_x is None else cmd.target_x
    return wheel_pwm(wheel_speeds(tx, cmd.target_y - robot_y, cmd.speed, psi))
