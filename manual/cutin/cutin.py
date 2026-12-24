# 김예은 : 끼어들기

# 12.17 최초 생성
# 12.18 코드 작성
# 12.21 문서 기반 검토 및 수정
# 12.22 초음파 센서 + 칼만 필터 통한 작업자 추적 기능 구현
# 12.24 옆 초음파 핀 수정, 옆 접근 경고 (LED + 정지)
# 12.24 ZeroMQ로 값 받기 (step), 라바콘 피하기

# 좌표: 차량 좌표계(coordinate.py), x = 앞쪽 +, y = 두 테이프의 가운데 0, 왼쪽 +
# 차선 = 위험한 쪽인 왼쪽 빨간 테이프. 로봇·작업자는 그 오른쪽에 있음. 작업자-차선 거리 = 왼쪽 테이프 y - 작업자 y (테이프를 넘으면 음수)
# 파일 구성: config(상수) · command(명령·입력 확인) · kalman(칼만) · tracker(작업자 추적) · ultrasonic(오른쪽 초음파) · warning(LED 경고)
#            receive(ZeroMQ 수신) · avoid(라바콘 피하기) · wheels(모터값) · cutin(상태 머신)
# 사용법과 상태 머신 설명: CUTIN.md

import math
import time
from dataclasses import dataclass

from .avoid import ConeAvoider
from .command import Command, valid
from .config import (LANE_MARGIN, FAST_SPEED, NORMAL_SPEED, LANE_OK_FRAMES, LANE_COAST, RETURN_GAP, RETURN_FRAMES, RETURN_MARGIN,
                     ARRIVE_TOL, WORKER_LOST_FRAMES, SIDE_OFFSET, SIDE_DETECT, HANDOFF_X, STRAIGHT_CLEAR,
                     SIDE_AWAY, BESIDE_X, BACK_TIME, BACK_MORE,
                     MARK_DIST, MARK_SEEN, VIEW_DIST, SEEK_TIME, WAIT_FRAMES, LOOKAHEAD)
from .receive import TOPICS, Receiver
from .tracker import WorkerTracker
from .ultrasonic import Ultrasonic
from .warning import SideWarning


@dataclass
class Mark:
    """기억한 작업자. x = 끼어들기 시작 위치 기준 앞쪽 거리 (로봇이 움직인 거리는 명령으로 추정)."""
    id: object
    x: float
    y: float
    t: float


class CutIn:
    TOPICS = TOPICS               # MQ를 만들 때 넘길 토픽

    def __init__(self, read_side=None, set_led=None, mq=None):
        """read_side: 오른쪽 거리 [m]를 돌려주는 함수, set_led: LED를 켜고 끄는 함수 (PC 테스트용).
        read_side가 없으면 로봇의 초음파와 LED를 직접 씀.
        mq: step()에서 값을 받을 MQ. 있으면 초음파는 직접 켜지 않고 받은 값을 씀 (LED는 직접 씀)."""
        self._rx = None if mq is None else Receiver(mq)
        self._sensor = Ultrasonic() if read_side is None and mq is None else None
        self._read_side = read_side or (self._sensor.read if mq is None else lambda: self._rx.side_d)
        self._warning = SideWarning(set_led or (None if read_side is None else lambda on: None))
        self.side_d = None        # 이번 프레임 초음파 거리 [m]
        self.near = False         # 오른쪽 5cm 이내 경고 중 (LED 깜빡임 + 정지)
        self.state = "IDLE"
        self.lane_stop = False    # 차선 유실 정지 (모든 상태보다 우선)
        self.robot_y = None       # 이번 프레임에 쓴 로봇 y (차선을 잠깐 놓치면 추정값, 모르면 None)
        self.straight = False     # 끼어들다 차선을 놓쳐 직진하는 중 (각도를 모르므로 모터값을 구할 때 psi는 0으로)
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
        self._avoid = ConeAvoider()  # 라바콘 피하기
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
        self._avoid.clear()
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

    def step(self):
        """매 프레임 호출. ZeroMQ로 최신 값을 받아 update()로 판단. 반환은 update()와 같음 (MANUAL이 아니면 정지)."""
        r = self._rx
        r.read()
        if not r.manual:                             # 다른 모드이거나 모드를 모름 → 끼어들기 끝, 정지
            self.release()
            self._warning.close()
            self._cmd = Command(None, None, 0.0)
            return self._cmd
        if r.new:
            wid = None if r.robot_y is None else self.pick(r.people, r.lane_y, r.robot_y)
            wx, wy = r.people.get(wid, (None, None))
            self.update(wx, wy, None if wy is None else r.lane_y - wy, r.robot_y, time.monotonic(),
                        None if wx is None else wid, r.cones)
        if not (r.side_ok and r.lane_ok):            # 초음파나 차선 메시지가 끊김 (프로그램·카메라 문제) → 정지
            self._cmd = Command(None, None, 0.0)
        return self._cmd

    def update(self, worker_x, worker_y, worker_d, robot_y, t, worker_id, cones=None):
        """매 프레임 호출. 오른쪽 초음파(side_d)는 여기서 직접 읽음. PPC가 잰 값 [m]:
        worker_x, worker_y  작업자 위치 (카메라)      worker_d 작업자-왼쪽 테이프 거리 (None = 카메라에 작업자 없음)
        robot_y  로봇 y (None = 차선 유실)
        t        프레임 시간 [s] (None·NaN·거꾸로 → 그 프레임 예측 건너뜀)
        worker_id 카메라 작업자의 추적 id. 끼어들기 시작 때 target_id로 고정, 이후 다른 id·None은 작업자 없음
        cones    이번에 본 라바콘 [(앞 x, 로봇 기준 y)] (None = 새 값 없음). 차선을 놓친 동안에도 넘길 것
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
        if self.state == "IDLE":                     # 끼어들기 전에는 지금 보이는 라바콘만 (로봇이 움직인 거리를 모름)
            self._ox = 0.0
            if cones is not None:
                self._avoid.clear()
        y = robot_y if valid(robot_y) else self.robot_y      # 라바콘 y를 차선 기준으로 (로봇이 차선과 나란하다고 봄)
        if cones is not None:
            cones = [(cx, y + cy) for cx, cy in cones if valid(cy)] if y is not None else None
        self._avoid.see(cones, self._ox, self._clock)
        self.straight = False
        cmd = None if valid(robot_y) else self._go_straight(t) or self._coast(t)     # 차선을 잠깐 놓침 → 하던 동작 계속
        if cmd is None:
            self.robot_y = robot_y if valid(robot_y) else None
            cmd = self._judge(worker_x, worker_y, worker_d, robot_y, t, worker_id)
            if self.robot_y is not None:
                self._seen_t = t if valid(t) else None
        cmd = self._around_cones(cmd)
        if self.near:                                # 옆에 너무 가까움 → 바퀴 정지
            cmd = Command(None, None, 0.0)
        self._t = t if valid(t) else None
        self._cmd = cmd
        return cmd

    def _around_cones(self, cmd):
        """명령대로 가면 라바콘에 부딪힐 때 피하는 명령으로 바꿈."""
        if self.state == "IDLE" or self.robot_y is None:
            return cmd
        m = self._marks[-1] if self._marks else None
        goal = None if m is None or self.state in ("RETURN", "BACK") else m.x - self._ox - (VIEW_DIST if self.state == "FIND" else 0.0)
        return self._avoid.plan(cmd, self._ox, self.robot_y, self._lane_y, goal, m and (m.x - self._ox, m.y),
                                forward=self.state != "GUARD" or cmd.target_x != 0)

    def _go_straight(self, t):
        """끼어들다 차선을 놓친 프레임: 바로 직진. 작업자와 부딪힐 줄이면 비킬 만큼만 옆으로 더 간 뒤 직진.
        기억한 작업자 옆까지 왔거나 오른쪽 초음파에 작업자가 잡히면 정지. 끼어드는 중이 아니면 None."""
        if self.state != "CUTIN" or self.lane_stop or None in (self._t, self.robot_y) or not valid(t) or t < self._t:
            return None
        self.straight, c, m = True, self._cmd, self._marks[-1]
        if c is not None and c.speed:                # 그동안 옆으로 간 거리
            dy, ahead = c.target_y - self.robot_y, LOOKAHEAD if c.target_x is None else c.target_x
            step = c.speed * min(t - self._t, 0.5) * abs(dy) / max(math.hypot(ahead, dy), 1e-6)
            self.robot_y += math.copysign(min(step, abs(dy)), dy)
        left = m.x - self._ox                        # 작업자까지 남은 거리
        beside = valid(self.side_d) and 0 <= self.side_d <= SIDE_DETECT \
            and not self._avoid.beside(self._trk.side_y(self.robot_y, self.side_d), self._ox)
        if left <= 0 or (beside and left <= HANDOFF_X):
            return Command(None, None, 0.0)
        if self.robot_y < m.y + STRAIGHT_CLEAR - 0.01:
            return Command(0.0, m.y + STRAIGHT_CLEAR, NORMAL_SPEED)
        return Command(None, self.robot_y, NORMAL_SPEED)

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
        beside = valid(side_d) and 0 <= side_d <= SIDE_DETECT \
            and not self._avoid.beside(self._trk.side_y(robot_y, side_d), self._ox)      # 오른쪽에 무언가 있음 (라바콘 빼고)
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
