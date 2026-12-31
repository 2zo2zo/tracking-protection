# 김예은 : 끼어들기

# 12.17 최초 생성
# 12.18 코드 작성
# 12.21 문서 기반 검토 및 수정
# 12.22 초음파 센서 + 칼만 필터 통한 작업자 추적 기능 구현
# 12.24 옆 초음파 핀 수정, 옆 접근 경고 (LED + 정지)
# 12.24 ZeroMQ로 값 받기 (step), 라바콘 피하기, 작업자는 TARGET으로 받기
# 12.28 작업자가 걷는 속도를 재서, 안 보이는 동안에도 옆에 닿을 때까지 멈추지 않고 끼어들기
# 12.29 작업자를 놓치면 20초 대기 → 뒤로 3초 (초음파에 잡히면 정지) → 복귀. 물러난 뒤 카메라에 위험한 작업자가 보이면 다시 끼어듦
# 12.29 복귀: 후면 카메라로 테이프를 따라 끝까지 후진하고 끼어들기 끝 (LINE). 라바콘이 있으면 오른쪽 → 뒤로 → 왼쪽으로 비켜 감
# 12.30 막은 뒤 오른쪽으로 옮기지 않고, 서 있던 줄 그대로 테이프를 따라 후진 (RETURN 상태 삭제)
# 12.28 끼어드는 중에 다른 작업자가 TARGET으로 들어오면(더 위험한 사람) 그 사람으로 바꿈

# 좌표: 차량 좌표계(coordinate.py), x = 앞쪽 +, y = 두 테이프의 가운데 0, 왼쪽 +
# 차선 = 위험한 쪽인 왼쪽 빨간 테이프. 로봇·작업자는 그 오른쪽에 있음. 작업자-차선 거리 = 왼쪽 테이프 y - 작업자 y (테이프를 넘으면 음수)
# 파일 구성: config(상수) · command(명령·입력 확인) · kalman(칼만) · tracker(작업자 추적) · ultrasonic(오른쪽 초음파, main/control.py가 읽어서 보냄) · warning(LED 경고)
#            receive(ZeroMQ 수신) · avoid(라바콘 피하기) · rear(후진할 때 뒤 확인) · back_line(테이프 따라 후진) · wheels(모터값) · cutin(상태 머신)

import math
import time

from .avoid import ConeAvoider
from .back_drive import BackDrive
from .back_line import BackLine
from .command import Command, valid
from .config import (CENTER_LINE, CENTER_MAX, LANE_INSIDE, LANE_MARGIN, FAST_SPEED, NORMAL_SPEED, LANE_OK_FRAMES, LANE_COAST, RETURN_GAP, AWAY_GAP, RETURN_FRAMES,
                     ARRIVE_TOL, SLOW_X, SIDE_LEAD, SIDE_LIMIT, WORKER_LOST_FRAMES, SIDE_DETECT, SIDE_STOP, PASS_MAX, HANDOFF_X, LANE_DELAY,
                     SIDE_AWAY, BESIDE_X,
                     LOST_TIME, LOST_BACK, SAFE_TIME, KEEP_TIME, CHASE_MAX, LOOKAHEAD, LINE_MIN, LINE_PSI_GAIN, PSI_GAIN, REAR_TOL, KF_CAM_R_FWD, KF_Q_ACC)
from .kalman import Kalman1D
from .rear import RearWatch
from .receive import TOPICS, Receiver
from .tracker import WorkerTracker
from .warning import SideWarning


class CutIn:
    TOPICS = TOPICS               # MQ를 만들 때 넘길 토픽

    def __init__(self, mq=None, set_led=None, use_rear=False):
        """mq: step()에서 값을 받을 MQ. set_led: LED를 켜고 끄는 함수 (PC 테스트용. 없으면 로봇의 LED).
        use_rear: 후면 카메라를 쓸지. True면 뒤에 있는 작업자(worker_x 음수)도 후진해서 막고, 뒤에 사람이 있거나 후면 값이 없으면 후진하지 않음."""
        self._rear = RearWatch() if use_rear else None
        self._line = BackLine()   # 복귀할 때 후면 카메라로 테이프 따라가기
        self._drive = BackDrive()     # 막은 뒤 후진할 때의 바퀴 (모드 2 driving 코드를 베낀 것)
        self.psi = None           # 테이프를 따라 후진하는 중 후면 카메라로 잰 로봇 각도 [rad]. None = 전방 카메라 값을 쓸 것
        self.rear_why = ""        # 후진을 멈춘 이유 ("" = 안 멈춤)
        self._behind = False      # 막을 작업자를 마지막으로 본 곳이 로봇 뒤인지
        self._rx = None if mq is None else Receiver(mq)
        self._warning = SideWarning(set_led)
        self.side_d = None        # 이번 프레임 초음파 거리 [m]
        self.gap = None           # 로봇 y - 작업자 y [m]. 양수 = 작업자가 로봇 오른쪽(차선 안쪽), 음수 = 왼쪽, None = 이번에 못 잼
        self.state = "IDLE"
        self.lane_stop = False    # 차선 유실 정지 (모든 상태보다 우선)
        self.robot_y = None       # 이번 프레임에 쓴 로봇 y (차선을 잠깐 놓치면 추정값, 모르면 None)
        self.straight = False     # 끼어들다 차선을 놓쳐 직진하는 중 (각도를 모르므로 모터값을 구할 때 psi는 0으로)
        self._cmd = None          # 마지막 명령 (놓친 동안 이어 갈 동작)
        self._t = self._seen_t = None   # 마지막 프레임 시간, 차선이 마지막으로 보인 시간 [s]
        self._lane_ok = 0         # 유실 후 연속 정상 인식 프레임 수
        self._back_t = 0.0        # 물러나기 시작한 시간 [s]
        self._line_y = 0.0        # 후진할 줄 y (BACK, LINE)
        self._center_t = 0.0      # 후진이 끝나고 차선 가운데로 옮기기 시작한 시간 [s]
        self._lost_t = 0.0        # 작업자를 놓치기 시작한 시간 [s]
        self._cam_t = 0.0         # 끼어드는 작업자를 카메라로 마지막에 본 시간 [s]
        self._safe_t = None       # 멈춰 기다리는 동안 안전한 작업자만 보이기 시작한 시간 [s]
        self._clock = 0.0         # 마지막으로 받은 정상 시간 [s]
        self._ox = 0.0            # 끼어들기 시작 뒤 앞으로 간 거리 (명령으로 추정) [m]
        self._ret = 0             # 복귀 조건 연속 프레임 수
        self._lost = 0            # 작업자 연속 놓침 프레임 수
        self._last_wx = None      # 작업자까지 남은 앞쪽 거리 (TARGET x. 안 들어오는 동안은 로봇이 간 만큼 뺌)
        self._walk = None         # 작업자가 앞으로 걷는 속도 추정 (끼어들기 시작 위치 기준 칼만 필터)
        self._walked = 0.0        # 안 보이는 동안 작업자가 걸어갔다고 본 거리 (_last_wx에 더한 값) [m]
        self._unseen = 0.0        # 작업자가 안 보이는 채로 앞으로 간 거리 [m]
        self._last_wy = None      # 마지막으로 잰 작업자 y (카메라 또는 방호 중 초음파)
        self._lane_y = 0.0        # 차선(왼쪽 테이프) y, 마지막 값
        self._arrived = False     # 끼어들기: 막는 줄에 도착했는지 (옆 이동 끝)
        self._left = 0.0          # 끼어들기 시작 뒤 왼쪽으로 간 거리 (명령으로 추정) [m]
        self._lefts = []          # 최근 [(시간, _left)]. 카메라 값이 늦는 동안 더 간 거리를 구하는 데 씀
        self._start_y = None      # 끼어들기 시작할 때 로봇 y
        self._hint_y = None       # 마지막으로 안 로봇 y (후면에 테이프가 한 줄만 보일 때 어느 쪽인지 정하는 데 씀)
        self._avoid = ConeAvoider()  # 라바콘 피하기
        self._trk = WorkerTracker()  # 작업자 추적 (id 고정·칼만·걸러내기)

    @property
    def psi_gain(self):
        """바퀴 값을 구할 때 쓸 회전 세기."""
        return LINE_PSI_GAIN if self.state == "LINE" else PSI_GAIN

    @property
    def dodging(self):
        """후진하며 라바콘을 피하는 중이면 움직이는 쪽, 아니면 ""."""
        return self._avoid.dodging if self.state == "LINE" else ""

    def back_wheels(self, front, rear):
        """막은 뒤 후진 중(BACK, LINE)이거나 가운데로 옮기는 중(CENTER)이면 모터값 4개, 아니면 None. step() 다음에 매번 부름. front, rear = auto/driving의 lane_robot() 결과.
        왼쪽 테이프에서 LINE_MIN 안쪽 줄로 테이프 끝까지 후진 (back_drive.py). 끝에 닿으면 오른쪽으로 옮겨 차선 가운데에 서고 끼어들기 끝."""
        if self.state not in ("BACK", "LINE", "CENTER"):
            self._drive.reset()
            return None
        if self.state == "CENTER" and not self._drive.centering:
            self._drive.center()
        values = self._drive.step(front, rear, stop=not (self._cmd and self._cmd.speed))
        if self._drive.done:
            if self.state == "CENTER":
                self.release()
            else:
                self._start_center()
        return values

    def close(self):
        """LED 끄기."""
        self._warning.close()

    @property
    def active(self):
        return self.state != "IDLE"     # 인터럽트 (PPC 추종보다 우선) — IDLE이 아니면 켜짐

    def _forget(self, keep_track=False):
        self._ret = self._lost = 0
        self._last_wx = self._last_wy = self._walk = None
        self._walked = self._unseen = 0.0
        self._arrived = self._behind = False
        if not keep_track:                    # 차선 유실 때는 고정 id·추적 필터 유지
            self._trk.clear()

    @property
    def target_id(self):
        return self._trk.target_id      # 지금 막는 작업자 id

    def release(self):
        """끼어들기 끝. 찾는 중에 바로 끝내고 싶을 때 직접 불러도 됨."""
        self.state = "IDLE"
        self._forget()
        self._avoid.clear()
        return None

    def _start_cutin(self, robot_y):
        self.state, self._left, self._start_y = "CUTIN", 0.0, robot_y
        self._lefts = [(self._clock, 0.0)]

    def _switch(self, robot_y):
        """더 위험한 작업자로 대상을 바꿈: 앞 사람의 기록을 지우고 지금 자리에서 새로 끼어듦."""
        self._forget()
        self._start_cutin(robot_y)

    def _start_back(self, t):
        self.state, self._back_t = "BACK", self._clock
        self._line_y = min(self.robot_y, self._lane_y - LINE_MIN)      # 후진할 줄 (_start_line과 같은 규칙)
        self._forget()
        return self._back_cmd(t) or Command(None, None, 0.0)

    def _start_search(self):
        """작업자를 놓침 → 그 자리에서 기다림. 놓친 지 LOST_TIME이 되면 물러난 뒤 테이프를 따라 후진."""
        self.state, self._safe_t = "SEARCH", None
        self._forget()
        return Command(None, None, 0.0)

    def _see_worker(self, x):
        """카메라로 본 작업자 x: 앞쪽 거리와 걷는 속도를 고침."""
        self._last_wx, self._walked, self._unseen = x, 0.0, 0.0
        r = (KF_CAM_R_FWD[0] + KF_CAM_R_FWD[1] * x * x) ** 2
        if self._walk is None:
            self._walk = Kalman1D(self._ox + x, r)
        else:
            self._walk.update(self._ox + x, r)

    def _moved(self):
        """카메라가 찍은 뒤 지금까지 왼쪽으로 더 간 거리 (명령으로 추정) [m]."""
        self._lefts.append((self._clock, self._left))
        while len(self._lefts) > 1 and self._lefts[1][0] <= self._clock - LANE_DELAY:
            self._lefts.pop(0)
        return self._left - self._lefts[0][1]

    def _near(self):
        """바로 앞까지 다가갔었는지. 안 보이는 동안은 작업자가 걸었을 수도, 섰을 수도 있어 가까운 쪽으로 봄."""
        x = self._last_wx
        return x is not None and (abs(x) if self._behind else x - self._walked) <= HANDOFF_X

    def _after(self, cam, beside, side_y, side_out, robot_y, t, safe):
        """막은 뒤 (BACK·SEARCH·LINE). None이면 해제했거나, 다시 막으러 감 (state가 CUTIN·GUARD)."""
        if self.state == "BACK" and beside:      # 물러나다 초음파에 사람이 잡힘 → 바로 정지
            if side_out:                             # 안전한 사람 → 멈춰서 지켜보다 복귀
                self._lost_t = self._clock
                return self._start_search()
            self._forget()
            self.state = "GUARD"
            self._trk.start_side(side_y)
            return None
        if self.state == "BACK" and valid(t) and 0 <= t - self._back_t < LOST_BACK:
            return self._back_cmd(t)                 # 정한 시간은 끝까지
        if cam:                                      # PPC가 다시 위험하다고 넘김 → 먼저 보호
            self._forget()
            self._start_cutin(robot_y)
            return None
        on_line = abs(robot_y - (self._lane_y - LANE_INSIDE)) <= ARRIVE_TOL
        if beside and not side_out and self.state == "SEARCH" and on_line:
            self._forget()
            self.state = "GUARD"                     # 카메라에 안 보이는 옆에 위험한 작업자
            self._trk.start_side(side_y)
            return None

        if self.state == "CENTER":
            return self._center_cmd(robot_y)
        if self.state == "LINE":                     # 테이프를 따라 후진 (끝에 닿으면 _judge에서 가운데로 옮기기 시작)
            return self._line_cmd()
        if self.state == "BACK":                     # 다 물러남 → 테이프를 따라 후진
            return self._start_line(robot_y)
        # SEARCH: 안전한 작업자만 계속 보이면 바로 복귀, 아무도 안 보인 지 LOST_TIME이 되면 물러난 뒤 복귀
        if safe or beside:
            self._lost_t = self._clock
        elif self._clock - self._lost_t >= LOST_TIME:
            return self._start_back(t)
        if not (safe or beside and side_out):
            self._safe_t = None
        elif self._safe_t is None:
            self._safe_t = self._clock
        elif self._clock - self._safe_t >= SAFE_TIME:
            return self._start_line(robot_y)
        return Command(None, None, 0.0)

    def _start_line(self, robot_y):
        """복귀 시작: 테이프를 따라 끝까지 후진. 후면 카메라를 안 쓰면 여기서 해제."""
        if self._rear is None:
            return self.release()
        self.state = "LINE"
        self._line_y = min(robot_y, self._lane_y - LINE_MIN)      # 테이프에서 LINE_MIN 안쪽 (이미 더 오른쪽이면 그 줄 그대로)
        self._forget()
        self._line.start(self._ox, self._clock)
        self._avoid.start_back()
        return self._line_cmd()

    def _start_center(self):
        """후진 끝 → 오른쪽으로 옮겨 차선 가운데로. 다 옮기면 끼어들기 끝."""
        self.state, self._center_t = "CENTER", self._clock
        self._cmd = Command(None, None, 0.0)
        return self._cmd

    def _center_cmd(self, robot_y):
        """가운데로 옮기기. 오른쪽에 사람이 가까이 있으면 기다림."""
        near = valid(self.side_d) and 0 <= self.side_d <= RETURN_GAP and not self._avoid.beside(self._trk.side_y(robot_y, self.side_d), self._ox)
        return Command(None, None, 0.0) if near else Command(0.0, self._lane_y - CENTER_LINE, NORMAL_SPEED)

    def _line_cmd(self):
        if not self._line.go(self._clock):
            return Command(None, None, 0.0)
        return Command(-LOOKAHEAD, self._line_y, NORMAL_SPEED)

    def step(self, rear_line=None):
        """매 프레임 호출. ZeroMQ로 최신 값을 받아 update()로 판단. 반환은 update()와 같음 (MANUAL이 아니면 정지). rear_line은 update()에 그대로 넘김."""
        r = self._rx
        r.read()
        if not r.manual:                             # 다른 모드이거나 모드를 모름 → 끼어들기 끝, 정지
            self.release()
            self._warning.close()
            self._cmd = Command(None, None, 0.0)
            return self._cmd
        if r.new:
            self.update(r.target_x, r.target_y, r.lane_y, r.robot_y, time.monotonic(), r.target_id, r.side_d, r.cones, r.rear, r.safe, rear_line)
        if not (r.side_ok and r.lane_ok):            # 초음파나 차선 메시지가 끊김 (프로그램·카메라 문제) → 정지
            self._cmd = Command(None, None, 0.0)
        return self._cmd

    def update(self, worker_x, worker_y, lane_y, robot_y, t, worker_id, side_d, cones=None, rear=None, safe=False, rear_line=None):
        """매 프레임 호출. 잰 값 [m]:
        worker_x, worker_y  막을 작업자 위치 (TARGET). PPC가 위험하다고 판단한 사람만 넘어옴 → 들어오면 끼어듦. None = 없음
        lane_y   왼쪽 테이프 y      robot_y  로봇 y (None = 차선 유실)
        t        프레임 시간 [s] (None·NaN·거꾸로 → 그 프레임 예측 건너뜀)
        worker_id 카메라 작업자의 추적 id. 끼어드는 중에 다른 id가 들어오면 그 사람으로 대상을 바꿈 (None은 작업자 없음)
        side_d   오른쪽 초음파 거리 (None = 못 잼)
        cones    이번에 본 라바콘 [(앞 x (뒤는 음수), 로봇 기준 y)] (None = 새 값 없음). 차선을 놓친 동안에도 넘길 것
        rear     이번에 후면 카메라로 본 사람 전원 [(x 로봇 기준, 뒤는 음수, y 차선 기준)] (None = 새 값 없음). use_rear일 때만 씀
        safe     작업자가 보이는데 모두 안전한지 (차선에서 20cm 초과). 놓친 뒤 멈춰 있을 때 복귀해도 되는지 봄
        rear_line 후면 카메라로 본 차선 (auto/driving의 lane_robot() 결과. None = 없음). 복귀할 때 테이프 끝까지 후진하는 데 씀
        추적: 칼만 필터로 작업자 위치·속도를 예측해, 예측과 너무 다른 카메라·초음파 값은 없던 것으로 처리.
        None·NaN·무한대·숫자 아닌 값·True/False, 음수 side_d는 못 잰 값으로 본다 (음수 worker_x는 use_rear일 때만 씀).
        반환: Command 또는 None (해제 상태 → PPC 작업자 추종)."""
        self.side_d = side_d
        self._warning.update(self.side_d if valid(self.side_d) and self.side_d >= 0 else None)
        self._trk.tick(t)
        c = self._cmd
        if valid(t):
            if c is not None and c.speed and self._t is not None and t > self._t:      # 지난 명령으로 앞으로 간 거리
                tx, dy = LOOKAHEAD if c.target_x is None else c.target_x, c.target_y - (self.robot_y or 0.0)
                step = c.speed * min(t - self._t, 0.5) / max(math.hypot(tx, dy), 1e-6)
                went = step * tx
                self._ox += went
                self._left += step * dy
                if self._last_wx is not None:
                    self._last_wx -= went
                self._unseen += max(0.0, went)
            if self._walk is not None and self._t is not None and t > self._t:
                dt = min(t - self._t, 0.5)
                self._walk.predict(dt, KF_Q_ACC)
                if self.state == "CUTIN" and self._last_wx is not None and not self._behind:      # 작업자도 걸어간 만큼 (보이면 아래에서 잰 값으로 바뀜)
                    walk = dt * max(0.0, min(self._walk.v, 0.9 * FAST_SPEED))
                    self._last_wx += walk
                    self._walked += walk
            self._clock = t
        if self.state == "IDLE":                     # 끼어들기 전에는 지금 보이는 라바콘만 (로봇이 움직인 거리를 모름)
            if self._rear is not None:
                self._rear.shift(-self._ox)
            self._ox = 0.0
            if cones is not None:
                self._avoid.clear()
        self._line.see(rear_line, self._ox, self._clock)
        self._front_ok, self.psi = valid(robot_y), None
        # 테이프를 따라 후진하는 중에는 후면 카메라 값으로 (안 보이면 전방 값). 막은 뒤 전방에서 차선을 놓쳤을 때도 후면 값으로 복귀
        rear_lane = self.state == "LINE" or not self._front_ok and self.state in ("GUARD", "SEARCH", "BACK")
        pose = self._line.pose(self._clock, self._hint_y, self._lane_y) if rear_lane else None
        if pose is not None:
            robot_y, self.psi = pose
        elif self._front_ok and self.state == "CUTIN":
            robot_y += self._moved()
        y = robot_y if valid(robot_y) else self.robot_y      # 라바콘 y를 차선 기준으로 (로봇이 차선과 나란하다고 봄)
        if cones is not None:
            cones = [(cx, y + cy) for cx, cy in cones if valid(cy)] if y is not None else None
        self._avoid.see(cones, self._ox, self._clock)
        if self._rear is not None:
            self._rear.see(rear, self._ox, self._clock)
        self.straight, self.gap = False, None
        if not valid(robot_y) and self._last_wx is not None and valid(worker_x) and worker_id == self.target_id:
            self._see_worker(worker_x)               # 차선은 놓쳤어도 작업자까지 거리는 받은 값으로
        cmd = None if valid(robot_y) else self._go_straight(t, valid(worker_x) and worker_id == self.target_id) or self._coast(t)     # 차선을 잠깐 놓침 → 하던 동작 계속
        if cmd is None:
            self.robot_y = robot_y if valid(robot_y) else None
            cmd = self._judge(worker_x, worker_y, lane_y, robot_y, t, worker_id, safe)
            if self.robot_y is not None:
                self._seen_t = t if valid(t) else None
        cmd = self._around_cones(cmd)
        self.rear_why = ""
        if self._rear is not None and self.robot_y is not None:      # 후진하기 전에 뒤 확인
            target = None if None in (self._last_wx, self._last_wy) else (self._last_wx, self._last_wy)
            self.rear_why = self._rear.blocked(cmd, self.robot_y, self._ox, self._clock, target)
            if self.rear_why:
                cmd = Command(None, None, 0.0)
        if self.robot_y is not None:
            self._hint_y = self.robot_y
        self._t = t if valid(t) else None
        self._cmd = cmd
        return cmd

    def _around_cones(self, cmd):
        """명령대로 가면 라바콘에 부딪힐 때 피하는 명령으로 바꿈."""
        if self.state in ("IDLE", "CENTER") or self.robot_y is None:
            return cmd
        if self.state == "LINE":                     # 후진: 오른쪽 → 뒤로 → 왼쪽
            busy = valid(self.side_d) and 0 <= self.side_d <= RETURN_GAP and not self._avoid.beside(self._trk.side_y(self.robot_y, self.side_d), self._ox)
            return self._avoid.back(cmd, self._ox, self.robot_y, self._lane_y, busy)
        x = self._last_wx
        goal = None if self.state == "BACK" else LOOKAHEAD if x is None else max(0.0, x) if self._behind else x
        return self._avoid.plan(cmd, self._ox, self.robot_y, self._lane_y, goal, None if x is None else (x, self._last_wy),
                                forward=self.state != "GUARD" or cmd.target_x != 0)

    def _go_straight(self, t, cam):
        """끼어들다 차선을 놓친 프레임: 옆으로는 더 가지 않고 직진만.
        기억한 작업자 옆까지 왔거나, 작업자가 카메라에서 사라진 뒤 오른쪽 초음파에 25cm 이내로 잡히면 정지. 끼어드는 중이 아니면 None."""
        if self.state != "CUTIN" or self.lane_stop or None in (self._t, self.robot_y, self._last_wx) or not valid(t) or t < self._t:
            return None
        self.straight, c = True, self._cmd
        if c is not None and c.speed:                # 그동안 옆으로 간 거리
            dy, ahead = c.target_y - self.robot_y, LOOKAHEAD if c.target_x is None else c.target_x
            step = c.speed * min(t - self._t, 0.5) * abs(dy) / max(math.hypot(ahead, dy), 1e-6)
            self.robot_y += math.copysign(min(step, abs(dy)), dy)
        beside = not cam and valid(self.side_d) and 0 <= self.side_d <= SIDE_STOP \
            and not self._avoid.beside(self._trk.side_y(self.robot_y, self.side_d), self._ox)
        if beside and self._near():                  # 작업자 옆 → 방호
            self.state = "GUARD"
            return Command(None, None, 0.0)
        if self._last_wx <= -PASS_MAX or self._unseen >= CHASE_MAX:      # 지나침 → 멈춰서 기다리다 복귀
            return self._lost_frame(t, Command(None, None, 0.0))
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
            if valid(self.side_d) and 0 <= self.side_d <= SIDE_DETECT:
                return stop
            return self._back_cmd(t) or stop
        near = valid(self.side_d) and 0 <= self.side_d <= SIDE_DETECT
        if ahead == 0 and abs(cmd.target_y - self.robot_y) <= ARRIVE_TOL:      # 옆 이동: 목표 줄에 닿음
            return stop
        if near and ahead != 0:                    # 오른쪽에 작업자
            return stop
        return Command(cmd.target_x, cmd.target_y, min(cmd.speed, NORMAL_SPEED))

    def _back_cmd(self, t):
        """물러나기 명령. 시간이 다 됐으면 None."""
        dt = t - self._back_t if valid(t) else -1.0
        if not 0 <= dt < LOST_BACK:
            return None
        return Command(-LOOKAHEAD, self._line_y, NORMAL_SPEED)

    def _judge(self, worker_x, worker_y, lane_y, robot_y, t, worker_id, safe):
        """이번 프레임에 잰 값으로 상태와 명령을 정함."""
        side_d = self.side_d
        if self.state == "LINE" and self._line.end(self._clock, self._front_ok):      # 테이프 끝 → 차선 가운데로
            self.lane_stop = False
            return self._start_center()
        if self.state == "CENTER" and self._clock - self._center_t >= CENTER_MAX:      # 못 옮김 → 그 자리에서 끝, PPC가 이어받음
            self.lane_stop = False
            return self.release()
        if not valid(robot_y):                      # 차선 유실 → 정지, 카운트·마지막 작업자 초기화 (state 유지)
            self.lane_stop, self._lane_ok = True, 0
            self._forget(keep_track=True)
            return Command(None, None, 0.0)
        if self.lane_stop:                           # 연속 3프레임 정상 인식 후 해제 → 이번 값으로 재판단
            self._lane_ok += 1
            if self._lane_ok < LANE_OK_FRAMES:
                return Command(None, None, 0.0)
            self.lane_stop = False

        cam = valid(worker_y) and valid(worker_x) and (worker_x >= 0 or self._rear is not None)      # PPC가 넘긴 위험한 작업자가 있음
        beside = valid(side_d) and 0 <= side_d <= SIDE_DETECT \
            and not self._avoid.beside(self._trk.side_y(robot_y, side_d), self._ox)      # 오른쪽에 무언가 있음 (라바콘 빼고)
        if cam and self.state in ("CUTIN", "GUARD") and None not in (worker_id, self.target_id) and worker_id != self.target_id:
            self._switch(robot_y)
        cam, beside = self._trk.check(cam, beside, robot_y, worker_x, worker_y, side_d, worker_id,
                                      self.state in ("CUTIN", "GUARD"))
        if valid(lane_y):
            self._lane_y = lane_y
        side_y = self._trk.side_y(robot_y, side_d) if beside else None          # 초음파로 본 작업자 y
        side_out = beside and self._lane_y - side_y > LANE_MARGIN                # 초음파로 본 작업자가 위험구역 밖
        seen_y = worker_y if cam else side_y                                   # 매 프레임 옆 간격: 카메라 먼저, 안 보이면 초음파
        self.gap = None if seen_y is None else robot_y - seen_y

        if self.state in ("BACK", "SEARCH", "LINE", "CENTER"):
            cmd = self._after(cam, beside, side_y, side_out, robot_y, t, safe)
            if cmd is not None or self.state == "IDLE":
                return cmd

        if self.state == "IDLE":
            if not cam:                              # IDLE은 PPC 담당
                return None
            self._start_cutin(robot_y)               # _ox는 IDLE 동안 0

        self._trk.update(cam, beside and self.state == "GUARD", robot_y, worker_x, worker_y, side_d, worker_id)

        # 방호 중 작업자가 로봇 오른쪽으로 20cm 넘게 멀어지고 위험구역도 벗어남 → 복귀 (PPC가 위험하다고 넘기는 동안은 계속 막음)
        out = not cam and self.state == "GUARD" and side_out and self.gap > AWAY_GAP
        self._ret = self._ret + 1 if out else 0
        if self._ret >= RETURN_FRAMES:
            return self._start_line(robot_y)

        if cam:
            self._lost, self._cam_t = 0, self._clock
            self._see_worker(worker_x)
            self._last_wy, self._behind = worker_y, worker_x < 0
        elif self.state == "GUARD" and beside:
            self._last_wx, self._last_wy = 0.0, side_y
        # 막는 줄: 로봇 몸이 차선을 넘지 않는 가장 왼쪽 줄 (작업자가 차선에 가까워도 더 가지 않음)
        line = self._lane_y - LANE_INSIDE
        # 바로 앞까지 다가갔었음 (근접 구간 전진·넘겨받기 조건)
        near = self._near()
        # 끼어드는 중 안 보임 → 작업자가 걷던 속도로 계속 간다고 보고 옆에 닿을 때까지 따라감 (안전한 사람만 보이면 안 따라감)
        chase = self.state == "CUTIN" and self._last_wx is not None and not (cam or safe or self._behind) and self._unseen < CHASE_MAX
        go_on = near or chase or self._last_wx is not None and self._clock - self._cam_t < KEEP_TIME      # 멀리서 잠깐 안 보인 것 → 멈추지 않고 계속

        # 작업자가 아직 앞에 보이는데 옆에 잡힌 것 = 안전하게 서 있는 다른 사람 → 무시하고 계속 전진
        other = beside and side_d >= SIDE_AWAY and cam and abs(worker_x) >= BESIDE_X

        if self.state == "CUTIN":
            lead = ARRIVE_TOL if self._behind else SIDE_LEAD      # 밀리는 만큼 미리 끝냄. 남은 거리가 이보다 짧으면 옆걸음 없이 앞으로 가며 맞춤
            self._arrived = self._arrived or line - robot_y <= lead      # 막는 줄을 지나쳤어도 도착으로 봄. 남은 거리는 앞으로 가며 맞춤
            if self._behind and line - robot_y > REAR_TOL:       # 후진은 줄에 정확히 맞춘 다음 (작업자를 스치지 않게)
                self._arrived = False
            # 갈 만큼 갔는데도 줄에 안 닿은 것으로 나옴 (차선을 잘못 봄) → 더 가지 않고 정지
            if line - robot_y > ARRIVE_TOL and self._left > SIDE_LIMIT * max(line - self._start_y, ARRIVE_TOL):
                stop = Command(None, None, 0.0)
                return stop if cam else self._lost_frame(t, stop)
            if not self._arrived:                    # ① 옆 이동 (작업자를 본 적 없으면 정지)
                if self._last_wy is None:
                    return self._lost_frame(t, Command(None, None, 0.0))
                cmd = Command(0.0, line, NORMAL_SPEED)    # 옆으로는 항상 저속
                return cmd if cam or chase else self._lost_frame(t, cmd)
            here = near and (self._behind or not cam and beside and side_d <= SIDE_STOP)      # 앞에 있던 작업자가 카메라에서 사라진 뒤 초음파 25cm 이내
            if beside and here and not other:        # ② 옆에 작업자 → 초음파로 넘겨받아 방호
                self.state = "GUARD"
            elif cam:
                return Command(worker_x, line, NORMAL_SPEED if self._behind or worker_x <= SLOW_X else FAST_SPEED)      # 가까우면 감속
            elif self._behind:                       # 후면 카메라 아래로 들어감 → 옆에 올 때까지 뒤로 (지나쳤을 만큼 갔으면 정지)
                return self._lost_frame(t, Command(-LOOKAHEAD, line, NORMAL_SPEED) if go_on and self._last_wx < BESIDE_X
                                        else Command(None, None, 0.0))
            else:                                    # 카메라 아래로 들어감 → 초음파가 작업자 옆에 올 때까지만 가고 정지
                go = go_on and self._last_wx > -PASS_MAX and self._unseen < CHASE_MAX
                cmd = Command(None, line, NORMAL_SPEED) if go else Command(None, None, 0.0)
                return cmd if go and chase else self._lost_frame(t, cmd)

        # GUARD: 정지. 작업자가 앞서가는 것이 카메라에 보일 때만 따라가서 다시 옆에 섬
        stop = Command(None, None, 0.0)
        if beside and not other:
            self._lost = 0
            return stop
        keep = min(max(line, robot_y - ARRIVE_TOL), robot_y + ARRIVE_TOL)      # 따라가는 동안 옆으로는 조금씩만 (차선을 잘못 봐도 옆으로 멀리 안 감)
        if cam:                                      # 작업자가 앞서감 → 다시 옆까지 전진
            return Command(worker_x, keep, NORMAL_SPEED)
        return self._lost_frame(t, stop)             # 안 보이면 다시 출발하지 않음

    def _lost_frame(self, t, cmd):
        """카메라·초음파 모두 놓친 프레임. 30프레임 연속이면 그 자리에 멈춰서 기다림."""
        if self._lost == 0:
            self._lost_t = self._clock
        self._lost += 1
        return self._start_search() if self._lost >= WORKER_LOST_FRAMES else cmd
