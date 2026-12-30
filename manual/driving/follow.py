# 작업자 추종 → 모터값. 추종 판단은 모두 팀 코드(PPC.py, floor_trial.py, follow_input.py)가 하고, 여기서는 값을 넘기고 바퀴 값으로 바꾸기만 함
# PPC → cutin → PPC : 추종하지 않는 동안에는 watch()만 부르고, 끝나면 새로 추종 시작
import math
import time
from collections import deque

from .follow_input import FollowInput
from .PPC import Mode1Controller


class Follow:
    def __init__(self):
        self.trial, self.input, self.why = None, None, ""
        self.recent, self.past = deque(maxlen=3), None      # 최근 3화면의 좌표, 그 화면들을 확인하는 동안의 시간 (None = 지금)

    def reset(self):
        if self.trial:
            self.trial.close()
        self.trial, self.why = None, ""

    def watch(self, data):
        """추종하지 않는 동안 (정지, 끼어들기) 부름. 최근 화면만 기억해 두어 시작할 때 기다리지 않게 함."""
        self.reset()
        self.is_new(data)

    def is_new(self, data):
        """새 화면이면 기억하고 True."""
        if not data or self.recent and data["t"] == self.recent[-1]["t"]:
            return False
        self.recent.append(data)
        return True

    def clock(self):
        return time.monotonic() if self.past is None else self.past

    def start(self):
        """추종 시작. 연속 추종, 놓치면 다시 찾아 출발, 가까우면 후진, 차선에 맞춰 회전."""
        seen = [d for d in self.recent if time.monotonic() - self.recent[-1]["t"] < 0.25]      # 마지막 화면이 오래됐으면 안 씀
        self.past = seen[0]["t"] - 0.001 if seen else None
        self.trial = Mode1Controller.for_floor(clock=self.clock, continuous=True, auto_resume=True, allow_reverse=True, lane_yaw=True)
        self.input = FollowInput(self.trial, wall=self.clock)
        self.trial.arm()
        for d in seen:                               # 팀 코드의 3화면 확인을 기억해 둔 화면으로 바로 함
            self.past = d["t"]
            self.feed(d)
        self.past = None

    def feed(self, data):
        robot = data["robot"]
        workers = [dict(id=w["id"], x=w["x_robot"], y=w["y_robot"], visible=w["src"] == "meas") for w in data["workers"]]
        psi = robot["psi_deg"] if robot["ok"] else None
        self.input.update(dict(t=data["t"], workers=workers), dict(t=data["t"], valid=psi is not None, angle=math.radians(psi or 0.0)))

    def step(self, data, side_d=None):
        """data = coordinate 결과의 to_dict(). 모터값 4개 (좌전, 좌후, 우전, 우후)를 돌려줌."""
        new = self.is_new(data)
        if self.trial is None:
            self.start()
        elif new:                                    # 새 화면일 때만 계산. 새 화면이 0.25초 없으면 팀 코드가 정지시킴
            self.feed(data)
        self.why = self.trial.status
        x, y, w = self.trial.command
        return [x - y - w, x + y - w, x + y + w, x - y + w]
