# 작업자 추종 → 모터값. 추종 판단은 모두 팀 코드(PPC.py, floor_trial.py, follow_input.py)가 하고, 여기서는 값을 넘기고 바퀴 값으로 바꾸기만 함
# PPC → cutin → PPC : cutin이 막는 동안에는 reset()만 부르고, 끝나면 새로 추종 시작
import math
import time

from .follow_input import FollowInput
from .PPC import Mode1Controller


class Follow:
    def __init__(self):
        self.trial, self.input, self.t, self.why = None, None, None, ""

    def reset(self):
        if self.trial:
            self.trial.close()
        self.__init__()

    def step(self, data, side_d=None):
        """data = coordinate 결과의 to_dict(). 모터값 4개 (좌전, 좌후, 우전, 우후)를 돌려줌."""
        if self.trial is None:                       # 연속 추종, 놓치면 다시 찾아 출발, 가까우면 후진, 차선에 맞춰 회전
            self.trial = Mode1Controller.for_floor(clock=time.monotonic, continuous=True, auto_resume=True, allow_reverse=True, lane_yaw=True)
            self.input = FollowInput(self.trial, wall=time.monotonic)
            self.trial.arm()
        if data and data["t"] != self.t:             # 새 화면일 때만 계산. 새 화면이 0.25초 없으면 팀 코드가 정지시킴
            self.t, robot = data["t"], data["robot"]
            workers = [dict(id=w["id"], x=w["x_robot"], y=w["y_robot"], visible=w["src"] == "meas") for w in data["workers"]]
            psi = robot["psi_deg"] if robot["ok"] else None
            self.input.update(dict(t=self.t, workers=workers), dict(t=self.t, valid=psi is not None, angle=math.radians(psi or 0.0)))
        self.why = self.trial.status
        x, y, w = self.trial.command
        return [x - y - w, x + y - w, x + y + w, x - y + w]
