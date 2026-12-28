# 작업자 추종(PPC) → 모터값. PPC → cutin → PPC : cutin이 막는 동안에는 reset()만 부르고, 끝나면 새로 추종 시작
import math
import time

from manual.cutin.command import Command
from manual.cutin.config import LANE_MARGIN, NORMAL_SPEED, RETURN_GAP
from manual.cutin.wheels import motor_values
from .motor_command import motor_command
from .PPC import Config, Mode1Controller, yaw_command

CONFIG = Config(danger_width=LANE_MARGIN)      # 위험 기준을 cutin과 같은 20cm로
INSIDE = 0.02      # 추종 범위로 돌아올 때 안쪽으로 더 들어갈 거리 [m]


class Follow:
    def __init__(self):
        self.reset()

    def reset(self):
        self.ppc, self.why = Mode1Controller(CONFIG), ""

    def step(self, data, side_d):
        """data = coordinate 결과의 to_dict(). 모터값 4개 (좌전, 좌후, 우전, 우후)를 돌려줌."""
        result = self.ppc.update(data, now=time.monotonic())
        if result.state == "HANDOVER" or result.reason == "check_worker_id":     # cutin에 넘김 / 작업자가 바뀜 → 새로 시작
            self.reset()
        self.why = result.reason
        if result.reason == "outside_follow_area":
            return self.go_inside(data["robot"], side_d)
        if result.state != "FOLLOW":
            return [0] * 4
        x, y, _ = motor_command(result)
        w = yaw_command(data["robot"]["psi_deg"])
        return [x - y - w, x + y - w, x + y + w, x - y + w]

    @staticmethod
    def go_inside(robot, side_d):
        """끼어든 뒤 차선 쪽에 서 있으면 추종 범위까지 옆으로 돌아옴. 오른쪽에 사람이 있으면 기다림."""
        half, y = robot["lane_width"] / 2, robot["y"]
        low, high = CONFIG.margin - half + INSIDE, half - CONFIG.danger_width - CONFIG.margin - INSIDE
        if y > high and side_d is not None and side_d <= RETURN_GAP:
            return [0] * 4
        return motor_values(Command(0.0, min(max(y, low), high), NORMAL_SPEED), y, math.radians(robot["psi_deg"]))
