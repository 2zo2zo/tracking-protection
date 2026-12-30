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
NEAR = 0.08        # 추종 범위를 이만큼까지 넘으면 멈추지 않고 계속 추종. 더 넘으면 멈추고 옆으로 돌아옴 [m]
KEEP = 0.3         # 작업자를 잠깐 놓치거나 값이 늦으면 직전 모터값을 유지하는 시간 [s]. 넘으면 정지. 끊기면 올리고, 놓친 뒤 너무 가면 내림


class Follow:
    def __init__(self):
        self.reset()

    def reset(self):
        self.ppc, self.why = Mode1Controller(CONFIG), ""
        self.good, self.good_t = None, 0.0      # 마지막으로 정상 추종한 모터값과 그 시간 (None = 유지할 값 없음)

    def step(self, data, side_d):
        """data = coordinate 결과의 to_dict(). 모터값 4개 (좌전, 좌후, 우전, 우후)를 돌려줌."""
        result = self.ppc.update(self.near_edge(data), now=time.monotonic())
        if result.state == "HANDOVER" or result.reason == "check_worker_id":     # cutin에 넘김 / 작업자가 바뀜 → 새로 시작
            self.reset()
        self.why = result.reason
        if result.reason in ("no_measurement", "invalid_time") and self.good and time.monotonic() - self.good_t <= KEEP:
            return self.good
        self.good = None
        if result.reason == "outside_follow_area":
            return self.go_inside(data["robot"], side_d)
        if result.state != "FOLLOW":
            return [0] * 4
        x, y, _ = motor_command(result)
        w = yaw_command(data["robot"]["psi_deg"])
        self.good, self.good_t = [x - y - w, x + y - w, x + y + w, x - y + w], time.monotonic()
        return self.good

    @staticmethod
    def near_edge(data):
        """추종 범위를 NEAR 이내로 넘었으면 로봇이 범위 끝에 있는 것으로 바꾼 data. 아니면 그대로."""
        robot = data["robot"] if data else {}
        if not robot.get("ok") or robot["lane_width"] is None:
            return data
        half, y = robot["lane_width"] / 2, robot["y"]
        edge = min(max(y, CONFIG.margin - half), half - CONFIG.danger_width - CONFIG.margin)
        return data if abs(edge - y) > NEAR else dict(data, robot=dict(robot, y=edge))

    @staticmethod
    def go_inside(robot, side_d):
        """끼어든 뒤 차선 쪽에 서 있으면 추종 범위까지 옆으로 돌아옴. 오른쪽에 사람이 있으면 기다림."""
        if robot["lane_width"] is None:              # 차선이 한쪽만 보여 폭을 모름 → 정지
            return [0] * 4
        half, y = robot["lane_width"] / 2, robot["y"]
        low, high = CONFIG.margin - half + INSIDE, half - CONFIG.danger_width - CONFIG.margin - INSIDE
        if y > high and side_d is not None and side_d <= RETURN_GAP:
            return [0] * 4
        return motor_values(Command(0.0, min(max(y, low), high), NORMAL_SPEED), y, math.radians(robot["psi_deg"]))
