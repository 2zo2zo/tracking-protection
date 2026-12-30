# coordinate 결과 → 라인 추적(driving.py) → 모터값. main.py의 AUTO 모드가 씀
import time

from . import driving
from .driving import LineTracker, to_pwm

CAM_INSIDE = 0.10      # 카메라가 찍어서 넘겨줄 때까지 늦는 시간 [s] (가정, 미측정)
REAR_BACK, REAR_RIGHT = 0.048, 0.018      # 후방 보정의 0점에서 로봇 뒤끝까지, 좌우 가운데까지 (영상의 오른쪽) [m]. 렌즈까지 3.0 cm + 렌즈에서 뒤끝 1.8 cm
STALE = 0.4      # 진행 방향 카메라의 새 화면이 이 시간 동안 없으면 정지 [s]
if driving.PWM_MIN == 0:      # driving.py를 아직 측정하지 않음 → manual/driving/motor_command.py의 실측(모터값 50 = 앞 0.37, 옆 0.26 m/s)을 씀
    driving.PWM_PER_MPS_X, driving.PWM_PER_MPS_Y = 135.0, 190.0


def lane_robot(res, rear, cone=None):
    """coordinate 결과(CoordinateResult) → driving.py 입력. x_far = 따라가는 왼쪽 테이프가 보이는 가장 먼 거리 [m]."""
    pts = res.lane.pts_right if rear else res.lane.pts_left      # 뒤를 보면 왼쪽 테이프가 오른쪽에 보임
    return {**res.robot, "t": res.t, "cone": cone, "x_far": float(pts[:, 1].max()) if pts is not None and len(pts) else None}


def with_late(robot, now):
    """찍은 시각(shot)이 있으면 지금까지 늦은 시간(late)을 넣는다. 라바콘은 따로 찍힌 화면에서 찾은 것이라 따로 센다."""
    if not robot or not robot.get("shot"):
        return robot
    c = robot["cone"]
    return {**robot, "late": now - robot["shot"] + CAM_INSIDE, "cone": c and {**c, "late": now - c.get("shot", robot["shot"]) + CAM_INSIDE}}


def from_rear_end(robot):
    """후방 값의 기준을 보정의 0점에서 로봇 뒤끝의 가운데로 옮김. 전방은 0점이 앞끝의 가운데라 그대로 씀 (실차: 앞뒤의 비키는 거리가 달랐음)."""
    if robot is None:
        return None
    y, x_far, c = robot["y"], robot["x_far"], robot["cone"]
    if c:
        c = {**c, "dist": None if c["dist"] is None else max(0.0, c["dist"] - REAR_BACK), "dy": c["dy"] + REAR_RIGHT}
    return {**robot, "cone": c, "y": None if y is None else y - REAR_RIGHT, "x_far": None if x_far is None else x_far - REAR_BACK}


class AutoDrive:
    def __init__(self):
        self.reset()

    def reset(self):
        self.tracker, self.values, self.t, self.last = LineTracker(), [0] * 4, None, time.monotonic()

    def step(self, front, rear, guard=None):
        """front, rear = lane_robot() 결과. 모터값 4개 (좌전, 좌후, 우전, 우후)를 돌려줌.
        guard = 방호 중이면 (모터값, (앞 속도, 왼쪽 속도)). 그동안 라인 추적은 쉬고, None이 되면 원래 간격으로 복귀."""
        now = time.monotonic()
        front, rear = (with_late(r, now) for r in (front, from_rear_end(rear)))
        robot = front if self.tracker.direction > 0 else rear
        new = robot is not None and robot["t"] != self.t and now - robot["t"] < STALE
        if new or now - self.last >= STALE:              # 새 화면마다 한 번. 끊기면 차선을 놓친 것으로 → 정지
            cmd, _ = self.tracker.update(*((front, rear) if new else (None, None)), takeover=guard is not None,
                                         guard_cmd=guard[1] if guard else (0.0, 0.0), dt=now - self.last)
            pwm = to_pwm(cmd) if cmd is not None else {}
            self.values, self.last = [pwm.get(w, 0) for w in ("FL", "RL", "FR", "RR")], now
            if new:
                self.t = robot["t"]
        return guard[0] if guard else self.values
