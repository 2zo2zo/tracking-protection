# coordinate 결과 → 라인 추적(driving.py) → 모터값. main.py의 AUTO 모드가 씀
import time

from . import driving
from .driving import LineTracker, to_pwm

STALE = 0.2      # 진행 방향 카메라의 새 화면이 이 시간 동안 없으면 정지 [s]
if driving.PWM_MIN == 0:      # driving.py를 아직 측정하지 않음 → manual/driving/motor_command.py의 실측(모터값 50 = 앞 0.37, 옆 0.26 m/s)을 씀
    driving.PWM_PER_MPS_X, driving.PWM_PER_MPS_Y = 135.0, 190.0


def lane_robot(res, rear, cone=None):
    """coordinate 결과(CoordinateResult) → driving.py 입력. x_far = 따라가는 왼쪽 테이프가 보이는 가장 먼 거리 [m]."""
    pts = res.lane.pts_right if rear else res.lane.pts_left      # 뒤를 보면 왼쪽 테이프가 오른쪽에 보임
    return {**res.robot, "t": res.t, "cone": cone, "x_far": float(pts[:, 1].max()) if pts is not None and len(pts) else None}


class AutoDrive:
    def __init__(self):
        self.reset()

    def reset(self):
        self.tracker, self.values, self.t, self.last = LineTracker(), [0] * 4, None, time.monotonic()

    def step(self, front, rear, guard=None):
        """front, rear = lane_robot() 결과. 모터값 4개 (좌전, 좌후, 우전, 우후)를 돌려줌.
        guard = 방호 중이면 (모터값, (앞 속도, 왼쪽 속도)). 그동안 라인 추적은 쉬고, None이 되면 원래 간격으로 복귀."""
        now, robot = time.monotonic(), front if self.tracker.direction > 0 else rear
        new = robot is not None and robot["t"] != self.t and now - robot["t"] < STALE
        if new or now - self.last >= STALE:              # 새 화면마다 한 번. 끊기면 차선을 놓친 것으로 → 정지
            cmd, _ = self.tracker.update(*((front, rear) if new else (None, None)), takeover=guard is not None,
                                         guard_cmd=guard[1] if guard else (0.0, 0.0), dt=now - self.last)
            pwm = to_pwm(cmd) if cmd is not None else {}
            self.values, self.last = [pwm.get(w, 0) for w in ("FL", "RL", "FR", "RR")], now
            if new:
                self.t = robot["t"]
        return guard[0] if guard else self.values
