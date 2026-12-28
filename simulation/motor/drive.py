"""로봇 속도 -> 메카넘 바퀴 4개의 PWM, 그리고 명령을 더해 구한 추정 위치."""
import math


class Drive:
    def __init__(self, cfg):
        self.m = cfg["MOTOR"]
        self.arm = (cfg["WHEELBASE"] + cfg["WHEEL_TRACK"]) / 2
        self.x = float(cfg["START_X"])
        if cfg["WORK_LANE"] not in (1, 2):
            raise RuntimeError(f"config.yaml의 WORK_LANE은 1이나 2여야 합니다: {cfg['WORK_LANE']!r}")
        side = 1 if cfg["WORK_LANE"] == 1 else -1       # 1차로에서 작업하면 라인의 왼쪽(y > 0)에서 시작한다
        self.y = side * (cfg["LINE_MARGIN"] + cfg["ROBOT_WIDTH"] / 2)
        self.yaw = 0.0
        self.v = (0.0, 0.0, 0.0)

    def set(self, vx, vy, wz):
        """바퀴 PWM [왼쪽 앞, 왼쪽 뒤, 오른쪽 앞, 오른쪽 뒤]. 너무 빠르면 방향을 지키며 줄인다."""
        turn = self.arm * wz
        wheels = [vx - vy - turn, vx + vy - turn, vx + vy + turn, vx - vy + turn]
        k = min(1.0, self.m["MAX_SPEED"] / max(max(map(abs, wheels)), 1e-9))
        self.v = vx * k, vy * k, wz * k
        return [self._pwm(w * k) for w in wheels]

    def _pwm(self, speed):
        if abs(speed) < 1e-3:
            return 0
        dead = self.m["DEAD"]       # 이 값 이하에서는 바퀴가 돌지 않는다
        return round(math.copysign(dead + abs(speed) / self.m["MAX_SPEED"] * (255 - dead), speed))

    def integrate(self, dt):
        """마지막으로 보낸 속도로 dt초 움직였다고 보고 위치를 옮긴다 (엔코더가 없음)."""
        vx, vy, wz = (v * s for v, s in zip(self.v, self.m["ODOM_SCALE"]))
        mid = self.yaw + wz * dt / 2
        self.x += (vx * math.cos(mid) - vy * math.sin(mid)) * dt
        self.y += (vx * math.sin(mid) + vy * math.cos(mid)) * dt
        self.yaw = math.remainder(self.yaw + wz * dt, math.tau)
