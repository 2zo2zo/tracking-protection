"""main이 보낸 바퀴 모터값으로 로봇 위치(odom)를 추정한다. 로봇에 엔코더가 없어 속도표로 어림한다.

시계를 읽지 않는다. 시각은 모두 부르는 쪽이 준다 (time.monotonic()).

    odom = WheelOdom(cfg)
    odom.set_wheels((fl, rl, fr, rr), t)    # 모터값과 보낸 시각
    odom.message(now)                       # odom 메시지, 쓸 수 없으면 None
"""
import copy
import math

import messages
from motor.drive import Drive


class WheelOdom:
    def __init__(self, cfg):
        self.table, self.max_age = cfg["WHEEL_ODOM"], cfg["MSG_MAX_AGE"]
        # 시작 위치와 위치 더하기는 motor와 같다. ODOM_SCALE은 motor의 명령 속도를 고치는 값이라 속도표에는 곱하지 않는다
        self.drive = Drive({**cfg, "MOTOR": {**cfg["MOTOR"], "ODOM_SCALE": [1.0, 1.0, 1.0]}})
        self.t = None       # 마지막 모터값을 보낸 시각
        self.v = (0.0, 0.0, 0.0)
        self.rolling = 0.0  # 멈춰 있다가 바퀴가 돌기 시작한 뒤 지난 시간. SIDE_DELAY를 넘어야 옆으로 간다

    def set_wheels(self, wheels, t):
        """모터값 (왼쪽 앞, 왼쪽 뒤, 오른쪽 앞, 오른쪽 뒤)과 보낸 시각. 시각이 거꾸로 왔거나 모르는 값(None)이 있으면 무시한다."""
        if None in wheels or self.t is not None and t < self.t:
            return
        if self.t is not None:      # 끊겼던 동안은 어떻게 움직였는지 모르므로 max_age까지만 움직인 것으로 본다
            dt = min(t - self.t, self.max_age)
            self._move(self.drive, dt)
            self.rolling += dt if any(self.v) else 0.0
        fl, rl, fr, rr = wheels
        self.v = (self._speed("AHEAD", (fl + rl + fr + rr) / 4),
                  self._speed("SIDE", (-fl + rl + fr - rr) / 4),
                  self._speed("TURN", (-fl - rl + fr + rr) / 4))
        if not any(wheels):
            self.rolling = 0.0
        elif not self.v[1]:         # 앞뒤로 가거나 도는 중이면 이미 구르고 있어 옆으로도 바로 간다
            self.rolling = self.table["SIDE_DELAY"]
        self.t = t

    def message(self, now):
        """시각 now의 odom 메시지. 모터값을 받은 적이 없거나, 끊겼거나, now가 마지막 모터값보다 앞서면 None."""
        if self.t is None or not 0 <= now - self.t <= self.max_age:
            return None
        drive = copy.copy(self.drive)       # 다음 모터값이 오면 처음부터 다시 더하므로 원본은 그대로 둔다
        self._move(drive, now - self.t)
        return messages.make_odom(drive.x, drive.y, drive.yaw, t=now)

    def _move(self, drive, dt):
        """지금 속도로 dt초 옮긴다. 옆으로 출발할 때 헛도는 시간만큼은 옆으로 가지 않는다."""
        vx, vy, wz = self.v
        if vy and dt:
            vy *= max(0.0, self.rolling + dt - max(self.table["SIDE_DELAY"], self.rolling)) / dt
        drive.v = vx, vy, wz
        drive.integrate(dt)

    def _speed(self, name, value):
        """속도표에서 모터값의 속도. 사이는 직선으로 잇고, 음수는 부호만 바꾼다."""
        u, rows = abs(value), self.table[name]
        low, high = next(((a, b) for a, b in zip(rows, rows[1:]) if u <= b[0]), rows[-2:])
        return math.copysign(low[1] + (u - low[0]) * (high[1] - low[1]) / (high[0] - low[0]), value)
