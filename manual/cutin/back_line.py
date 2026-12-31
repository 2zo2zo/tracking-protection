# 복귀할 때 후면 카메라로 왼쪽 빨간 테이프를 따라 테이프 끝까지 후진하기 (끝 판단은 auto/driving/driving.py의 _check_end, _move를 옮긴 것)

import math

from .command import valid
from .config import END_FRAMES, END_STOP, LINE_GONE, LINE_LOST, REAR_BACK, REAR_RIGHT, X_END, X_LEARN, X_SKIP


class BackLine:
    def __init__(self):
        self._stamp = None          # 마지막으로 받은 후면 화면의 시간
        self._line = None           # 마지막으로 찾은 차선 (y 차선 가운데가 0·왼쪽 +, psi [rad], 양쪽 테이프가 다 보였는지)
        self._seen_t = -math.inf    # 그 시간 [s]
        self._scale = 1.0           # 실제로 간 거리 / 명령한 거리 (테이프가 보이는 동안 배움)
        self.start(0.0, 0.0)

    def start(self, ox, now):
        """후진 시작. ox = 로봇이 앞으로 간 거리 (뒤로 가면 줄어듦)."""
        self._start_t, self._ox = now, ox
        self._near = 0              # 끝이 가깝다고(또는 아니라고) 연속으로 본 화면 수
        self._left = None           # 테이프 끝까지 남은 거리 [m]. None = 아직 멂
        self._learn = [None, 0.0]   # 배우기 시작한 때의 테이프 길이, 그 뒤(시작 전이면 후진을 시작한 뒤) 명령한 거리 [m]
        self._far = 0.0             # 끝이 가깝다고 본 화면의 남은 거리 (END_FRAMES를 채우기 전에 테이프가 안 보이게 되면 씀) [m]

    def see(self, line, ox, now):
        """후면 차선 값 (auto/driving의 lane_robot() 결과: ok, y, psi_deg, lane_mode, x_far, t). 뒤를 보므로 y는 좌우가 반대."""
        back, self._ox = self._ox - ox, ox               # 지난번보다 뒤로 간 거리 (명령으로 추정)
        self._learn[1] += back
        if self._left is not None:
            self._left -= back * self._scale
        self._far -= back * self._scale
        if line is None or line["t"] == self._stamp:
            return
        self._stamp = line["t"]
        if not line["ok"] or not valid(line["y"]) or not valid(line["psi_deg"]):
            if self._left is None and self._near:        # 끝이 가까워 보이다가 너무 짧아져 차선으로 안 잡힘
                self._left = self._far
            return
        self._line, self._seen_t = (REAR_RIGHT - line["y"], math.radians(line["psi_deg"]), line["lane_mode"] == "both"), now
        far = line["x_far"]
        if not valid(far):
            return
        far -= REAR_BACK                                 # 후방 보정의 0점 → 로봇 뒤끝에서 잰 거리 (모드 2와 같은 기준)
        start, gone = self._learn
        if far < X_LEARN and (gone > X_SKIP if start is None else far > start):
            self._learn = [far, 0.0]
        elif start is not None and gone > X_SKIP:
            self._scale = max(0.5, min(2.0, (start - far) / gone))
        near = far < X_END
        if near:
            self._far = far
        self._near = self._near + 1 if near == (self._left is None) else 0
        if self._near >= END_FRAMES:
            self._near, self._left = 0, far if near else None
        elif near and self._left is not None:
            self._left = far

    def seen(self, now):
        return now - self._seen_t <= LINE_LOST

    def pose(self, now, robot_y, lane_y):
        """후면 카메라로 잰 (로봇 y, 각도). 안 보이면 None. robot_y = 지금까지의 로봇 y (한쪽 테이프만 보여 좌우를 착각한 것을 바로잡음)."""
        if not self.seen(now):
            return None
        y, psi, both = self._line
        if not both and valid(robot_y) and lane_y > 0:
            y += 2 * lane_y * round((robot_y - y) / (2 * lane_y))
        return y, psi

    def go(self, now):
        """더 후진해도 되는지: 테이프가 보이거나, 끝 가까이라 남은 거리를 세는 중."""
        return self._left is not None or self.seen(now)

    def end(self, now, lane_ok):
        """테이프 끝까지 왔는지. 테이프가 LINE_GONE 동안 안 보여도 끝으로 봄. lane_ok = 전방 카메라로 차선이 보이는지."""
        if self._left is not None and self._left <= END_STOP:
            return True
        return now - max(self._seen_t, self._start_t) >= LINE_GONE and (self._left is None or not lane_ok)
