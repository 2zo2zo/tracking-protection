# 후진할 때 뒤에 사람이 있는지 확인 (후면 카메라). 가까워서 카메라 아래로 사라진 사람은 잠깐 기억함

from .command import valid
from .config import REAR_BLIND, REAR_KEEP, REAR_LOST, REAR_SIDE, REAR_STOP, REAR_TAIL, REAR_TARGET


class RearWatch:
    def __init__(self):
        self._people = []       # [x (끼어들기 시작 위치 기준), y (차선 기준), 마지막으로 본 시간]
        self._t = None          # 후면 값이 마지막으로 들어온 시간 [s]

    def see(self, people, ox, now):
        """이번에 본 사람 [(x 로봇 기준, 뒤는 음수, y 차선 기준)]. None = 새 값 없음. ox = 로봇이 앞으로 간 거리."""
        if people is None:
            return
        self._t = now
        new = [[ox + x, y, now] for x, y in people if valid(x) and valid(y)]
        self._people = new + [p for p in self._people if p[0] - ox > -REAR_BLIND and now - p[2] <= REAR_KEEP
                              and all(abs(p[0] - q[0]) + abs(p[1] - q[1]) > 0.3 for q in new)]

    def shift(self, dx):
        """거리 기준점(ox)이 바뀐 만큼 기억도 옮김."""
        for p in self._people:
            p[0] += dx

    def blocked(self, cmd, robot_y, ox, now, target=None):
        """후진 명령대로 가면 안 되는 이유 ("" = 가도 됨). target = 막을 작업자 (x, y)."""
        if cmd is None or cmd.speed == 0 or cmd.target_x is None or cmd.target_x >= 0:
            return ""
        if self._t is None or now - self._t > REAR_LOST:
            return "후면 카메라 값이 안 들어옴"
        for px, y, t in self._people:
            x = px - ox
            if now - t > REAR_KEEP:
                continue
            side = REAR_TARGET if target is not None and abs(x - target[0]) < 0.25 and abs(y - target[1]) < 0.1 else REAR_SIDE
            for i in range(7):                       # REAR_STOP까지 가는 길을 나눠서 확인
                back = REAR_STOP * i / 6
                path_y = robot_y + (cmd.target_y - robot_y) * min(1.0, back / -cmd.target_x)
                if -back - REAR_TAIL <= x <= -back + 0.05 and abs(y - path_y) < side:
                    return "뒤에 사람이 있음"
        return ""
