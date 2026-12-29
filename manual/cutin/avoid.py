# 라바콘 피하기: 본 라바콘을 기억해 두고, 부딪힐 명령이면 비켜 가는 명령으로 바꿈
#   오른쪽(작업구역)으로 먼저 피함 → 작업자와 가까우면 왼쪽(차선 너머) → 둘 다 안 되면 정지
#   복귀하며 테이프를 따라 후진할 때는 back(): 오른쪽 → 뒤로 → 왼쪽으로 한 번씩 움직여 비켜 간 뒤 계속 후진
#   작업자 바로 옆 막는 자리에 라바콘이 있으면 그 앞에서 정지

from .command import Command, valid
from .config import (ARRIVE_TOL, CONE_AHEAD, CONE_BACK, CONE_BEHIND, CONE_BODY, CONE_DODGE_MAX, CONE_HIT, CONE_HIT_SIDE, CONE_KEEP, CONE_LEFT, CONE_LEFT_MAX,
                     CONE_RIGHT, CONE_RIGHT_MAX, CONE_SAME, CONE_SIDE, CONE_SPOT, CONE_VIEW, LOOKAHEAD, NORMAL_SPEED)

STOP = Command(None, None, 0.0)


def _tight(cone_y, y, pad=0.0):
    """y 줄로 지나가면 라바콘에 너무 가까운지 (오른쪽에 두고 지나갈 때는 더 넓게)."""
    return -CONE_HIT - pad < y - cone_y < CONE_HIT_SIDE + pad


class ConeAvoider:
    def __init__(self):
        self._cones = []        # [x (끼어들기 시작 위치 기준), y (차선 기준), 마지막으로 본 시간, 본 횟수]
        self._left = None       # 피하는 중인 쪽 (True = 왼쪽, None = 안 피하는 중). 도중에 쪽을 바꾸지 않게
        self.start_back()

    def clear(self):
        self._cones, self._left = [], None
        self.start_back()

    def start_back(self):
        self._aside = None      # 후진하며 라바콘을 피하는 줄 y (None = 안 피하는 중)
        self.dodging = ""       # 피하는 중 지금 움직이는 쪽 (화면용)

    def see(self, cones, ox, now):
        """이번에 본 라바콘 [(앞 x, 차선 기준 y)]을 기억에 더함. None = 새 값 없음."""
        for x, y in cones or ():
            if not (valid(x) and valid(y)):
                continue
            old = min(self._cones, key=lambda c: abs(c[0] - ox - x) + abs(c[1] - y), default=None)
            if old is not None and abs(old[0] - ox - x) <= CONE_SAME and abs(old[1] - y) <= CONE_SAME:
                old[:] = (old[0] + ox + x) / 2, (old[1] + y) / 2, now, old[3] + 1
            else:
                self._cones.append([ox + x, y, now, 1])
        # 지나갔거나, 카메라에 보일 거리인데 한동안 안 보이면 지움 (가까워서 안 보이는 것은 계속 기억)
        self._cones = [c for c in self._cones if c[0] - ox > -1.0 and (c[0] - ox < CONE_VIEW or now - c[2] <= CONE_KEEP)]

    def beside(self, side_y, ox):
        """오른쪽 초음파에 잡힌 것(y = side_y)이 기억한 라바콘인지."""
        return any(-CONE_BEHIND < x < CONE_AHEAD and abs(y - side_y) <= CONE_SIDE for x, y in self._near(ox))

    def _near(self, ox):
        return [(c[0] - ox, c[1]) for c in self._cones if c[3] >= 2]      # 두 번 이상 본 것만 (잘못 찾은 것 거르기)

    def back(self, cmd, ox, y, lane_y, busy):
        """테이프를 따라 후진하는 명령 cmd → 라바콘이 뒤에 있으면 ① 오른쪽 ② 뒤로 (다 지나갈 때까지) ③ 왼쪽, 그다음 다시 cmd.
        busy = 오른쪽에 사람이 있는지 (있으면 오른쪽으로 가지 않고 기다림)."""
        self.dodging = ""
        if cmd.speed == 0:
            return cmd
        line, cones = cmd.target_y, self._near(ox)
        while True:                                      # 지금 갈 줄에 라바콘이 있으면 그 오른쪽으로 (옮긴 줄에 또 있으면 더 오른쪽으로)
            to = line if self._aside is None else self._aside
            hit = [cy for x, cy in cones if -CONE_BACK <= x < 0 and abs(cy - to) < CONE_HIT]
            if not hit:
                break
            self._aside = min(hit) - CONE_RIGHT
        if self._aside is None:
            return cmd
        if any(-CONE_BACK <= x < CONE_BEHIND and to < cy < line + CONE_HIT for x, cy in cones):
            if y - to <= ARRIVE_TOL:
                self.dodging = "뒤로"
                return Command(-LOOKAHEAD, to, NORMAL_SPEED)
            self.dodging = "오른쪽으로"
            beside = any(-CONE_BODY < x < CONE_AHEAD and to - CONE_HIT < cy < y for x, cy in cones)
            return STOP if busy or beside or lane_y - to > CONE_DODGE_MAX else Command(0.0, to, NORMAL_SPEED)
        if line - y > ARRIVE_TOL:
            self.dodging = "왼쪽으로"
            return Command(0.0, line, NORMAL_SPEED)
        self._aside = None
        return cmd

    def plan(self, cmd, ox, y, lane_y, goal=None, worker=None, forward=True):
        """cmd가 라바콘에 부딪히면 피하는 명령으로 바꿈. 아니면 그대로.
        goal: 앞으로 가야 할 거리 (None = 복귀. 옆이 막히면 지나온 길로 물러남), worker: 작업자 (앞 x, y), forward: 앞으로 가며 피해도 되는지."""
        if cmd is None or cmd.speed == 0 or cmd.target_y is None or not self._cones:
            return cmd
        cones, line = self._near(ox), cmd.target_y
        tx = LOOKAHEAD if cmd.target_x is None else cmd.target_x
        crosses = lambda cy, to: abs(cy - to) < CONE_HIT or min(y, to) < cy < max(y, to)     # y에서 to까지 가면 닿음
        behind = any(-CONE_BEHIND - 0.1 < x < 0 and abs(cy - y) < CONE_HIT for x, cy in cones)
        if tx < 0:                                       # 뒤로 가는 길에 있으면 정지
            return STOP if behind or any(-CONE_BEHIND < x < CONE_AHEAD and crosses(cy, line) for x, cy in cones) else cmd

        if goal is not None:                             # 막는 자리에 놓인 라바콘 → 그 앞까지만
            spot = [x - CONE_AHEAD for x, cy in cones if goal - CONE_SPOT <= x < goal + CONE_AHEAD and _tight(cy, line)]
            if spot and min(spot) <= 0.02:
                return STOP
            goal = max(0.0, min([goal] + spot))
        cones = [c for c in cones if -CONE_BEHIND < c[0] < (goal or 0.0) + CONE_AHEAD]        # 지나갈 구간에 있는 것
        beside = [c for c in cones if c[0] < CONE_AHEAD]                                      # 지금 옆으로 가면 닿는 것
        ok = lambda to, pad=0.0: not any(_tight(cy, to, pad) for _, cy in cones) and not any(crosses(cy, to) for _, cy in beside)
        if ok(line):
            self._left = None
            if any(crosses(cy, line) or _tight(cy, y) for _, cy in cones):   # 라바콘을 비스듬히 스치지 않게 옆으로 먼저
                return Command(0.0, line, NORMAL_SPEED)
            return Command(min(tx, goal), line, cmd.speed) if goal and tx > goal else cmd
        if not forward:
            return STOP
        if goal is None:                                 # 복귀: 앞쪽은 작업자가 있을 수 있어 뒤로 비킴
            return STOP if behind else Command(-LOOKAHEAD, y, NORMAL_SPEED)

        hit = [x for x, cy in cones if crosses(cy, line) or _tight(cy, line)]
        until = max(hit) + CONE_BEHIND + CONE_AHEAD      # 여기까지 가야 막는 줄로 돌아올 수 있음
        def right_ok(to):
            # 작업자 앞에서 막는 줄로 돌아올 자리가 없으면 오른쪽으로는 안 감
            return to >= lane_y - CONE_RIGHT_MAX and not (worker is not None and -CONE_BEHIND < worker[0] < until)
        stay = [y] if ok(y, 0.03) else []                # 지금 줄 그대로 앞으로
        rights = [c for c in stay + [cy - CONE_RIGHT for _, cy in cones] if c <= line and ok(c) and right_ok(c)]
        lefts = [c for c in stay + [cy + CONE_LEFT for _, cy in cones] if c > line and ok(c) and c <= lane_y + CONE_LEFT_MAX]
        if not rights and not lefts:
            return STOP
        self._left = not rights or bool(self._left and lefts)
        to = min(lefts) if self._left else max(rights)
        if abs(to - y) > ARRIVE_TOL:                     # 옆으로 먼저 비킨 다음 앞으로
            return Command(0.0, to, NORMAL_SPEED)
        # 작업자 옆까지 왔으면 비킨 줄에서 멈춰서 막음 (더 가면 작업자를 지나침)
        return Command(max(goal, 0.1), to, NORMAL_SPEED) if goal > 0.02 else STOP
