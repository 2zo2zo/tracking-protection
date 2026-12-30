"""라바콘: 한 개씩 놓기와 빼기. 놓인 뒤에는 마우스로만 움직인다."""
import math
import random

from sim.world import Cone

TRIES = 300


class Cones:
    def __init__(self, crowd):
        self.crowd, self.world = crowd, crowd.world
        cfg = self.world.cfg
        self.c = cfg["SIM"]["CONE"]
        self.rng = random.Random(self.c["SEED"])
        self.half = self.c["BASE"] / 2
        r, gap = cfg["SIM"]["WORKER_RADIUS"], self.c["GAP"]
        self.person_gap = r + self.half * math.sqrt(2) + gap
        self.robot_gap = self.half * math.sqrt(2) + gap
        self.cone_gap = self.c["BASE"] * math.sqrt(2) + gap     # 어떤 방향으로도 판이 겹치지 않는 거리
        x1, x2 = cfg["WORK_ZONE_X"]
        self.x_range = x1 + self.half, x2 - self.half
        # 로봇이 라인을 따라가는 길은 비워 둔다
        flip = crowd.flip
        self.y_range = (crowd.y_far + flip * (self.half - r),       # 바깥 라인 쪽, 추적 라인 쪽
                        -flip * (cfg["LINE_MARGIN"] + cfg["ROBOT_WIDTH"] + self.half))

    @property
    def full(self):
        return len(self.world.cones) >= self.c["MAX_COUNT"]

    def _room(self, x, y, but=None):
        """(x, y)에 놓았을 때 가장 가까운 사람, 로봇, 라바콘(but 빼고)과의 여유 거리. 겹치면 음수."""
        spots = [((p.body.x, p.body.y), self.person_gap) for p in self.crowd.people]
        spots += [((o.x, o.y), self.cone_gap) for o in self.world.cones if o is not but]
        return min([math.dist((x, y), s) - gap for s, gap in spots]
                   + [self.crowd.robot_distance(x, y)[0] - self.robot_gap])

    def add(self):
        """한 개를 작업 구간의 빈 곳에 놓는다. 최대 개수이거나 빈 곳이 없으면 False."""
        if self.full:
            return False
        for _ in range(TRIES):
            x, y = self.rng.uniform(*self.x_range), self.rng.uniform(*self.y_range)
            if self._room(x, y) >= 0:
                self.world.cones.append(Cone(x, y))
                return True
        return False

    def blow(self, pull, dt):
        """회오리에 끌려간다. 트랙 밖으로는 안 나가고, 사람, 로봇, 다른 라바콘에 막히면 멈춘다. pull(x, y) = (vx, vy, 세기)"""
        cfg = self.world.cfg
        side = cfg["TRACK_WIDTH"] / 2 - self.half
        for o in self.world.cones:
            vx, vy, near = pull(o.x, o.y)
            if not near or o.held:
                continue
            x = min(cfg["TRACK_LENGTH"] - self.half, max(self.half, o.x + vx * dt))
            y = min(side, max(-side, o.y + vy * dt))
            room = self._room(x, y, o)
            if room >= 0 or room > self._room(o.x, o.y, o):
                o.x, o.y = x, y

    def remove(self):
        """가장 나중에 놓은 한 개를 뺀다. 마우스로 끄는 것은 두고, 뺄 것이 없으면 False."""
        for o in reversed(self.world.cones):
            if not o.held:
                self.world.cones[:] = [c for c in self.world.cones if c is not o]
                return True
        return False
