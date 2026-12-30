"""작업자들의 랜덤 움직임. 통신과 화면은 모른다.

작업자마다 "작업할 곳으로 걷기 -> 서 있기"를 되풀이하고, 가끔 가운데 라인에 다가갔다가 돌아온다.
"""
import math
import random

from sim.world import Worker, line_strips

WORK_TURNS = (0, 25, 50, 75, 100, 125)      # 길이 막혔을 때 비켜 갈 각도 (도)
APPROACH_TURNS = (0, 25, 50)                # 라인에 다가갈 때는 로봇이 막으면 돌아가지 않고 멈춘다
GOAL_TRIES = 30
BLOCKED_TIME = 1.0                          # 이만큼 막혀 있으면 포기
TURN_RATE = 8.0                             # 몸을 돌리는 속도 (rad/s)


class Person:
    """작업자 한 명의 행동. body는 World의 Worker."""

    def __init__(self, body, index):
        self.body, self.index = body, index
        self.decisions = 0
        self.goal = None            # None이면 서 있는 중
        self.approaching = False    # 라인에 다가가거나 그 앞에 서 있는 중
        self.wait = self.speed = self.blocked = self.left = 0.0
        self.side = 1               # 먼저 비켜 볼 쪽


class Crowd:
    def __init__(self, world):
        self.world, cfg = world, world.cfg
        self.c = cfg["SIM"]["CROWD"]
        self.moving = self.c["MOVE"]
        self.seed = random.randrange(10 ** 6) if self.c["SEED"] is None else self.c["SEED"]
        r = cfg["SIM"]["WORKER_RADIUS"]
        self.person_gap = 2 * r + self.c["PERSON_GAP"]      # 두 사람 중심 사이의 최소 거리
        self.robot_gap = r + self.c["ROBOT_GAP"]            # 로봇 겉면과 사람 중심의 최소 거리
        self.cone_gap = r + cfg["SIM"]["CONE"]["BASE"] / 2 + self.c["PERSON_GAP"]     # 라바콘과 사람 중심 사이
        self.half = cfg["ROBOT_LENGTH"] / 2, cfg["ROBOT_WIDTH"] / 2
        strips, (x1, x2) = line_strips(cfg), cfg["WORK_ZONE_X"]
        self.x_range = x1 + r, x2 - r
        self.flip = world.flip
        self.y_far, self.y_near = self.flip * (strips[0][1] + r), self.flip * (strips[1][0] - r)    # 바깥 라인과 가운데 라인 앞
        self.y_work = -self.flip * self.c["WORK_DISTANCE"]      # 평소에는 여기보다 라인에 가까이 가지 않는다
        self.y_range = min(self.y_far, self.y_near), max(self.y_far, self.y_near)
        self._enroll()

    def _enroll(self):
        """World에 서 있는 작업자들을 맡는다."""
        self.people = [Person(b, i) for i, b in enumerate(self.world.workers)]
        for p in self.people:
            p.wait = self._rng(p).uniform(0, self.c["PAUSE"][1])
        self.next_index = len(self.people)

    # ---- 인원 ----
    def reset(self):
        """켰을 때처럼 시작 인원을 다시 세운다."""
        self.moving = self.c["MOVE"]
        self.world.workers[:] = self.world.first_workers()
        self._enroll()
        self.spawn()

    def spawn(self):
        """START_COUNT 범위의 인원을 무작위 위치에 새로 세운다."""
        if self.c["START_COUNT"] is None:
            return
        self.people.clear()
        self.world.workers.clear()
        for _ in range(random.Random(f"{self.seed}-start").randint(*self.c["START_COUNT"])):
            self.add()

    def add(self):
        """한 명을 빈 곳에 세운다. 최대 인원이거나 빈 곳이 없으면 False."""
        if len(self.people) >= self.c["MAX_COUNT"]:
            return False
        p = Person(None, self.next_index)
        rng = self._rng(p)
        taken = [(q.body.x, q.body.y) for q in self.people] + [q.goal for q in self.people if q.goal]
        room, (x, y) = self._find_place(rng, taken)
        if room < 0:
            return False
        used = [w.look for w in self.world.workers]
        fewest = min(used.count(k) for k in range(self.c["MAX_COUNT"]))
        look = rng.choice([k for k in range(self.c["MAX_COUNT"]) if used.count(k) == fewest])
        p.body = Worker(x, y, heading=rng.uniform(-math.pi, math.pi), look=look)
        p.wait = rng.uniform(0, self.c["PAUSE"][0])
        self.next_index += 1
        self.people.append(p)
        self.world.workers.append(p.body)
        return True

    def remove(self):
        """가장 나중에 나온 한 명을 뺀다. 마우스로 끄는 사람은 두고, 뺄 사람이 없으면 False."""
        for p in reversed(self.people):
            if not p.body.held:
                self.people.remove(p)
                self.world.workers[:] = [w for w in self.world.workers if w is not p.body]
                return True
        return False

    def cross(self):
        """x로 가장 멀리 떨어진 두 사람이 서로의 자리로 걸어가 엇갈리게 한다. 두 명이 안 되면 채운다."""
        self.moving = True
        while len(self.people) < 2 and self.add():
            pass
        free = sorted((p for p in self.people if not p.body.held), key=lambda p: p.body.x)
        if len(free) < 2:
            return False
        a, b = free[0], free[-1]
        spots = [(p.body.x, self.y_work if self._near_line(p.body.y) else p.body.y) for p in (a, b)]
        for p, goal in ((a, spots[1]), (b, spots[0])):
            p.goal, p.approaching, p.blocked, p.speed = goal, False, 0.0, self.c["SPEED"][1]
            p.left = math.dist(goal, (p.body.x, p.body.y)) / p.speed * 1.5 + 2.0
            p.wait = self.c["PAUSE"][0]
        return True

    def _find_place(self, rng, taken):
        """평소 일하는 곳에서 taken, 라바콘, 로봇과 떨어진 곳: (여유 거리, 위치). 넉넉한 곳이 없으면 그중 가장 나은 곳."""
        best = -math.inf, None
        for _ in range(GOAL_TRIES):
            g = rng.uniform(*self.x_range), rng.uniform(self.y_far, self.y_work)
            room = min([math.dist(g, t) - self.person_gap for t in taken]
                       + [math.dist(g, (o.x, o.y)) - self.cone_gap for o in self.world.cones] + [self.robot_distance(*g)[0] - self.robot_gap])
            best = max(best, (room, g))
            if room > 0.02:
                break
        return best

    def _rng(self, p):
        """몇 번째 사람의 몇 번째 결정인지로 정해지는 난수. SEED가 같으면 같은 순서로 고른다."""
        p.decisions += 1
        return random.Random(f"{self.seed}-{p.index}-{p.decisions}")

    # ---- 거리 ----
    def _near_line(self, y, margin=0.0):
        """평소 일하는 곳보다 margin 넘게 라인 쪽인가."""
        return self.flip * (y - self.y_work) > margin

    def outside_zone(self, x, y):
        """작업 구간을 벗어난 거리. 안이면 0."""
        (x1, x2), (y1, y2) = self.x_range, self.y_range
        return math.hypot(max(x1 - x, 0, x - x2), max(y1 - y, 0, y - y2))

    def robot_distance(self, x, y):
        """로봇 겉면까지의 거리(안쪽이면 음수)와 멀어지는 방향(트랙 좌표 단위 벡터)."""
        rx, ry = self.world.to_robot(x, y)
        qx, qy = abs(rx) - self.half[0], abs(ry) - self.half[1]
        ox, oy = max(qx, 0.0), max(qy, 0.0)
        d = math.hypot(ox, oy)
        if d > 0:
            nx, ny = ox / d, oy / d
        else:
            d = max(qx, qy)
            nx, ny = (1.0, 0.0) if qx > qy else (0.0, 1.0)
        nx, ny = math.copysign(nx, rx), math.copysign(ny, ry)
        c, s = math.cos(self.world.yaw), math.sin(self.world.yaw)
        return d, (nx * c - ny * s, nx * s + ny * c)

    def _free(self, p, x, y):
        """p가 (x, y)로 가도 되는가. 이미 너무 가깝다면 멀어지는 쪽만 된다."""
        b = p.body
        out = self.outside_zone(x, y)
        if out > 0 and out >= self.outside_zone(b.x, b.y):
            return False
        for q in self.people:
            if q is not p:
                d = math.hypot(x - q.body.x, y - q.body.y)
                if d < self.person_gap and d <= math.hypot(b.x - q.body.x, b.y - q.body.y):
                    return False
        for o in self.world.cones:
            d = math.hypot(x - o.x, y - o.y)
            if d < self.cone_gap and d <= math.hypot(b.x - o.x, b.y - o.y):
                return False
        d = self.robot_distance(x, y)[0]
        return d >= self.robot_gap or d > self.robot_distance(b.x, b.y)[0]

    # ---- 결정 ----
    def _decide(self, p):
        """다음에 갈 곳을 정한다."""
        rng, b, c = self._rng(p), p.body, self.c
        p.speed = rng.uniform(*c["SPEED"])
        approach = rng.random() < c["APPROACH_CHANCE"]
        busy = sum(q.approaching for q in self.people if q is not p)
        p.approaching = (approach and not p.approaching and busy < c["MAX_APPROACH"]
                         and self.outside_zone(b.x, b.y) == 0 and not self._near_line(b.y, 0.02))
        if p.approaching:
            x = b.x + rng.uniform(-0.15, 0.15)
            p.goal = min(self.x_range[1], max(self.x_range[0], x)), self.y_near
        else:
            taken = [q.goal or (q.body.x, q.body.y) for q in self.people if q is not p]
            p.goal = self._find_place(rng, taken)[1]
        p.blocked = 0.0
        p.left = math.dist(p.goal, (b.x, b.y)) / p.speed * 1.5 + 2.0    # 이 시간 안에 못 가면 포기
        p.wait = rng.uniform(*c["PAUSE"])       # 도착한 뒤 서 있을 시간

    # ---- 이동 ----
    def _walk(self, p, dt):
        b = p.body
        p.left -= dt
        dx, dy = p.goal[0] - b.x, p.goal[1] - b.y
        dist = math.hypot(dx, dy)
        if dist < 1e-3 or p.left <= 0 or p.blocked >= BLOCKED_TIME:
            p.goal = None
            return
        step = min(p.speed * dt, dist)
        aim = math.atan2(dy, dx)
        for turn in APPROACH_TURNS if p.approaching else WORK_TURNS:
            for side in ((p.side, -p.side) if turn else (1,)):
                a = aim + side * math.radians(turn)
                x, y = b.x + step * math.cos(a), b.y + step * math.sin(a)
                if self._free(p, x, y):
                    b.x, b.y = x, y
                    b.walked += step
                    if turn:
                        p.side = side
                    off = math.remainder(a - b.heading, math.tau)
                    b.heading += max(-TURN_RATE * dt, min(TURN_RATE * dt, off))
                    p.blocked = 0.0
                    return
        p.blocked += dt

    def _push_apart(self, limit):
        """끌어다 놓거나 로봇이 밀어서 겹친 사람을 떼어 놓는다. 한 번에 limit까지만."""
        for i, p in enumerate(self.people):
            for q in self.people[i + 1:]:
                a, b = p.body, q.body
                d = math.hypot(b.x - a.x, b.y - a.y)
                if d >= self.person_gap - 1e-9 or (a.held and b.held):
                    continue
                ux, uy = ((b.x - a.x) / d, (b.y - a.y) / d) if d > 1e-6 else (1.0, 0.0)
                push = min(self.person_gap - d, limit) / (1 if a.held or b.held else 2)
                for o, sign in ((a, -1), (b, 1)):
                    x, y = o.x + sign * ux * push, o.y + sign * uy * push
                    if not o.held and (self.outside_zone(x, y) == 0 or self.outside_zone(o.x, o.y) > 0):
                        o.x, o.y = x, y
        for p in self.people:       # 로봇에게서 비키는 것이 가장 중요하므로 마지막에
            b = p.body
            d, (nx, ny) = self.robot_distance(b.x, b.y)
            if d < self.robot_gap - 1e-9 and not b.held:
                push = min(self.robot_gap - d, limit)
                b.x, b.y = b.x + nx * push, b.y + ny * push

    def step(self, dt):
        if not self.moving:
            return
        for p in self.people:
            if p.body.held:         # 마우스로 끄는 중
                p.goal, p.approaching, p.wait = None, False, 0.5
            elif p.goal:
                self._walk(p, dt)
            else:
                p.wait -= dt
                if p.wait <= 0:
                    self._decide(p)
        self._push_apart(self.c["PUSH_SPEED"] * dt)
