"""통합 자동 검증의 시뮬레이터 쪽: 작업자와 차량을 정한 경로로 움직이고 참 위치를 기록한다.

tools/integration_check.py가 켠다: python -m sim.scenario 시나리오 기록파일 (시뮬레이터 옵션)
판정은 하지 않는다. 기록을 읽어 판정하는 것은 tools/check_rules.py.
거리 d = 왼쪽(차도 쪽) 테이프의 가운데에서 작업 구역 안쪽으로 잰 거리. 넘어가면 음수.
"""
import json
import math
import sys
import time

import sim.__main__ as app
from sim.core import Sim
from sim.world import Vehicle, Worker

KILL = "@@kill "        # 이 줄을 적으면 tools/integration_check.py가 그 프로그램을 강제로 끈다


# ---------- 도형 ----------
def robot_corners(cfg, x, y, yaw):
    """로봇 몸의 네 귀퉁이."""
    hx, hy, c, s = cfg["ROBOT_LENGTH"] / 2, cfg["ROBOT_WIDTH"] / 2, math.cos(yaw), math.sin(yaw)
    return [(x + a * c - b * s, y + a * s + b * c) for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


def worker_corners(cfg, x, y):
    b = cfg["SIM"]["WORKER_BOX"]
    hx, hy = b["DEPTH"] / 2, b["WIDTH"] / 2
    return [(x + hx, y + hy), (x - hx, y + hy), (x - hx, y - hy), (x + hx, y - hy)]


def polygon_gap(p, q):
    """두 볼록 다각형 사이의 거리. 겹치면 겹친 깊이를 음수로."""
    apart = -math.inf
    for shape in (p, q):
        for (x1, y1), (x2, y2) in zip(shape, shape[1:] + shape[:1]):
            n = math.hypot(x2 - x1, y2 - y1)
            nx, ny = (y2 - y1) / n, (x1 - x2) / n
            a, b = [x * nx + y * ny for x, y in p], [x * nx + y * ny for x, y in q]
            apart = max(apart, min(b) - max(a), min(a) - max(b))
    if apart <= 0:
        return apart
    return min(_to_edge(v, a, b) for shape, other in ((p, q), (q, p)) for v in shape for a, b in zip(other, other[1:] + other[:1]))


def _to_edge(v, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    k = max(0.0, min(1.0, ((v[0] - a[0]) * dx + (v[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(v[0] - a[0] - k * dx, v[1] - a[1] - k * dy)


# ---------- 작업자 ----------
class Walker:
    """정한 속도로 걷는 작업자. 자기 걸음으로 로봇에 부딪히지는 않지만, 다가오는 로봇을 피하지도 않는다.
    yields = True면 로봇이 가까이 왔을 때 라인에서 먼 쪽으로 비켜선다."""

    def __init__(self, stage, name, x, d, yields):
        self.stage, self.name, self.yields = stage, name, yields
        self.body = Worker(x, stage.y_of(d), look=len(stage.people))
        self.goal, self.speed = None, 0.0

    @property
    def d(self):
        return self.stage.d_of(self.body.y)

    def go(self, speed, d=None, x=None):
        self.goal = (self.body.x if x is None else x, self.body.y if d is None else self.stage.y_of(d))
        self.speed = speed

    def step(self, dt):
        s, b, c = self.stage, self.body, self.stage.c
        gap = s.gap(b.x, b.y)
        if self.yields and gap < c["YIELD_GAP"] and self.d < c["YIELD_TO"]:
            b.y -= s.flip * c["YIELD_SPEED"] * dt
            return
        if self.goal is None:
            return
        dx, dy = self.goal[0] - b.x, self.goal[1] - b.y
        far = math.hypot(dx, dy)
        if far < 1e-4:
            self.goal = None
            return
        k = min(1.0, self.speed * dt / far)
        x, y = b.x + dx * k, b.y + dy * k
        new = s.gap(x, y)
        if new < s.cfg["SIM"]["CROWD"]["ROBOT_GAP"] and new < gap:
            return                      # 로봇이 앞을 막아 더 못 간다
        b.x, b.y, b.walked = x, y, b.walked + far * k


# ---------- 진행 ----------
class Stage(Sim):
    """시뮬레이터에 시나리오 진행과 기록을 더한 것."""
    scenario = out = None

    def __init__(self, cfg, *args, **kwargs):
        cfg["SIM"]["PARTS"]["BUZZER_SOUND"] = False     # 오래 돌리므로 PC 스피커는 끈다. 기록은 그대로 남는다
        super().__init__(cfg, *args, **kwargs)
        self.c, self.flip = cfg["FEATURES"]["INTEGRATION"]["CHECK"], self.world.flip
        self.crowd.moving = False
        self.people, self.keys, self.main, self.main_t = {}, [], {}, -math.inf
        self.log = {"scenario": self.scenario, "samples": [], "motor": [], "marks": [], "main": []}
        self.now, self.still_since, self.last_dt = time.monotonic(), None, 0.0
        self.mode_t = self.now      # main의 모드가 마지막으로 바뀐 때
        self._board, self.board.handle = self.board.handle, self._handle
        self.play = SCENARIOS[self.scenario](self)

    # 가상 보드가 받은 요청 (다른 스레드에서 불린다)
    def _handle(self, op, **a):
        if op == "check":       # features/check_hook.py가 main의 상태를 알리고 누를 키를 받아 간다
            if a.get("mode") != self.main.get("mode"):
                self.mode_t = self.now
            self.main, self.main_t = a, time.monotonic()
            self.log["main"].append([self.main_t, a])
            key = self.keys.pop(0) if self.keys else None
            if key:
                self.mark("key " + key)
            return key
        if op == "motor":
            self.log["motor"].append([time.monotonic(), a["id"], a["speed"]])
        return self._board(op, **a)

    def mark(self, text):
        self.log["marks"].append([time.monotonic(), text])
        print(f"[시나리오] {text}", flush=True)

    # 거리
    def y_of(self, d):
        return self.flip * (-self.cfg["LINE_WIDTH"] / 2 - d)

    def d_of(self, y):
        return -self.flip * y - self.cfg["LINE_WIDTH"] / 2

    def gap(self, x, y):
        w = self.world
        return polygon_gap(robot_corners(self.cfg, w.x, w.y, w.yaw), worker_corners(self.cfg, x, y))

    def ahead(self, who):
        """전방 카메라에서 작업자까지 앞쪽 거리."""
        return self.world.to_robot(who.body.x, who.body.y)[0] - self.cfg["FRONT_CAM_X"]

    def behind(self, who):
        """후방 카메라에서 작업자까지 뒤쪽 거리."""
        return self.cfg["REAR_CAM_X"] - self.world.to_robot(who.body.x, who.body.y)[0]

    def beside(self, who):
        """작업자가 로봇 길이 안에 있고, 로봇이 1초 넘게 서 있다."""
        return (abs(self.world.to_robot(who.body.x, who.body.y)[0]) <= self.cfg["ROBOT_LENGTH"] / 2
                and self.still(self.c["STILL_TIME"]))

    def still(self, seconds):
        """지금 모드가 된 뒤로 바퀴가 이만큼 계속 0이다. 모드를 켜기 전 STOP으로 기다린 시간은 세지 않는다."""
        return self.still_since is not None and self.now - max(self.still_since, self.mode_t) >= seconds

    # 시키기
    def press(self, key):
        self.keys.append(key)

    def person(self, name, d, x=None, ahead=None, behind=None, yields=False):
        w = self.world
        if x is None:
            x = w.x + self.cfg["FRONT_CAM_X"] + ahead if ahead is not None else w.x + self.cfg["REAR_CAM_X"] - behind
        p = self.people[name] = Walker(self, name, x, d, yields)
        self.world.workers.append(p.body)
        return p

    def lift(self, who):
        """작업자를 트랙에서 치운다."""
        del self.people[who.name]
        self.world.workers[:] = [b for b in self.world.workers if b is not who.body]

    def car(self):
        v = self.cfg["SIM"]["VEHICLE"]
        self.world.vehicles.append(Vehicle(v["START_X"], self.traffic.y, v["LENGTH"], v["WIDTH"], self.c["CAR_SPEED"]))
        self.mark("car")

    def kill(self, name):
        self.mark("kill " + name)
        print(KILL + name, flush=True)

    def wait(self, seconds, until=None):
        """조건이 맞을 때까지(최대 seconds초) 기다린다. 맞았으면 True."""
        end = self.now + seconds
        while self.now < end:
            if until and until():
                return True
            yield
        return False

    # 매 주기
    def step(self, dt):
        super().step(dt)
        self.now = time.monotonic()
        for p in list(self.people.values()):
            p.step(dt)
        pwm = list(self.board.pwm)
        self.still_since = None if any(pwm) else self.still_since or self.now
        w = self.world
        self.log["samples"].append([self.now, w.x, w.y, w.yaw, pwm, list(self.board.leds[0]), self.board.beep,
                                    {n: [p.body.x, p.body.y] for n, p in self.people.items()}, [[v.x, v.now] for v in w.vehicles]])
        try:
            next(self.play)
        except StopIteration:
            self.mark("end")
            with open(self.out, "w", encoding="utf-8", newline="\n") as f:
                json.dump(self.log, f)
            raise KeyboardInterrupt from None       # 시뮬레이터를 정상 종료한다


# ---------- 시나리오 ----------
def begin(s, key=None, place=None):
    """main의 전방 각도 보정이 끝나기를 기다렸다가 모드를 켠다. 못 끝나도 main의 규칙대로 5초 뒤에는 움직인다.
    place = 보정 뒤에 작업자를 넣는 함수. 처음부터 서 있으면 테이프를 가려 보정이 끝나지 않는다. 그 결과를 돌려준다."""
    ready = yield from s.wait(s.c["READY_TIME"], lambda: s.main.get("ready"))
    s.mark("ready" if ready else "not ready")
    placed = place() if place else None
    yield from s.wait(1.0)
    if key:
        s.press(key)
    yield from s.wait(2.0, lambda: s.main.get("mode") == {"2": "MANUAL", "3": "AUTO"}.get(key, "STOP"))
    return placed


def ahead(s, yields=False):
    """모드1에서 따라갈 작업자를 로봇 앞에 세운다."""
    return s.person("A", s.c["FOLLOW_D"], ahead=s.c["FOLLOW_START"], yields=yields)


def follow(s, x, yields=False, others=()):
    """모드1로 A를 따라가 x에 서게 한다."""
    def place():
        a = ahead(s, yields)
        return [a] + [s.person(n, d, x=a.body.x + dx) for n, d, dx in others]
    a, *rest = yield from begin(s, "2", place)
    yield from s.wait(3.0)
    move = x - a.body.x
    for p in (a, *rest):
        p.go(s.c["WALK"], x=p.body.x + move)
    yield from s.wait(40, lambda: a.goal is None)
    s.mark("stood")
    return a


def follow_one(s):
    yield from follow(s, s.c["FAR_X"])
    yield from s.wait(s.c["FOLLOW_WATCH"])


def follow_two(s):
    a = yield from follow(s, s.c["FAR_X"] - 0.2, others=[("B", 0.30, 0.35)])
    assert a.name == "A"
    yield from s.wait(s.c["FOLLOW_WATCH"])


def cut_in(s, yields):
    """모드1에서 약 60 cm 앞에 있던 작업자가 라인에 다가간다. 걸어가며 따라가는 것은 1a, 1b에서 따로 본다."""
    a = yield from begin(s, "2", lambda: ahead(s, yields))
    yield from s.wait(3.0)
    s.mark("approach")
    a.go(s.c["WALK"], d=s.c["BLOCK_D"])
    return a


def block(yields):
    def play(s):
        a = yield from cut_in(s, yields)
        yield from s.wait(15, lambda: s.now - s.log["marks"][-1][0] > 3 and s.beside(a))
        yield from s.wait(2.0)
    return play


def comeback(s):
    a = yield from cut_in(s, True)
    yield from s.wait(15, lambda: s.now - s.log["marks"][-1][0] > 3 and s.beside(a))
    s.mark("retreat")
    a.yields = False
    a.go(s.c["WALK"], d=s.c["AWAY_D"])
    yield from s.wait(s.c["RETURN_LIMIT"] + 5)


def vanish(s):
    a = yield from cut_in(s, False)
    yield from s.wait(10, lambda: a.d <= s.cfg["ZONE_BLOCK"] - 0.005)
    yield from s.wait(0.5)
    s.mark("vanish")
    s.lift(a)
    yield from s.wait(s.c["LOST_LIMIT"] + 5, lambda: s.main.get("cut") in ("LINE", "IDLE"))
    yield from s.wait(2.0)


def patrol(s):
    yield from begin(s, "3")
    for _ in range(4):
        way = s.main.get("direction")
        yield from s.wait(40, lambda: s.main.get("direction") != way or s.still(5.0))
        if s.main.get("direction") == way:
            return s.mark("stuck")
        s.mark("turn")
    yield from s.wait(3.0)


def turn_back(s):
    """모드2로 앞 끝까지 가서 돌아서기를 기다린다. 끝에서 멈춰 버리면 5초 뒤에 그대로 이어 간다."""
    yield from s.wait(2.0)
    yield from s.wait(40, lambda: s.main.get("direction") == -1 or s.still(5.0))
    s.mark("turn" if s.main.get("direction") == -1 else "no reverse")


def come_near(s, a, speed, backward):
    """로봇이 정한 거리까지 오면 라인 쪽으로 걷기 시작한다."""
    room = s.behind if backward else s.ahead
    yield from s.wait(30, lambda: room(a) <= s.c["GUARD_START"] or s.still(5.0))
    if room(a) > s.c["GUARD_START"]:
        s.mark("robot stopped early")
    s.mark("approach")
    a.go(speed, d=s.c["CROSS_D"])


def guard(speed, yields, backward=False):
    def play(s):
        a = yield from guard_until(s, speed, yields, backward)
        yield from s.wait(2.0)
        assert a
    return play


def guard_until(s, speed, yields, backward=False):
    yield from begin(s, "3")
    if backward:
        yield from turn_back(s)
        a = s.person("A", s.c["GUARD_D"], behind=s.c["GUARD_BEHIND"], yields=yields)
    else:
        a = s.person("A", s.c["GUARD_D"], x=s.c["GUARD_X"], yields=yields)
    yield from come_near(s, a, speed, backward)
    yield from s.wait(s.c["GUARD_WATCH"], lambda: s.beside(a) or a.d <= -0.05)
    return a


def passer(s):
    yield from begin(s, "3")
    a = s.person("A", s.c["GUARD_D"], x=s.c["GUARD_X"])
    b = s.person("B", s.c["GUARD_D"], x=s.c["GUARD_X"] - s.c["PASSER_GAP"])
    a.yields = True         # 막는 작업자는 비켜서게 두고, 지나가는 사람과의 접촉을 본다
    yield from s.wait(30, lambda: s.ahead(a) <= s.c["GUARD_START"] or s.still(5.0))
    if s.ahead(a) > s.c["GUARD_START"]:
        s.mark("robot stopped early")
    s.mark("approach")
    a.go(s.c["WALK"], d=s.c["CROSS_D"])
    b.go(s.c["PASSER_SPEED"], d=s.c["PASSER_D"])
    yield from s.wait(12)


def guard_release(s):
    a = yield from guard_until(s, 0.05, True)
    s.mark("retreat")
    a.yields = False
    a.go(s.c["WALK"], d=s.c["GUARD_D"])
    yield from s.wait(20)


def switch(s):
    a = yield from begin(s, "2", lambda: ahead(s))
    a.go(s.c["WALK"], x=s.c["FAR_X"])
    yield from s.wait(8, lambda: s.now - s.log["marks"][-1][0] > 3 and any(s.board.pwm))
    for key in "3213121":
        s.press(key)
        yield from s.wait(5.0 if key == "1" else 0.5)
        if key != "1":
            yield from s.wait(3.0, lambda: any(s.board.pwm))      # 되도록 바퀴가 도는 중에 바꾼다


def cars_go(s):
    """차가 로봇을 다 지나갈 때까지."""
    s.car()
    yield from s.wait(15, lambda: not s.world.vehicles or s.world.vehicles[0].box[0] > s.world.x + 0.2)
    yield from s.wait(1.0)


def forward_then_mode1(s, person=False):
    """로봇 뒤로 차가 올 거리가 남게, 모드2로 앞으로 간 뒤 모드1로 바꾼다."""
    yield from begin(s, "3")
    yield from s.wait(30, lambda: s.world.x >= s.c["CAR_ROBOT_X"] or s.still(5.0))
    s.press("1")
    yield from s.wait(1.0)
    a = ahead(s, True) if person else None
    s.press("2")
    yield from s.wait(3.0)
    return a


def car_follow(s):
    yield from forward_then_mode1(s)
    yield from cars_go(s)


def car_patrol(s):
    yield from begin(s, "3")
    yield from turn_back(s)
    yield from s.wait(0.5)
    yield from cars_go(s)


def car_block(s):
    a = yield from forward_then_mode1(s, person=True)
    s.mark("approach")
    a.go(s.c["WALK"], d=s.c["BLOCK_D"])
    yield from s.wait(15, lambda: s.now - s.log["marks"][-1][0] > 3 and s.beside(a))
    yield from cars_go(s)


def car_guard(s):
    yield from guard_until(s, 0.05, True)
    yield from cars_go(s)


def cut_off(name):
    def play(s):
        yield from begin(s, "3")
        yield from turn_back(s)
        yield from s.wait(0.5)
        s.car()
        yield from s.wait(15, lambda: (s.main.get("risk") or 0) >= 1)
        yield from s.wait(0.3)
        s.kill(name)
        yield from s.wait(6.0)
    return play


def drop_tracker(s, key, state):
    """main이 막기를 시작하면 잠깐 뒤 worker_tracker를 끈다. 시작하지 않으면 끄지 않고 False."""
    if not (yield from s.wait(s.c["GUARD_WATCH"], lambda: s.main.get(key) == state)):
        s.mark("not blocking")
        return False
    s.mark("blocking")
    yield from s.wait(s.c["DROP_AFTER"])
    s.kill("worker_tracker")
    return True


def tracker_off_follow(s):
    """2y와 같은 장면에서 막는 중에 worker_tracker가 꺼진다."""
    a = yield from cut_in(s, True)
    if (yield from drop_tracker(s, "cut", "CUTIN")):
        yield from s.wait(15, lambda: s.beside(a))
        yield from s.wait(2.0)


def tracker_off_guard(s):
    """6y_10과 같은 장면에서 막는 중에 worker_tracker가 꺼진다."""
    yield from begin(s, "3")
    a = s.person("A", s.c["GUARD_D"], x=s.c["GUARD_X"], yields=True)
    yield from come_near(s, a, 0.10, False)
    if (yield from drop_tracker(s, "guard", "CUT_IN")):
        yield from s.wait(s.c["GUARD_WATCH"], lambda: s.beside(a) or a.d <= -0.05)
        yield from s.wait(2.0)


def main_off(key):
    def play(s):
        a = yield from begin(s, key, (lambda: ahead(s)) if key == "2" else None)
        if a:
            a.go(s.c["WALK"], x=s.c["FAR_X"])
        yield from s.wait(12, lambda: s.now - s.log["marks"][-1][0] > 1 and any(s.board.pwm))
        s.kill("main")
        yield from s.wait(4.0)
    return play


SPEEDS = (0.05, 0.10, 0.15)
SCENARIOS = {
    "1a": follow_one, "1b": follow_two, "2": block(False), "2y": block(True), "3": comeback, "4": vanish, "5": patrol,
    **{f"6_{v * 100:02.0f}": guard(v, False) for v in SPEEDS}, **{f"6y_{v * 100:02.0f}": guard(v, True) for v in SPEEDS},
    **{f"7_{v * 100:02.0f}": guard(v, False, True) for v in SPEEDS}, **{f"7y_{v * 100:02.0f}": guard(v, True, True) for v in SPEEDS},
    "8": passer, "9": guard_release, "10": switch, "11a": car_follow, "11b": car_patrol, "12a": car_block, "12b": car_guard,
    "13a": cut_off("team_input"), "13b": cut_off("vehicle_risk"), "13c": tracker_off_follow, "13d": tracker_off_guard,
    "14a": main_off("2"), "14b": main_off("3"),
}


if __name__ == "__main__":
    Stage.scenario, Stage.out = sys.argv[1:3]
    if Stage.scenario not in SCENARIOS:
        sys.exit("모르는 시나리오: " + Stage.scenario)
    del sys.argv[1:3]
    app.Sim = Stage
    app.main()
