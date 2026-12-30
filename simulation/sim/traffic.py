"""로봇의 옆 차로를 지나가는 차량들: 출발, 저마다 다른 속도, 앞차 따라가기."""
import random

from sim.world import Vehicle


def kmh(cfg, speed):
    """모형의 속도(m/s)를 실제 도로 크기로 환산한 글. 화면에 나오는 차속은 모두 이것을 쓴다."""
    return f"{speed * cfg['SCALE'] * 3.6:.1f} km/h"


class Traffic:
    def __init__(self, world):
        self.world, self.c = world, world.cfg["SIM"]["VEHICLE"]
        self.y = world.flip * self.c["LANE_Y"]     # 차량 가운데의 트랙 y
        self.rng = random.Random(self.c["SEED"])
        self.reset()

    def reset(self):
        """켰을 때처럼 차량을 모두 치우고 조작을 처음으로 돌린다."""
        self.world.vehicles.clear()
        self.moving = True      # False면 모두 멈춘다
        self.auto = False       # 차량이 계속 온다
        self.waiting = 0        # 입구가 비기를 기다리는 차량 수
        self.wait = 0.0         # 다음 차량이 올 때까지 남은 시간
        self.speed = self.c["SPEED_SET"]    # 모든 차의 속도. None이면 차마다 무작위

    @property
    def full(self):
        return len(self.world.vehicles) + self.waiting >= self.c["MAX_COUNT"]

    def add(self):
        """한 대를 보낸다. 입구에 차가 있으면 비킨 뒤에 들어온다. 최대 대수면 False."""
        if self.full:
            return False
        self.waiting += 1
        self._enter()
        return True

    def toggle_auto(self):
        self.auto, self.wait = not self.auto, 0.0

    def toggle_moving(self):
        self.moving = not self.moving

    # ---- 차속 ----
    def _stepped(self, speed, by):
        """speed에서 by칸 옮긴 속도. SPEED_STEP의 배수로 맞춘다."""
        step, (low, high) = self.c["SPEED_STEP"], self.c["SPEED_LIMIT"]
        return round(min(high, max(low, round(speed / step + by) * step)), 3)

    def change_speed(self, by):
        """모든 차의 속도를 by칸 바꾼다. 무작위였으면 무작위 범위의 가운데에서 시작한다."""
        self.speed = self._stepped(sum(self.c["SPEED"]) / 2, 0) if self.speed is None else self._stepped(self.speed, by)
        for v in self.world.vehicles:
            v.speed = self.speed

    def random_speed(self):
        """다음 차부터 다시 무작위 속도. 이미 나온 차는 그대로 둔다."""
        self.speed = None

    def change_car(self, v, by):
        """이 차만 속도를 바꾼다."""
        v.speed = self._stepped(v.speed, by)

    def _ahead(self, x, y, but=None):
        """(x, y)에 앞 범퍼를 둔 차량의 바로 앞차. 옆으로 비켜 있는 차는 앞차가 아니다."""
        near = [o for o in self.world.vehicles if o is not but and o.x > x and abs(o.y - y) < self.c["WIDTH"]]
        return min(near, key=lambda o: o.x, default=None)

    def _enter(self):
        c = self.c
        first = self._ahead(c["START_X"] - c["LENGTH"], self.y)
        if self.waiting and (first is None or first.box[0] >= c["START_X"] + c["GAP"]):
            self.waiting -= 1
            speed = self.rng.uniform(*c["SPEED"]) if self.speed is None else self.speed
            self.world.vehicles.append(Vehicle(c["START_X"], self.y, c["LENGTH"], c["WIDTH"], speed))

    def step(self, dt):
        if self.auto and self.moving:
            self.wait -= dt
            if self.wait <= 0 and self.add():
                self.wait = self.rng.uniform(*self.c["INTERVAL"])
        self._enter()
        for v in sorted(self.world.vehicles, key=lambda o: -o.x):      # 앞차부터
            v.now = v.speed if self.moving and not v.held else 0.0
            front = self._ahead(v.x, v.y, v)
            if front and v.now:     # 간격이 줄면 앞차의 속도까지 늦춘다
                room = max(0.0, front.box[0] - v.x - self.c["GAP"])
                v.now = min(v.now, front.now + room / self.c["BRAKE_TIME"], room / dt if dt > 0 else 0.0)
            v.x += v.now * dt
        # 다 지나간 차는 치운다
        self.world.vehicles[:] = [v for v in self.world.vehicles if v.held or v.box[0] <= self.world.cfg["TRACK_LENGTH"]]
