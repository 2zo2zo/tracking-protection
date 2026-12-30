"""기상환경: 지금 환경, 번개, 회오리의 위치, 운석의 충돌, 로봇이 밀리는 정도. 화면은 모른다 (그리기는 sim/weather_view.py).

세기는 config.yaml의 SIM: WEATHER에 있고, 모두 실제로 잰 값이 아니라 정한 값이다. 초음파와 시뮬레이터가 대신 보내는 탐지·라인 값에는 영향이 없다.
"""
import math
import random

CLEAR = "맑음"


class Weather:
    def __init__(self, world):
        self.world, self.c = world, world.cfg["SIM"]["WEATHER"]
        self.names = [CLEAR, *self.c["KINDS"]]
        self.rng = random.Random(self.c["SEED"])
        self.reset()

    def reset(self):
        self.set(CLEAR)

    def set(self, name):
        if name not in self.names:
            raise ValueError(f"모르는 기상환경: {name}")
        self.name, self.t = name, 0.0
        self.now = self.c["KINDS"].get(name, {})        # 이 환경에서 켜진 효과
        self.flash = 0.0        # 번개나 폭발의 밝기 0~1
        self.next_flash = 1.0
        self.sliding = None     # 눈길에서 실제로 움직이는 속도: 트랙 기준 (vx, vy)와 wz

    def next(self):
        self.set(self.names[(self.names.index(self.name) + 1) % len(self.names)])

    @property
    def tornado(self):
        """회오리의 트랙 좌표 (x, y). 없으면 None."""
        if "TORNADO" not in self.now:
            return None
        c, k = self.now["TORNADO"], self.world.cfg
        a = math.tau * self.t / c["LOOP_TIME"]
        return k["TRACK_LENGTH"] / 2 * (1 + 0.85 * math.cos(a)), k["TRACK_WIDTH"] / 2 * 0.75 * math.sin(2 * a)

    @property
    def blast(self):
        """운석이 부딪힌 뒤 지난 시간(초). 떨어지는 중이면 음수, 운석 환경이 아니면 None. LOOP초마다 되풀이된다."""
        c = self.now.get("METEOR")
        return None if c is None else self.t % c["LOOP"] - c["FALL_TIME"]

    @property
    def shake(self):
        """폭발로 큰 화면이 흔들리는 정도 0~1. 로봇과 로봇 카메라는 흔들리지 않는다."""
        after = self.blast
        return 0.0 if after is None or after < 0 else math.exp(-after / self.now["METEOR"]["SHAKE_TIME"])

    # ---- 움직임 ----
    def drive(self, v, dt):
        """바퀴대로라면 v = (vx, vy, wz, 로봇 기준)로 갈 때, 날씨 때문에 실제로 움직이는 속도 (로봇 기준)."""
        if not self.now or getattr(self.world, "held", False):      # 마우스로 끄는 중에는 밀리지 않는다
            self.sliding = None
            return v
        c, s = math.cos(self.world.yaw), math.sin(self.world.yaw)
        x, y, wz = v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2]
        if "SLIP" in self.now:
            x, y, wz = self._slide((x, y, wz), self.now["SLIP"], dt)
        if "GUST" in self.now and any(v):
            gx, gy = self.gust()
            x, y = x + gx, y + gy
        px, py, near = self.pull(self.world.x, self.world.y)
        if near:
            x, y, wz = x + px, y + py, wz + near * self.now["TORNADO"]["TURN"]
        return x * c + y * s, y * c - x * s, wz

    def _slide(self, want, slip, dt):
        """바퀴의 속도를 천천히 따라간다. 멈춰도 가던 쪽으로 조금 더 간다 (몸이 돌아도 미끄러지는 방향은 그대로)."""
        k = 1 - math.exp(-dt / slip["TIME"])
        now = self.sliding or (0.0, 0.0, 0.0)
        now = tuple(a + (b - a) * k for a, b in zip(now, want))
        if not any(want) and math.hypot(*now[:2]) < slip["STOP"] and abs(now[2]) < 10 * slip["STOP"]:
            now = 0.0, 0.0, 0.0
        self.sliding = now
        return now

    def gust(self):
        """바람에 밀리는 속도 (트랙 기준 m/s). 세졌다 약해졌다 한다."""
        c = self.now["GUST"]
        wave = 0.6 + 0.4 * math.sin(math.tau * self.t / c["PERIOD"]) * math.sin(math.tau * self.t / (2.7 * c["PERIOD"]))
        return c["PUSH"][0] * wave, self.world.flip * c["PUSH"][1] * wave

    def pull(self, x, y):
        """회오리가 (x, y)를 끄는 속도 (트랙 기준 m/s)와 세기 0~1. 가운데로 끌면서 화면의 회오리처럼 반시계로 돌린다."""
        spot = self.tornado
        if spot is None:
            return 0.0, 0.0, 0.0
        c = self.now["TORNADO"]
        dx, dy = spot[0] - x, spot[1] - y
        d = math.hypot(dx, dy)
        near = max(0.0, 1 - d / c["REACH"])
        if not near or d < 1e-6:
            return 0.0, 0.0, near
        inward = min(c["PULL"] * near, d * 5)       # 가운데를 지나쳐 떨지 않게
        return (dx * inward + dy * c["SWIRL"] * near) / d, (dy * inward - dx * c["SWIRL"] * near) / d, near

    def step(self, dt):
        self.t += dt
        if "LIGHTNING" in self.now:
            c = self.now["LIGHTNING"]
            self.flash = max(0.0, self.flash - dt / c["FADE"])
            if self.t >= self.next_flash:
                self.flash, self.next_flash = 1.0, self.t + self.rng.uniform(*c["INTERVAL"])
        if "METEOR" in self.now:
            c, after = self.now["METEOR"], self.blast
            self.flash = 0.0 if after < 0 else min(1.0, max(0.0, 1 - (after - c["WHITE_TIME"]) / c["FADE"]))
