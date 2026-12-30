# 김주형 : AUTO 모드 주행 시험 (PC용, 카메라·모터 없음)

# sim_auto.py — main/control.py 의 AUTO 가 쓰는 auto_drive.AutoDrive 를 그대로, 실측한 속도로 움직이는 가짜 로봇에 이어 왕복시킨다.
#   전방·후방 카메라 모두 라인과 라바콘을 본다 (control.py 와 같음). 후방 값은 보정의 0점 기준으로 준다.
#
# 실행:  python3 auto/driving/sim_auto.py      → 조건별 왕복 결과, 마지막에 OK

import math
import os
import random
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import sim_cone  # noqa: E402
from auto.driving import auto_drive  # noqa: E402
from test_logic import MeasuredRobot  # noqa: E402

LEN, HOME = 3.0, 0.14                        # 차선 길이, 목표 옆 위치 [m]
RANDOM = 1000                                # 무작위 로봇 수
SEE = 0.5                                    # 차선이 이만큼은 남아 있어야 카메라에 보임 [m]


class Robot(MeasuredRobot):
    """test_logic 의 가짜 로봇에 후방 카메라와 실차에서 본 쏠림을 더한 것. 차선은 x = 0 ~ LEN."""
    ROT = (*MeasuredRobot.ROT, (20, 2.12), (50, 2.67))       # 팀 속도표 (simulation/config.yaml MOTOR_TABLE)

    def __init__(self, seed, cones=(), frame=0.07, every=2, lean=3.5, spin=(-2.7, 1.9), pace=1.0, x=0.5, hide=0.35, rear_cone=True, start=(0.0, 0.0), guard=(), twist=-0.85, **kw):
        super().__init__(*start, seed=seed, step=frame, twist=twist, **kw)       # 왼쪽으로 가면 오른쪽으로 돎 (12-29, 30 기록: 1 m 에 0.85 rad 쯤)
        self.held = 0.0                                      # 멈춘 채로 밀고 있은 시간 [s]
        self.x, self.cones, self.every, self.k = x, cones, every, 0          # every: 라바콘은 몇 화면에 한 번 찾는지
        self.lean, self.spin, self.pace, self.hide, self.rear_cone = math.radians(lean), spin, pace, hide, rear_cone
        self.guard = guard                                   # 방호가 끼어드는 (시작, 끝) 시각들. 그동안 오른쪽으로 비킴
        self.touch, self.wander = math.inf, 0.0

    def send(self, values):
        fl, rl, fr, rr = values
        super().send(dict(FL=fl, FR=fr, RL=rl, RR=rr))

    def sleep(self, sec):
        d = (self.v[0] > 0.03) - (self.v[0] < -0.03)
        if self.rng.random() < 0.05:                         # 몸이 저절로 도는 양은 실차 기록처럼 들쭉날쭉함
            self.wander = self.rng.gauss(0, 1.0)
        self.drift = -abs(self.v[0]) * d * self.lean, math.radians((self.spin[0] if d > 0 else self.spin[1] if d else 0) + (self.wander if d else 0))
        psi, x = self.psi, self.x
        cmd = self.pwm
        if cmd[0] == 0 and (cmd[1] or cmd[2]):               # 멈춘 바퀴는 약하게 밀면 늦게 움직이기 시작함 (12-30 기록: 횡 12 로 0.13초면 73% 가 안 움직임)
            need = 0.08 + 0.04 * (15 - abs(cmd[1])) if cmd[1] else 0.005 * (40 - abs(cmd[2]))
            wait = min(sec, max(0.0, need - self.held)) if abs(self.v[1]) + 0.1 * abs(self.v[2]) < 0.03 else 0.0
            self.held += wait
            self.pwm = (0, 0, 0)
            super().sleep(wait)
            self.pwm, sec = cmd, sec - wait
        else:
            self.held = 0.0
        super().sleep(sec)
        self.x = x + (self.x - x) * self.pace
        self.touch = min([self.touch, *(sim_cone.gap(self.x, self.y, self.psi, c) for c in self.cones)])
        self.seen[-1] = self.t, self.y, self.psi, self.x

    def look(self, d):
        """d 방향 카메라가 본 것 (auto_drive.lane_robot 의 형식)"""
        _, y, psi, x = next((s for s in reversed(self.seen) if s[0] <= self.t - self.delay), self.seen[0])
        left = (LEN - x if d > 0 else x) - 0.1
        ahead = [d * (c[0] - x) - 0.14 for c in self.cones if abs(c[1] - 0.2) < 0.12 and abs(y - HOME) < 0.05]
        cones = [sim_cone.see_cone(x, y, psi, d, c) for c in self.cones] if (d > 0 or self.rear_cone) and self.k % self.every == 0 else []
        cone = min((c for c in cones if c), key=lambda c: c["dist"] or 0, default=None)
        out = {"t": self.t, "cone": None, "x_far": None, "ok": False, "y": None, "psi_deg": None, "lane_mode": "none"}
        if left < SEE or any(0 < a < self.hide for a in ahead):
            return out
        far = min([left, 1.8, *(a + 0.1 for a in ahead if a > 0)])           # 라바콘이 그 너머의 라인을 가림
        side, back = (0.0, 0.0) if d > 0 else (auto_drive.REAR_RIGHT, auto_drive.REAR_BACK)
        cone = cone and {"dist": None if cone["dist"] is None else cone["dist"] + back, "dy": cone["dy"] - side}
        return {**out, "ok": True, "y": d * y + side + self.rng.gauss(0, 0.004), "psi_deg": max(-10.0, min(10.0, math.degrees(psi) + self.rng.gauss(0, 0.4))),
                "lane_width": 0.58, "lane_mode": "left_only", "x_far": far + back + self.rng.gauss(0, 0.02), "cone": cone,
                "shot": max(1e-9, self.t - self.delay + auto_drive.CAM_INSIDE)}      # 카메라 안에서 늦은 것은 잴 수 없음


def trip(job):
    """한 번 달린 결과: (틈 [m], 방향을 바꾼 x 들, 라인에서 가장 멀어진 거리, 가장 오래 멈춘 시간, 앞뒤 끝, 비킨 채로 지난 방향)"""
    seed, sec, kw = job
    r = Robot(seed, **kw)
    auto_drive.time = type("Clock", (), {"monotonic": staticmethod(lambda: r.t)})
    auto = auto_drive.AutoDrive()
    turns, off, stand, still, dirs, way, xs = [], 0.0, 0.0, [0.0, r.x, r.y], set(), 1, []
    while r.t < sec:
        r.sleep(r.step)
        r.k += 1
        busy = any(a < r.t < b for a, b in r.guard)
        r.send(auto.step(r.look(+1), r.look(-1), ((12, -12, -12, 12), (0.0, -0.148)) if busy else None))
        d = auto.tracker.direction
        if d != way:
            way = d
            turns.append(r.x)
        if auto.tracker.state == "PASS":
            dirs.add(d)
        if math.hypot(r.x - still[1], r.y - still[2]) > 0.03:
            still = [r.t, r.x, r.y]
        stand = max(stand, r.t - still[0])
        off = max(off, abs(r.y - HOME))
        xs.append(r.x)
    return r.touch, turns, off, stand, (min(xs), max(xs)), dirs


CASES = [("라바콘 없음", {}), ("라바콘 1개", dict(cones=((1.5, 0.20),))), ("테이프에 붙은 라바콘", dict(cones=((1.5, 0.25),))),
         ("라바콘 2개", dict(cones=((1.1, 0.22), (2.0, 0.20)))),
         ("1개, 실제로 15% 빠름", dict(cones=((1.5, 0.20),), pace=1.3)), ("1개, 실제로 10% 느림", dict(cones=((1.5, 0.20),), pace=1.03)),
         ("1개, 초당 10번", dict(cones=((1.5, 0.20),), frame=0.10, every=1)), ("1개, 초당 7번", dict(cones=((1.5, 0.20),), frame=0.14, every=1)),
         ("비켜서 출발", dict(start=(0.06, 8.0), cones=((1.5, 0.20),))), ("방호가 끼어듦", dict(guard=((3, 4), (30, 31)))),
         ("1개, 카메라 지연 0.25초", dict(cones=((1.5, 0.20),), delay=0.25)),
         ("1개, 12-30 실차처럼 0.45초", dict(cones=((1.5, 0.20),), delay=0.45, frame=0.14, every=1, start=(0.08, 1.0))), ("1개, 후방에서 못 찾음", dict(cones=((1.5, 0.20),), rear_cone=False))]
# MeasuredRobot 은 12-23 속도표를 쓰고 driving.py 는 다시 잰 1.14배를 믿으므로, 따로 적지 않은 조건은 1.14배로 맞춘다


def random_trip(i):
    r = random.Random(i)
    return i, 60, dict(cones=((r.uniform(1.2, 1.8), r.uniform(0.16, 0.25)),), pace=1.14 * r.uniform(0.9, 1.1), lean=r.uniform(0, 5),
                       spin=(r.uniform(-4, 1), r.uniform(-1, 3)), delay=r.uniform(0.08, 0.25), tau=r.uniform(0.05, 0.12), side=r.uniform(0.85, 1.15), twist=r.uniform(-1.4, -0.3),
                       frame=r.uniform(0.06, 0.12), every=r.choice((1, 2, 3)), start=(r.uniform(-0.04, 0.05), r.uniform(-7, 7)))


def start_trip(job):
    """출발해서 12초 동안 가장 왼쪽으로 간 y [m] (몸이 틀어진 것 포함)"""
    y, psi, side, twist, seed = job
    r = Robot(seed, start=(HOME - y, psi), side=side, twist=twist, pace=1.14, delay=0.45, frame=0.14, every=1)
    auto_drive.time = type("Clock", (), {"monotonic": staticmethod(lambda: r.t)})
    auto, left = auto_drive.AutoDrive(), r.y
    while r.t < 12:
        r.sleep(r.step)
        r.k += 1
        r.send(auto.step(r.look(+1), r.look(-1)))
        left = max(left, r.y + 0.105 * abs(math.sin(r.psi)))
    return left


def main(n=6, sec=90):
    jobs = [(seed, sec, {"pace": 1.14, **kw}) for _, kw in CASES for seed in range(n)]
    with ProcessPoolExecutor() as pool:
        res = list(pool.map(trip, jobs))
    bad = []
    for i, (name, kw) in enumerate(CASES):
        out = res[i * n:i * n + n]
        ok = [g > 0 and len(t) >= 3 and max(t) > LEN - 0.75 and all(x > LEN - 0.75 or x < 0.75 for x in t) and off < 0.40
              and stand < 6 and lo > 0.05 and hi < LEN - 0.05 for g, t, off, stand, (lo, hi), _ in out]
        print(f"{name:18s} 성공 {sum(ok)}/{n}  틈 {min(o[0] for o in out) * 100:5.1f} cm  돌아선 횟수 {min(len(o[1]) for o in out)}~{max(len(o[1]) for o in out)}"
              f"  차선 끝까지 {min(min(o[4][0], LEN - o[4][1]) for o in out) * 100 - 10:.0f} cm  간격 오차 최대 {max(o[2] for o in out) * 100:.0f} cm  멈춘 시간 최대 {max(o[3] for o in out):.1f}초")
        if not all(ok):
            bad.append(name)
            print("    돌아선 곳:", [[round(x, 1) for x in o[1]] for o, good in zip(out, ok) if not good][:4])
    with ProcessPoolExecutor() as pool:
        out = list(pool.map(trip, map(random_trip, range(RANDOM))))
    hit, stuck = [i for i, o in enumerate(out) if o[0] <= 0], [i for i, o in enumerate(out) if o[3] >= 6 or len(o[1]) < 2]
    print(f"무작위 로봇 {RANDOM}대 (속도 ±10%, 쏠림, 지연, 라바콘 위치): 닿음 {len(hit)}대 {hit}, 멈춰 버림 {len(stuck)}대 {stuck}, "
          f"가장 좁은 틈 {min(o[0] for o in out) * 100:.1f} cm, 양방향 회피 {sum(o[5] == {1, -1} for o in out)}대")
    # 화면이 0.45초 늦어도 출발할 때 왼쪽 바퀴가 선(판 끝)을 넘지 않음 (12-30 실차: 6 cm 에서 출발해 23 cm 까지 가서 빠짐)
    with ProcessPoolExecutor() as pool:
        left = list(pool.map(start_trip, [(y, psi, side, tw, s) for y in (0.06, 0.14, 0.20) for psi in (-5, 1, 5) for side in (0.85, 1.15, 1.5) for tw in (-1.4, -0.4) for s in (1, 2)]))
    over = sum(v > 0.295 - 0.083 for v in left)
    print(f"화면이 0.45초 늦을 때 출발: 가장 왼쪽 {max(left) * 100:.0f} cm, 왼쪽 바퀴가 선을 넘음 {over}/{len(left)}")
    if over:
        bad.append("출발")
    # 카메라가 끊기면 0.5초 안에 바퀴가 멈추고, 다시 나오면 이어서 감
    r = Robot(1, cones=((1.5, 0.20),), pace=1.14)
    auto_drive.time = type("Clock", (), {"monotonic": staticmethod(lambda: r.t)})
    auto, ran = auto_drive.AutoDrive(), []
    front = rear = None
    while r.t < 12:
        r.sleep(r.step)
        r.k += 1
        if not 4 < r.t < 7:
            front, rear = r.look(+1), r.look(-1)
        values = auto.step(front, rear)
        r.send(values)
        ran.append((r.t, any(values)))
    assert not any(on for t, on in ran if 4.5 < t < 7) and any(on for t, on in ran if t > 7.5), "카메라 끊김"
    print("카메라 끊김: 0.5초 안에 멈추고 다시 이어 감")
    if len(hit) > RANDOM // 100 or stuck:                    # 나쁜 조건이 겹치면 드물게 닿음 (1000대 중 4대, 12-30). 1% 를 넘으면 실패
        bad.append("무작위 로봇")
    print("실패:", bad or "없음")
    assert not bad
    print("OK")


if __name__ == "__main__":
    main()
