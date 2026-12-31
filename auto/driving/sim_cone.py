# 김주형 : 라바콘 회피 시험 (카메라·모터 없이 driving.py 시험)

# sim_cone.py — fake_input.py 의 이상적인 로봇과 sim_robot.py 의 불완전한 로봇 앞에 라바콘을 놓고,
#               닿지 않고 지나간 뒤 라인 간격 d0 로 돌아오는지 확인한다.
#
# 실행:  python auto/driving/sim_cone.py      → 시나리오와 무작위 로봇 100대, 마지막에 OK
#
# 가짜 YOLO 는 진행 방향 카메라의 시야각 안에 있는 라바콘만 보고, 가까우면 거리를 None 으로 준다 (cone.py 와 같은 형식).

import math
import random

import driving
import fake_input
import sim_robot
from concurrent.futures import ProcessPoolExecutor

from driving import D0, LineCore as LineTracker      # 여기의 가상 로봇은 PWM 이 다르므로 상태 머신만 시험. 실측 PWM 은 sim_auto.py
from fake_input import DT, W, FakeWorld, run, y0

ROBOT_L, ROBOT_W = 0.209, 0.166      # 로봇 크기 [m]
CONE_R = 0.057                       # 바닥판 8x8 cm 가 비스듬히 놓였을 때의 반폭 [m]
CAM_X = 0.10                         # 로봇 중심에서 카메라까지 [m]
FOV_HALF = math.radians(30)          # 카메라 시야각의 절반
BLIND = 0.30                         # 이보다 가까우면 거리 모름 (cone.py 의 NEAR) [m]


def gap(x, y, psi, cone):
    """로봇(직사각형)과 라바콘(원) 사이 틈 [m]. 0 이하면 닿음."""
    dx, dy = cone[0] - x, cone[1] - y
    c, s = math.cos(psi), math.sin(psi)
    u, v = abs(dx * c + dy * s) - ROBOT_L / 2, abs(-dx * s + dy * c) - ROBOT_W / 2
    return math.hypot(max(u, 0), max(v, 0)) - CONE_R


def see_cone(x, y, psi, d, cone):
    """d 방향(+1 전방, -1 후방) 카메라가 본 라바콘. 후방은 뒤를 보므로 dy 부호가 반대."""
    if cone is None:
        return None
    dx, dy = d * (cone[0] - x) - CAM_X, cone[1] - y
    if dx < 0.03 or abs(math.atan2(dy, dx) - d * psi) > FOV_HALF:
        return None
    dist = dx - 0.04                 # 박스 아래쪽 = 바닥판의 가까운 변
    return {"dist": dist if dist > BLIND else None, "dy": d * dy}


class ConeWorld(FakeWorld):
    """이상적인 로봇 + 라바콘. 매 프레임 틈을 기록한다."""
    def __init__(self, cone, **kw):
        super().__init__(**kw)
        self.cone, self.gap, self.k = cone, math.inf, 0
        self.plan = {}               # 프레임 번호 → 그때 할 일

    def front(self):
        if self.k in self.plan:
            self.plan[self.k](self)
        self.k += 1
        if self.cone:
            self.gap = min(self.gap, gap(self.x, self.y, self.psi, self.cone))
        return {**super().front(), "cone": see_cone(self.x, self.y, self.psi, +1, self.cone)}

    def rear(self):
        return {**super().rear(), "cone": see_cone(self.x, self.y, self.psi, -1, self.cone)}


class ConeRobot(sim_robot.SimRobot):
    """데드밴드·지연·잡음이 있는 로봇 + 라바콘. YOLO 는 4프레임(0.2초)에 한 번, 10% 는 놓침."""
    cone = None

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.k = 0

    def camera(self):
        self.k += 1
        return super().camera()

    def _see(self, d):
        c = None
        if self.k % 4 == 0 and self.rng.random() > 0.1:
            c = see_cone(self.x, self.y, self.psi, d, self.cone)
        if c:
            c["dy"] += self.rng.gauss(0, 0.007)
            if c["dist"] is not None:
                c["dist"] += self.rng.gauss(0, 0.015)
        return {**super()._see(d), "cone": c}


def trip(i, secs=45):
    """무작위 로봇 i 가 라바콘 하나를 두고 왕복. (최소 틈, 회피한 방향들, 마지막 상태, 거리 오차)"""
    kw = sim_robot.random_robot(i)
    pwm_min, k_err = kw.pop("pwm_min"), kw.pop("k_err")
    off, r = kw.pop("offset"), random.Random(1000 + i)
    true = {**sim_robot.TRUE, **kw}
    use = {"PWM_MIN": pwm_min, "PWM_PER_MPS_X": true["kx"] * k_err,
           "PWM_PER_MPS_Y": true["ky"] * k_err, "PWM_PER_RADPS": true["kr"] * k_err}
    saved = {n: getattr(driving, n) for n in use}
    try:
        for n, v in use.items():
            setattr(driving, n, v)
        t, bot = LineTracker(speed=0.15), ConeRobot(x=0.9, y=y0(+1) + off[0] / 2, psi_deg=off[1] / 2, **kw)
        bot.cone = (r.uniform(1.6, 1.9), y0(+1) + r.uniform(-0.08, 0.08))
        g, dirs, n = math.inf, set(), round(secs / DT)
        for _ in range(n):
            cmd, st = t.update(*bot.camera(), dt=DT)
            bot.move(driving.to_pwm(cmd))
            g = min(g, gap(bot.x, bot.y, bot.psi, bot.cone))
            if st.state == "PASS":
                dirs.add(st.direction)
        return g, dirs, st.state
    finally:
        for n, v in saved.items():
            setattr(driving, n, v)


def main():
    home = y0(+1)

    # 1) 전진: AVOID_DIST 에서 비키고, 지나가고, 원래 간격으로
    w = ConeWorld((1.7, home), x=0.8)
    seen = []
    w.move = lambda vx, vy, wz, mv=w.move: (seen.append((1.7 - w.x - CAM_X - 0.04, vy)), mv(vx, vy, wz))
    t, s, _ = run("1. 전진 회피", w, 275)
    assert s[:5] == ["DRIVE", "AVOID", "PASS", "ALIGN_LAT", "DRIVE"], s
    start = next(d for d, vy in seen if vy < -0.02)          # 옆으로 움직이기 시작한 거리
    assert driving.AVOID_DIST - 0.04 < start <= driving.AVOID_DIST, start             # 너무 멀 때 피하지 않음
    assert w.gap > driving.CONE_GAP - 0.01 and abs(w.y - home) < 0.03, (w.gap, w.y)

    # 2) 라바콘을 그대로 두고 왕복: 후진할 때도 오른쪽으로 피함
    w = ConeWorld((1.6, home), x=0.9)
    t, s, _ = run("2. 왕복하며 회피", w, 1300)
    assert t.dirs[:3] == [+1, -1, +1] and s.count("PASS") >= 2, (t.dirs, s)
    assert w.gap > driving.CONE_GAP - 0.01, w.gap

    # 3) 바로 앞(카메라 앞 15 cm)에 갑자기 놓임: 거리를 몰라도 바로 피함
    w = ConeWorld(None, x=1.0)
    w.plan = {20: lambda w: setattr(w, "cone", (w.x + CAM_X + 0.15 + CONE_R, home))}
    t, s, _ = run("3. 바로 앞에 갑자기 나타남", w, 420)
    assert s[:5] == ["DRIVE", "AVOID", "PASS", "ALIGN_LAT", "DRIVE"], s
    assert w.gap > driving.CONE_GAP - 0.01, w.gap

    # 4) 비킬 자리가 없으면 정지 + 경고, 치우면 다시 주행
    w = ConeWorld((2.0, -0.05), x=1.0, y=home - 0.05)
    tr = LineTracker(d0=D0 + 0.05)
    w.plan = {200: lambda w: (blocked.append((tr.state, tr.alarm)), setattr(w, "cone", None))}
    blocked = []
    t, s, _ = run("4. 비킬 자리 없음", w, 260, tracker=tr)
    assert blocked == [("HOLD", True)] and w.gap > 0.2, (blocked, w.gap)
    assert t.state == "DRIVE" and not t.alarm and "AVOID" not in s, s

    # 5) 지나갈 길 밖(오른쪽)에 있는 라바콘은 무시
    w = ConeWorld((2.0, -0.12), x=1.0)
    t, s, _ = run("5. 길 밖의 라바콘", w, 240)
    assert set(s) == {"DRIVE"} and w.gap > 0, s

    # 6) 지나가는 중 방호 시작 → 방호가 먼저. 끝나면 라바콘에 닿지 않고 복귀
    w = ConeWorld((2.0, home), x=1.0)
    guard = lambda k: (130 <= k < 160, False, (0.0, 0.0))
    t, s, ret = run("6. 회피 중 방호", w, 290, guard=guard)
    assert "PASS" in s[:s.index("YIELD")] and ret and s[-1] == "DRIVE", s
    assert w.gap > driving.CONE_GAP - 0.01 and abs(w.y - home) < 0.03, (w.gap, w.y)

    # 7) 라바콘이 차선 끝 근처: 지나가는 중이나 직후에 방향이 바뀌어도 닿지 않음
    print("\n== 7. 차선 끝 근처의 라바콘")
    for x in (2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8, 2.9, 3.0):
        w = ConeWorld((x, home), x=1.0)
        t, s, _ = run(f"   라바콘 x = {x}", w, 700)
        assert -1 in t.dirs and w.gap > driving.CONE_GAP - 0.01, (x, t.dirs, s, w.gap)

    # 7-1) 라바콘을 지나 라인으로 돌아온 직후 방향이 바뀌어도, 비키기 시작하는 거리는 같음
    w = ConeWorld((1.6, home), x=0.9)
    seen, tr = [], LineTracker(speed=0.15)
    w.move = lambda vx, vy, wz, mv=w.move: (seen.append((tr.state, tr.direction, abs(1.6 - w.x) - CAM_X - 0.04)), mv(vx, vy, wz))
    run("7-1. 돌아온 직후 방향 전환", w, 1300, tracker=tr)
    starts = [(d, x) for (s0, _, _), (s1, d, x) in zip(seen, seen[1:]) if s1 == "AVOID" and s0 != "AVOID" and s0 != "PASS"]
    print("  비키기 시작한 거리:", ", ".join(f"{'전진' if d > 0 else '후진'} {x * 100:.0f} cm" for d, x in starts))
    assert {d for d, _ in starts} == {+1, -1}, starts
    assert all(driving.AVOID_DIST - 0.04 < x <= driving.AVOID_DIST for _, x in starts), starts

    # 8) 지나가는 중 차선을 놓침 → 정지 → 다시 보이면 이어서 회피
    w = ConeWorld((2.0, home), x=1.0)
    t, s, _ = run("8. 회피 중 차선 놓침", w, 270, hide=lambda k: 120 <= k < 140)
    assert "HOLD" in s and s[-1] == "DRIVE" and w.gap > driving.CONE_GAP - 0.01, (s, w.gap)

    # 9) 오른쪽 라인을 따라가면 왼쪽(라인 안쪽)으로 피함
    w = ConeWorld((1.7, -home), x=0.8, y=-home)
    t, s, _ = run("9. 오른쪽 라인을 따라갈 때", w, 275, tracker=LineTracker(follow_side=-1))
    assert "PASS" in s and w.gap > driving.CONE_GAP - 0.01 and abs(w.y + home) < 0.03, (s, w.gap)

    print("\n== 10. 무작위 로봇 100대 (데드밴드·지연·잡음, YOLO 초당 5번, 45초 왕복)")
    driving.PASS_EXTRA = driving.PASS_BACK = 0.10        # 속도를 최대 25% 틀리게 잰 로봇들이라 더 지나간 뒤 돌아옴. 실제 여유 값은 sim_auto.py 에서 확인
    with ProcessPoolExecutor() as pool:
        res = list(pool.map(trip, range(100)))
    hit = [i for i, r in enumerate(res) if r[0] <= 0]
    both = sum(r[1] == {+1, -1} for r in res)
    print(f"  닿은 로봇 {len(hit)}대, 양방향 모두 회피 {both}대, 가장 좁았던 틈 {min(r[0] for r in res) * 100:.1f} cm")
    assert not hit and both == 100, (hit, [i for i, r in enumerate(res) if r[1] != {+1, -1}])

    print("\nOK")


if __name__ == "__main__":
    main()
