# 김주형 : 4단계 — 실제에 가까운 가짜 로봇으로 driving.py 시험

# sim_robot.py — fake_input.py 는 명령한 속도 그대로 움직이는 이상적인 로봇이고,
#                여기서는 모터와 카메라가 실제처럼 불완전한 로봇으로 시험한다.
#
#   모터   : 명령 → to_pwm() → 바퀴 4개. 데드밴드(출발 마찰 > 주행 마찰), 바퀴마다 다른 힘, 반응 지연
#   카메라 : 측정 지연, 잡음, 가끔 차선 놓침, 전방·후방 카메라가 로봇 중심에서 앞뒤로 떨어져 달림
#
# 실행:  python auto/driving/sim_robot.py      → 조건별 표 출력, 마지막에 OK
#
# 로봇의 "진짜" 값은 가정이다. 게인을 확정하는 용도가 아니라, 값이 달라져도 버티는지 보는 용도.

import math
import random
from collections import deque

import driving
from driving import D0, LineCore as LineTracker      # 여기의 가상 로봇은 PWM 이 다르므로 상태 머신만 시험. 실측 PWM 은 sim_auto.py

DT, SUB = 0.05, 5                    # 제어 주기 [s], 한 주기를 나눠 계산하는 수
LANE_LEN, W = 3.0, 0.58              # 차선 길이, 테이프 중심선 사이 폭 [m]
FIT_MAX, VIS_Y = 1.8, 0.45           # x_far 상한, 차선이 보이는 최대 |y| [m]
WRONG_Y = 0.33                       # 라인 밖 이 거리에서 차선을 새로 잡으면 반대쪽 라인으로 착각함 [m]
SEE_MIN = 0.65                       # 라인이 이보다 짧게 보이면 coordinate.py 가 차선으로 인정하지 않음 [m]
WHEELS = ("FL", "FR", "RL", "RR")

# 가짜 로봇의 진짜 값 (가정)
TRUE = dict(
    start=50, run=42,                # 바퀴가 출발하는 PWM / 도는 중에 멈추는 PWM
    kx=400.0, ky=550.0, kr=120.0,    # run 위로 1 m/s, 1 m/s(횡), 1 rad/s 당 PWM
    gain=(1.0, 1.0, 1.0, 1.0),       # 바퀴별 힘 (FL, FR, RL, RR)
    tau=0.08,                        # 모터 반응 지연 [s]
    delay=0.15,                      # 카메라 촬영 → 좌표 출력 지연 [s]
    noise_y=0.004, noise_psi=0.4,    # 측정 잡음 (표준편차) [m], [deg]
    miss=0.0,                        # 프레임마다 차선을 놓칠 확률
    cam_x=0.10,                      # 로봇 중심에서 전방·후방 카메라까지 거리 [m]
)


class SimRobot:
    def __init__(self, x=1.0, y=W / 2 - D0, psi_deg=0.0, seed=1, **over):
        self.p = {**TRUE, **over}
        self.x, self.y, self.psi = x, y, math.radians(psi_deg)
        self.v = dict.fromkeys(WHEELS, 0.0)        # 바퀴 속도 (run 위로 남은 PWM 단위)
        self.rng = random.Random(seed)
        self._wrong = {+1: None, -1: None}         # 카메라별 라인 착각 [m]. None = 차선을 잡고 있지 않음
        self._q = deque()

    def _see(self, d):
        """카메라 하나의 res.robot. d = +1 전방, -1 후방 (뒤를 보므로 y 부호가 반대)."""
        y = d * (self.y + d * self.p["cam_x"] * math.sin(self.psi))
        x_far = (LANE_LEN - self.x if d > 0 else self.x) - self.p["cam_x"]
        if abs(y) > VIS_Y or x_far < SEE_MIN or self.rng.random() < self.p["miss"]:
            self._wrong[d] = None
            return {"ok": False, "y": None, "psi_deg": None, "lane_width": None, "lane_mode": "none", "x_far": None}
        if self._wrong[d] is None:
            self._wrong[d] = -math.copysign(W, y) if abs(y) > WRONG_Y else 0.0
        psi = math.degrees(self.psi) + self.rng.gauss(0, self.p["noise_psi"])
        return {"ok": True, "y": y + self._wrong[d] + self.rng.gauss(0, self.p["noise_y"]), "psi_deg": max(-10, min(10, psi)),
                "lane_width": W, "lane_mode": "left_only", "x_far": min(FIT_MAX, x_far)}

    def camera(self):
        """지연된 (전방, 후방) res.robot."""
        self._q.append((self._see(+1), self._see(-1)))
        return self._q.popleft() if len(self._q) > round(self.p["delay"] / DT) else self._q[0]

    def move(self, pwm):
        p, h = self.p, DT / SUB
        for _ in range(SUB):
            for w, g in zip(WHEELS, p["gain"]):
                u = pwm[w] * g
                rolling = abs(self.v[w]) > 1 and self.v[w] * u > 0
                free = abs(u) - p["run"] if abs(u) > (p["run"] if rolling else p["start"]) else 0.0
                target = math.copysign(max(0.0, free), u)
                self.v[w] += (target - self.v[w]) * min(1.0, h / p["tau"])
            fl, fr, rl, rr = (self.v[w] for w in WHEELS)
            vx = (fl + fr + rl + rr) / 4 / p["kx"]
            vy = (-fl + fr + rl - rr) / 4 / p["ky"]
            wz = (-fl + fr - rl + rr) / 4 / p["kr"]
            c, s = math.cos(self.psi), math.sin(self.psi)
            self.x += (vx * c - vy * s) * h
            self.y += (vx * s + vy * c) * h
            self.psi += wz * h


class NoTrim(LineTracker):
    """2단계를 끈 것: DRIVE 에서 vx 만 낸다."""
    def _decide(self, *a):
        cmd, st = super()._decide(*a)
        if cmd is not None and self.state == "DRIVE":
            cmd = driving.DriveCommand(cmd.vx, 0, 0)
        return cmd, st


def simulate(secs=60, pwm_min=50, k_err=1.0, offset=(0.0, 0.0), tracker=LineTracker, const=None, **over):
    """driving.py 상수를 '측정한 값'으로 놓고 돌린 결과.

    pwm_min, k_err: 측정한 PWM_MIN, 속도 계수가 진짜의 몇 배인지.  offset: 출발 (거리 오차 m, 헤딩 deg)
    const: 바꿔서 시험할 driving.py 상수.  over: 바꿀 로봇의 진짜 값 (TRUE)
    """
    true = {**TRUE, **over}
    use = {"A_D": 0.03, "A_PSI": math.radians(5), "B_PSI": math.radians(2),      # 이 가짜 로봇은 연속으로 천천히 돌 수 있어 좁은 기준으로 시험
           "PWM_MIN": pwm_min, "PWM_PER_MPS_X": true["kx"] * k_err, "PWM_PER_MPS_Y": true["ky"] * k_err,
           "PWM_PER_RADPS": true["kr"] * k_err, **(const or {})}
    saved = {n: getattr(driving, n) for n in use}
    try:
        for name, v in use.items():
            setattr(driving, name, v)
        t = tracker(speed=0.15)              # 이 가짜 로봇의 PWM 값에 맞춘 속도
        r = SimRobot(y=W / 2 - D0 + offset[0], psi_deg=offset[1], **over)
        n, drive, stops, first, flips = round(secs / DT), 0, 0, None, 0
        ys, ps, last, last_dir, ends = [], [], "DRIVE", 1, []
        for k in range(n):
            front, rear = r.camera()
            cmd, st = t.update(front, rear, dt=DT)
            r.move(driving.to_pwm(cmd))
            drive += st.state == "DRIVE"
            stops += st.state != "DRIVE" and last == "DRIVE"
            flips += st.direction != last_dir
            ends.append(min(r.x, LANE_LEN - r.x) - r.p["cam_x"])     # 카메라에서 차선 끝까지
            last, last_dir = st.state, st.direction
            if first is None and st.state == "DRIVE":
                first = k * DT
            if first is not None and k * DT > first + 5:         # 자리 잡은 뒤의 오차
                ys.append(abs(r.y - (W / 2 - D0)) * 100)
                ps.append(abs(math.degrees(r.psi)))
        return dict(end=min(ends), drive=drive / n, stops=stops, first=first, flips=flips, state=t.state,
                    y=sum(ys) / len(ys) if ys else None, ymax=max(ys, default=None),
                    psi=sum(ps) / len(ps) if ps else None, psimax=max(ps, default=None))
    finally:
        for name, v in saved.items():
            setattr(driving, name, v)


def ok(r):
    """갇히지 않고, 대부분 주행하고, 거리 오차가 멈춤 기준(3 cm) 안이고, 차선 끝을 10 cm 넘게 지나치지 않음."""
    return r["drive"] > 0.85 and r["flips"] >= 1 and r["ymax"] is not None and r["ymax"] < 3 and r["end"] > -0.10


def show(name, r):
    err = ("주행 시작 못 함 (" + r["state"] + " 에 갇힘)" if r["y"] is None else
           f"거리 {r['y']:4.1f} / {r['ymax']:4.1f} cm   헤딩 {r['psi']:3.1f} / {r['psimax']:4.1f}°")
    print(f"  {'통과' if ok(r) else '실패'}  주행 {r['drive']:4.0%}  멈춤 {r['stops']:2d}번  {err}   {name}")


def random_robot(i):
    """진짜 값과 측정 오차를 무작위로 정한 로봇."""
    r = random.Random(i)
    start = r.uniform(30, 70)
    return dict(start=start, run=start - r.uniform(0, 12), pwm_min=start + r.uniform(-5, 15), k_err=r.uniform(0.8, 1.25),
                kx=r.uniform(250, 600), ky=r.uniform(350, 900), kr=r.uniform(60, 200),
                gain=tuple(r.uniform(0.9, 1.1) for _ in WHEELS), tau=r.uniform(0.03, 0.15),
                delay=r.uniform(0.05, 0.25), miss=r.uniform(0, 0.03), cam_x=r.uniform(0.05, 0.12),
                offset=(r.uniform(-0.08, 0.08), r.uniform(-8, 8)), seed=i)


def main():
    off = dict(offset=(-0.08, 8))                # 8 cm, 8° 비켜서 출발
    lr = (0.9, 1.1, 0.9, 1.1)                    # 왼쪽 바퀴는 약하고 오른쪽은 강함 → 왼쪽으로 돎

    print("== 로봇과 측정값이 달라져도 버티는지 (60초, 오차는 평균 / 최대)")
    for name, kw in [
        ("기본 로봇", {}),
        ("PWM_MIN 을 20 작게 잼", dict(pwm_min=30)), ("PWM_MIN 을 20 크게 잼", dict(pwm_min=70)),
        ("속도 계수를 0.7배로 잼", dict(k_err=0.7)), ("속도 계수를 1.4배로 잼", dict(k_err=1.4)),
        ("좌우 바퀴 힘 ±10%", dict(gain=lr)), ("카메라 지연 0.3초", dict(delay=0.3)),
        ("차선을 2% 확률로 놓침", dict(miss=0.02)),
        ("나쁜 조건 겹침", dict(gain=lr, delay=0.25, pwm_min=60, k_err=1.2, miss=0.02))]:
        r = simulate(**off, **kw)
        show(name, r)
        assert ok(r), name

    print("\n== 단계를 하나씩 끄면 (실패하거나 나빠져야 정상)")
    bad = dict(gain=lr, miss=0.02, **off)
    full = simulate(**bad)
    show("모두 켬", full)
    no1 = simulate(**{**bad, "pwm_min": 0})
    show("1단계 끔: 데드밴드 보정 없음", no1)
    no2 = simulate(**bad, tracker=NoTrim)
    show("2단계 끔: 주행 중 미세 보정 없음", no2)
    no3 = simulate(**bad, const=dict(KI_Y=0.0, KI_PSI=0.0))
    show("3단계 끔: P 제어만", no3)
    no4 = simulate(**bad, const=dict(LOST_SEC=0.0))
    show("4단계 끔: 한 프레임만 놓쳐도 정지", no4)
    assert ok(full) and no1["y"] is None
    assert no2["stops"] > full["stops"] + 5 and no3["psi"] > 2 * full["psi"] and no4["stops"] > full["stops"] + 5

    print("\n== 무작위 로봇 100대 (각 40초), 게인을 바꿔 가며")
    for m in (0.5, 0.75, 1.0, 1.5, 2.0):
        gains = dict(K_Y=driving.K_Y * m, K_PSI=driving.K_PSI * m, KI_Y=driving.KI_Y * m * m, KI_PSI=driving.KI_PSI * m * m)
        res = [simulate(40, const=gains, **random_robot(i)) for i in range(100)]
        passed = sum(map(ok, res))
        print(f"  게인 {m:4.2f}배: 100대 중 {passed}대 통과   차선 끝까지 가장 가까웠던 거리 {min(r['end'] for r in res) * 100:.0f} cm")
        if m == 1.0:
            assert passed == 100

    print("\nOK")


if __name__ == "__main__":
    main()
