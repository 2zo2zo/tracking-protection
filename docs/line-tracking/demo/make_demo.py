# 김주형 : 라인 추적 시각화 만들기

# make_demo.py — driving.py 를 sim_robot.py 의 가짜 로봇으로 돌린 기록을 template.html 에 넣어 demo.html 을 만든다.
#
# 실행:  python docs/line-tracking/demo/make_demo.py      (게인 등을 바꾼 뒤 다시 실행하면 화면도 바뀜)
#
# 로봇의 움직임, 상태, PWM 은 모두 driving.py 의 출력이다. 다음만 장면을 위해 정해 둔 것:
#   장면 2 의 작업자와 부딪히는 힘, 장면 3 의 작업자와 방호 이동 (측면 방호 코드가 아님)

import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "auto", "driving"))
import driving
import sim_robot
from driving import LineTracker, to_pwm
from sim_robot import DT, W, D0, WHEELS, TRUE, NoTrim, SimRobot

LANE = sim_robot.LANE_LEN = 3.6              # 화면에 보일 직선 차선 길이 [m]
WEAK_LEFT = (0.9, 1.1, 0.9, 1.1)             # 왼쪽 바퀴가 약해 한쪽으로 쏠리는 로봇


def record(secs, robot, tracker=None, const=None, hook=None, stop=None):
    """한 번 돌린 기록. hook(t, robot) → (takeover, resume, (vx, vy), 작업자 [x, y, 보는 방향 deg, 자재] 또는 None)."""
    use = {"PWM_MIN": 50, "PWM_PER_MPS_X": TRUE["kx"], "PWM_PER_MPS_Y": TRUE["ky"], "PWM_PER_RADPS": TRUE["kr"], **(const or {})}
    saved = {n: getattr(driving, n) for n in use}
    rows = []
    try:
        for n, v in use.items():
            setattr(driving, n, v)
        t = (tracker or LineTracker)()
        for k in range(round(secs / DT)):
            take, resume, g, worker = hook(k * DT, robot) if hook else (False, False, (0, 0), None)
            front, rear = robot.camera()
            d = t.direction
            cmd, st = t.update(front, rear, take, resume, g, DT)
            pwm = to_pwm(cmd) if cmd else None
            seen = front if d > 0 else rear
            rows.append([round(robot.x, 4), round(robot.y, 4), round(math.degrees(robot.psi), 2), st.state, d,
                         None if cmd is None else round((t.side * (W / 2 - D0) - robot.y) * 100, 2),
                         [pwm[w] for w in WHEELS] if pwm else None,
                         [round(v, 3) for v in ((cmd.vx, cmd.vy, cmd.wz) if cmd else (*g, 0))],
                         round(seen["x_far"], 3) if seen["ok"] else None,
                         [round(v, 3) for v in worker] if worker else None])
            if stop and stop(t):
                break
            if cmd is None:                              # 방호 중: 정해 둔 방호 명령대로 이동
                robot.x += g[0] * DT
                robot.y += g[1] * DT
                robot.v = dict.fromkeys(WHEELS, 0.0)
            else:
                robot.move(pwm)
        return rows
    finally:
        for n, v in saved.items():
            setattr(driving, n, v)


def along(path, t):
    """[(시각, x, y, 방향, 자재)] 를 시각 t 로 보간."""
    for a, b in zip(path, path[1:]):
        if a[0] <= t < b[0]:
            u = (t - a[0]) / (b[0] - a[0])
            return [a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u, b[3], b[4]]
    return list(path[-1][1:])


def scene_trip():
    """전체 주행: 앞쪽 차선 끝까지 갔다가 뒤쪽 차선 끝이 보이면 끝."""
    seen = []
    def stop(t):                                         # 후진을 마치고 방향이 다시 바뀌는 순간
        seen.append(t.direction)
        return seen[-1] > 0 and -1 in seen
    rows = record(60, SimRobot(x=0.95, gain=(0.98, 1.02, 0.98, 1.02)), stop=stop)
    return rows + [rows[-1]] * round(1.0 / DT)


def scene_bump():
    """자재를 나르던 작업자가 로봇 옆면에 부딪힘."""
    r = SimRobot(x=0.95, gain=(0.98, 1.02, 0.98, 1.02))
    hit, push, reach = 4.0, 1.0, 0.085 + 0.155           # 부딪히는 시각, 미는 시간, 로봇 중심에서 작업자까지
    at = {}

    def hook(t, r):
        if t < hit:                                      # 오른쪽에서 걸어와 부딪히는 자리에 맞춰 도착
            x = 0.95 + 0.15 * hit + 0.09
            w = along([(0, x, -1.05, 90, 1), (0.6, x, -1.05, 90, 1), (hit, x, W / 2 - D0 - reach, 90, 1)], t)
        elif t < hit + push:
            s = math.sin(math.pi * (t - hit) / push) * math.pi / 2 / push
            r.y += 0.08 * s * DT
            if t < hit + 0.45:                           # 앞쪽 옆면을 밀려 먼저 틀어짐
                r.psi += math.radians(20) * DT
            w = [at.get("x", r.x + 0.09), r.y - reach, 90, 1]
            at.update(x=w[0], y=w[1])
        else:
            x, y = at["x"], at["y"]
            w = along([(hit + push, x, y, 90, 1), (hit + push + 0.5, x, y - 0.03, 90, 1),
                       (hit + push + 3.2, x + 0.25, -0.75, -70, 1), (99, x + 0.25, -0.75, -70, 1)], t)
        return False, False, (0, 0), w
    return record(11, r, hook=hook)


def scene_guard():
    """왼쪽 라인을 도는 로봇이 왼쪽 안전선 밖으로 나가려는 작업자를 막고 돌아옴."""
    r = SimRobot(x=0.95, gain=(0.98, 1.02, 0.98, 1.02))
    wx, start, end = 2.15, 3.2, 8.4
    path = [(0, wx, -0.14, 0, 0), (1.8, wx, -0.14, 0, 0), (5.4, wx, 0.215, 90, 0), (7.4, wx, 0.215, 90, 0), (10.2, wx, -0.14, -90, 0),
            (99, wx, -0.14, 0, 0)]

    def hook(t, r):
        w = along(path, t)
        if start <= t < end:
            gy = 0.30 if r.y < 0.475 else 0.0
            gx = max(0.0, min(0.42, 2.0 * (wx - r.x))) if r.y > 0.36 else 0.0
            return True, False, (gx, gy), w
        return False, False, (0, 0), w
    return record(14.6, r, hook=hook)


STEPS = [  # (이름, 끈 쪽 설명, 끄는 방법)
    ("데드밴드 보정", "작은 명령에 바퀴가 돌지 않아 출발하지 못함", dict(const=dict(PWM_MIN=0))),
    ("주행 중 보정", "조금 벗어날 때마다 멈췄다 다시 출발", dict(tracker=NoTrim)),
    ("PI 제어", "쏠림을 다 막지 못해 틀어진 채 주행", dict(const=dict(KI_Y=0.0, KI_PSI=0.0))),
    ("차선 놓침 대응", "한 프레임만 놓쳐도 급정지", dict(const=dict(LOST_SEC=0.0))),
]


def scene_compare():
    bot = lambda: SimRobot(x=1.0, y=W / 2 - D0 - 0.08, psi_deg=8, gain=WEAK_LEFT, miss=0.02)
    return dict(full=record(30, bot()), steps=[dict(name=n, why=w, rows=record(30, bot(), **kw)) for n, w, kw in STEPS])


def main():
    data = dict(dt=DT, w=W, d0=D0, lane=LANE, camX=TRUE["cam_x"], aD=driving.A_D * 100, aPsi=math.degrees(driving.A_PSI),
                trip=scene_trip(), bump=scene_bump(), guard=scene_guard(), compare=scene_compare())
    with open(os.path.join(HERE, "template.html"), encoding="utf-8") as f:
        html = f.read()
    assert html.count("/*DATA*/null") == 1 and html.count("/*MODELS*/null") == 1
    with open(os.path.join(HERE, "models.json"), encoding="utf-8") as f:       # make_models.py (블렌더) 가 만든 3D 모델
        html = html.replace("/*MODELS*/null", f.read())
    out = os.path.join(HERE, "demo.html")
    with open(out, "w", encoding="utf-8") as f:
        f.write(html.replace("/*DATA*/null", json.dumps(data, ensure_ascii=False, separators=(",", ":"))))
    print(f"{out}  ({os.path.getsize(out) / 1024:.0f} KB)")


if __name__ == "__main__":
    main()
