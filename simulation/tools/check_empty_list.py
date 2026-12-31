"""13e: 추적기(worker_tracker)는 켜져 있는데 작업자 목록이 비었고, 카메라에는 라인 가까이 작업자가 보일 때 방호로 전달되는지.

시뮬레이터 없이 팀의 두 파일만 불러 확인한다: manual/driving/receive.py(모드1), auto/driving/receive.py(모드2).
값은 가짜 통신으로 넣고, 시간은 실제로 흐르게 한다. 바퀴와 방호의 판단은 보지 않는다.
추적기가 작업자를 보낼 때와 꺼졌을 때도 함께 본다. 이 둘에서 전달되지 않으면 확인 방법이 틀린 것이라 시험되지 않음이다.
실행: python tools/integration_check.py --only 13e
"""
import json
import subprocess
import sys
import time
from pathlib import Path

NAME = "13e"
ROOT = Path(__file__).resolve().parent.parent
SPOT = dict(id=1, x=0.60, y=0.145)      # 작업자: 전방 카메라 앞 60 cm, 라인에서 15 cm (차선 가운데가 0, 왼쪽 +)
LINE = 0.295                            # 차선 가운데에서 왼쪽 테이프까지
CASES = {"작업자": "추적기가 보냄", "끊김": "추적기가 꺼짐", "빈 목록": "추적기가 빈 목록을 보냄"}


class FakeMQ:
    """값을 늘 방금 온 것으로 준다. 보낸 값은 sent에 담는다."""

    def __init__(self, values):
        self.values, self.sent = values, []

    def receive_latest(self, *_):
        now = time.monotonic()
        return {topic: {"timestamp": now, "data": {**data, "t": now} if "t" in data else data} for topic, data in self.values.items()}

    def publish(self, topic, data):
        self.sent.append((topic, data))
        return True


def values(tp, case):
    out = {tp.WORKERS: {"workers": [SPOT]}, tp.REAR_WORKERS: {"workers": [], "lane_detected": True},
           tp.LANE: {"robot_y": 0.0, "robot_d": LINE, "lane_detected": True}}
    if case != "끊김":
        full, i = case == "작업자", {"id": SPOT["id"]}
        for topic, row in ((tp.WORKER_POSITION, SPOT), (tp.WORKER_VISIBLE, {**i, "visible": True}),
                           (tp.WORKER_LINE_DISTANCE, {**i, "dist_to_line": LINE - SPOT["y"]}), (tp.WORKER_LINE_TIME, {**i, "time_to_line": None})):
            out[topic] = {"t": 0.0, "workers": [row] if full else []}
    return out


def mode1(tp, case):
    """막을 작업자(TARGET)를 보냈는가"""
    from manual.driving.receive import RiskLink
    mq = FakeMQ(values(tp, case))
    link = RiskLink(mq)

    def step():
        link.update(hidden=True)
        return any(topic == tp.TARGET and data["target_id"] is not None for topic, data in mq.sent)
    return step


def mode2(tp, case):
    """방호(guard.step)에 넘길 전방 작업자가 있는가"""
    from auto.driving.receive import SimLink
    link = SimLink(FakeMQ(values(tp, case)))

    def step():
        front = dict(t=time.monotonic(), robot=dict(ok=True, y=0.0, psi_deg=0.0), workers=[{**SPOT, "vx": 0.0, "vy": 0.0, "src": "meas", "in_lane": True}])
        link.update()
        return bool(link.views(front, {**front, "workers": []})[0]["workers"])
    return step


def measure(limit):
    """{모드: {경우: 전달될 때까지의 초 또는 None}}. limit초까지 기다린다."""
    sys.path.append(str(ROOT.parent))
    from communication import topics as tp
    out = {}
    for mode, make in (("모드1", mode1), ("모드2", mode2)):
        out[mode] = {}
        for case in CASES:
            try:
                step, start = make(tp, case), time.monotonic()
                while not (done := step()) and time.monotonic() - start < limit:
                    time.sleep(0.03)
                out[mode][case] = round(time.monotonic() - start, 2) if done else None
            except AttributeError as e:
                out[mode][case] = f"부르지 못함: {e}"
    return out


def result_of(got, limit):
    fails, untested, v = [], [], {}
    for mode, cases in got.items():
        v |= {f"{mode} {case}": t for case, t in cases.items()}
        wrong = [f"{CASES[c]} {cases[c] or '전달되지 않음'}" for c in ("작업자", "끊김") if not isinstance(cases[c], float)]
        if wrong:
            untested.append(f"{mode}: {', '.join(wrong)}")
        elif not isinstance(cases["빈 목록"], float) or cases["빈 목록"] > limit:
            fails.append(f"{mode}: 추적기가 빈 목록을 보내면 카메라에 보이는 라인 15 cm 앞 작업자가 {limit}초 안에 방호로 전달되지 않음")
    return {"scenario": NAME, "ok": False if fails else None if untested else True, "fails": fails, "untested": "; ".join(untested), "values": v}


def check(cfg):
    limit = cfg["FEATURES"]["INTEGRATION"]["CHECK"]["EMPTY_LIMIT"]
    r = subprocess.run([sys.executable, "-X", "utf8", "-m", "tools.check_empty_list", str(limit * 3)], cwd=ROOT, capture_output=True, text=True,
                       encoding="utf-8", timeout=60, stdin=subprocess.DEVNULL)
    if r.returncode:
        return {"scenario": NAME, "ok": None, "fails": [], "untested": "팀 코드를 부르지 못함: " + (r.stderr.strip().splitlines() or ["?"])[-1], "values": {}}
    return result_of(json.loads(r.stdout.splitlines()[-1]), limit)


if __name__ == "__main__":
    print(json.dumps(measure(float(sys.argv[1])), ensure_ascii=False))
