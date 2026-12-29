"""가짜 main -> team_input -> worker_tracker -> 팀의 recv. 로봇에서 main의 값만으로 추적이 되는지 확인한다.

가짜 main은 DETECTIONS, LANE_POSE, WHEELS, ULTRASONICS를 실제 main과 같은 영상 크기와 단위로 보낸다.
"""
import math
import os
import random
import threading
import time

import pytest

from bus import Subscriber
from fake import CAMERA_HZ, SCENARIOS, WORKER_HEIGHT, detection, line, tracker_config, walk_then_stop
from team_input.__main__ import run as run_input
from team_input.core import TeamInputCore
from team_input.topics import DETECTIONS, LANE_POSE, ULTRASONICS, WHEELS
from worker_tracker.core import WorkerTrackerCore
from worker_tracker.node import run as run_tracker
from worker_tracker.team import lane_center
from communication import MQ, broker        # topics가 찾는 곳을 더한 뒤에 부른다
from communication.interface import recv, send
from communication.topics import WORKER_LINE_DISTANCE, WORKER_LINE_TIME, WORKER_POSITION, WORKER_VISIBLE

OUTPUTS = (WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE, WORKER_LINE_TIME)
SHIFT = 3000 + os.getpid() // 4 % 100 * 100        # 켜져 있는 프로그램이나 동시에 도는 다른 시험과 겹치지 않게
WHEELS_HZ, STOP = 20, (0, 0, 0, 0)
ROBOT = (0.3, -0.123)
# 앞에서 걸어와 로봇(x 0.9) 옆에 선다. fake의 "ultrasonic"은 실물 카메라의 화각(49.8도)에 한 번도 들어오지 않아 쓰지 않는다
TO_ROBOT, ARRIVED = walk_then_stop((2.0, -0.42), (0.9, -0.32), 0.3), 3.7
AHEAD, BACK, LEFT, RIGHT = (20,) * 4, (-20,) * 4, (-12, 12, 12, -12), (12, -12, -12, 12)      # fl, rl, fr, rr


# ---------- 가짜 main ----------
def main_box(camera, ground, cfg):
    """로봇 좌표 ground에 선 작업자의 main 영상 속 박스. 전방 640x480, 후방 1280x720. 안 보이면 None."""
    obj = detection(camera, ground, WORKER_HEIGHT, cfg)
    if obj is None or camera == "front":
        return obj and [float(v) for v in obj["bbox"]]
    x1, y1, x2, y2 = obj["bbox"]        # fake는 렌즈의 가운데가 240줄이고, 640 폭으로 줄인 main 영상은 180줄이다
    y1, y2 = (max(0.0, min(720.0, (v - 60) * 2)) for v in (y1, y2))
    return [x1 * 2.0, y1, x2 * 2.0, y2] if y2 > y1 else None


def seen_boxes(camera, spots, cfg):
    """앞사람에게 가운데가 가려진 사람을 뺀 박스들. 가까운 사람의 박스는 아래쪽이 더 낮다."""
    boxes = [b for b in (main_box(camera, spot, cfg) for spot in spots) if b]
    return [b for b in boxes if not any(o[3] > b[3] and o[0] < (b[0] + b[2]) / 2 < o[2] for o in boxes)]


def scene(cfg, paths, duration, start=ROBOT, wheels=lambda t: STOP, scale=1.0, right=lambda t: None, noise=0.0,
          latency=0.1, seed=0):
    """[(보내는 시각, 토픽, 값)]과 시각을 받아 실제 로봇 위치를 주는 함수.

    wheels = 시각을 받아 모터값을 주는 함수. scale = 실제 속도 / 속도표의 속도.
    """
    rng, out = random.Random(seed), []
    table = TeamInputCore(cfg, True).odom
    x, y, truth = *start, [start]
    for i in range(round(duration * WHEELS_HZ) + 1):
        t, w = i / WHEELS_HZ, wheels(i / WHEELS_HZ)
        out.append((t, WHEELS, {"t": t, **dict(zip(("fl", "rl", "fr", "rr"), w))}))
        out.append((t, ULTRASONICS, {"side_f": None, "side_d": right(t)}))
        fl, rl, fr, rr = w
        x += scale * table._speed("AHEAD", sum(w) / 4) / WHEELS_HZ
        y += scale * table._speed("SIDE", (-fl + rl + fr - rr) / 4) / WHEELS_HZ
        truth.append((x, y))

    def robot(t):
        i = min(int(t * WHEELS_HZ), len(truth) - 2)
        k = min(1.0, t * WHEELS_HZ - i)
        return tuple(a + k * (b - a) for a, b in zip(truth[i], truth[i + 1]))

    for i in range(round(duration * CAMERA_HZ)):
        for camera, shift, side in (("front", 0.0, 1), ("rear", 0.5, -1)):
            t = (i + shift) / CAMERA_HZ
            rx, ry = robot(t)
            spots = [(px - rx, py - ry) for px, py in (path(t) for path in paths)]
            boxes = [[v + rng.gauss(0, noise) for v in b] for b in seen_boxes(camera, spots, cfg)]
            size = (640, 480) if camera == "front" else (1280, 720)
            boxes = [[min(max(v, 0.0), float(size[k % 2])) for k, v in enumerate(b)] for b in boxes]
            out.append((t + latency, DETECTIONS, {"t": t, "camera": camera, "boxes": [
                {"label": "person", "score": 0.8, "bbox": b} for b in boxes]}))
            out.append((t + latency, LANE_POSE, {"t": t, "camera": camera, "ok": True, "psi_deg": 0.0,
                                                 "y": side * (ry - lane_center(cfg))}))
    return sorted(out, key=lambda e: e[0]), robot


# ---------- 계산만 이어서 (시계 없이) ----------
def link(cfg, items):
    """team_input과 worker_tracker의 계산을 잇는다. [workers 메시지]."""
    before, core, out = TeamInputCore(cfg, True), WorkerTrackerCore(cfg), []
    step, hz = 0, cfg["TEAM_INPUT"]["ODOM_HZ"]
    for now, topic, data in items:
        while step / hz <= now:
            odom = before.odom_message(step / hz)
            if odom:
                core.on_odom(odom, step / hz)
            if step % 2 == 0:
                out.append(core.update(step / hz))
            step += 1
        for channel, msg in before.convert(topic, {"timestamp": now, "data": data}, now):
            getattr(core, "on_" + channel)(msg, now)
    return [m for m in out if m]


def config(**changes):
    cfg = tracker_config(real_camera=True)
    return {**cfg, "START_X": ROBOT[0], **changes}


def ids(messages):
    return {w["id"] for m in messages for w in m["workers"]}


def flip(path):
    return lambda t: (path(t)[0], -path(t)[1])


STANDING = {"앞": (AHEAD, (1.6, -0.40)), "뒤": (BACK, (1.1, -0.30)), "왼쪽": (LEFT, (1.1, -0.35)), "오른쪽": (RIGHT, (1.1, -0.35))}


@pytest.mark.parametrize("lane", [1, 2])
@pytest.mark.parametrize("name", STANDING)
def test_standing_worker_has_no_speed_while_robot_moves(name, lane):
    """로봇만 1초 뒤부터 2초 동안 움직인다. 속도표가 맞으면 서 있는 작업자의 속도는 거의 0이다."""
    wheels, spot = STANDING[name]
    cfg, start, path = config(WORK_LANE=lane), ROBOT, line(spot, (0, 0))
    if lane == 1:       # 라인을 기준으로 좌우를 뒤집은 장면
        start, path = (ROBOT[0], -ROBOT[1]), flip(path)
        wheels = {LEFT: RIGHT, RIGHT: LEFT}.get(wheels, wheels)
    if name == "왼쪽":      # 라인을 넘지 않게 조금 떨어진 곳에서 출발한다
        cfg["LINE_MARGIN"], start = 0.35, (start[0], math.copysign(0.35 + cfg["ROBOT_WIDTH"] / 2, start[1]))
    items, robot = scene(cfg, [path], 4, start, lambda t: wheels if 1 <= t < 3 else STOP)
    assert math.dist(robot(4), start) > 0.25
    got = [m for m in link(cfg, items) if m["t"] > 1]
    assert ids(got) == {1} and all(len(m["workers"]) == 1 for m in got)
    speed = [math.hypot(m["workers"][0]["vx"], m["workers"][0]["vy"]) for m in got]
    assert max(speed) < 0.03
    assert all(w["time_to_line"] is None for m in got for w in m["workers"])


def test_worker_beside_robot_is_kept_only_with_ultrasonic():
    """로봇 옆에 선 사람은 두 카메라에 안 보인다. 우측 초음파가 있으면 계속 남고, 없으면 5초쯤 뒤에 사라진다."""
    cfg = config(START_X=0.9)
    left = []
    for right in (lambda t: 0.10 if t > ARRIVED else None, lambda t: None):
        items, _ = scene(cfg, [TO_ROBOT], 12, (0.9, -0.123), right=right)
        left.append(link(cfg, items)[-1]["workers"])
    assert [w["id"] for w in left[0]] == [1] and left[1] == []


# ---------- 실제 브로커 ----------
class Live:
    """브로커, team_input, worker_tracker를 켜고 가짜 main으로 값을 보내며 팀의 recv로 받는다."""

    def __init__(self, cfg):
        self.cfg, self.stop, self.cache = cfg, threading.Event(), {}
        broker.start()
        self.mq, self.sub = MQ.MQ(OUTPUTS), Subscriber(cfg, ("workers", "ultrasonic"))
        going = lambda: not self.stop.is_set()      # noqa: E731
        self.nodes = [threading.Thread(target=run_input, args=(cfg, going, True)),
                      threading.Thread(target=run_tracker, args=(cfg, going))]
        for node in self.nodes:
            node.start()
        end = time.monotonic() + 10
        while not self.sub.poll(0.05):      # 브로커와 team_input이 이어질 때까지
            assert all(n.is_alive() for n in self.nodes) and time.monotonic() < end, "연결되지 않았습니다"
            send(self.mq, ULTRASONICS, side_f=None, side_d=None)
        time.sleep(0.4)

    def play(self, items, skip=lambda topic, data, t: False):
        """장면을 실제 시간으로 보낸다. 받은 것을 [(장면의 시각, {번호: 네 토픽의 값} 또는 None)]으로 준다. None = recv가 None."""
        t0, i, got, self.speeds = time.monotonic(), 0, [], []
        while i < len(items):
            now = time.monotonic() - t0
            while i < len(items) and items[i][0] <= now:
                _, topic, data = items[i]
                if not skip(topic, data, items[i][0]):
                    assert send(self.mq, topic, **{**data, **({"t": data["t"] + t0} if "t" in data else {})})
                i += 1
            batch = [recv(self.mq, self.cache, topic) for topic in OUTPUTS]
            if None in batch:
                got.append((now, None))
            elif len({b["t"] for b in batch}) == 1 and (not got or got[-1][0] != batch[0]["t"] - t0):
                rows = {}
                for b in batch:
                    for w in b["workers"]:
                        rows.setdefault(w["id"], {}).update(w)
                got.append((batch[0]["t"] - t0, rows))
            self.speeds += [(m["t"] - t0, w) for c, m in self.sub.poll() if c == "workers" for w in m["workers"]]
            time.sleep(0.01)
        return got

    def close(self):
        self.stop.set()
        for node in self.nodes:
            node.join(5)
        self.mq.close()
        self.sub.close()
        broker.stop()


@pytest.fixture
def live(monkeypatch):
    for name, port in (("PUB_ADDR", 5570), ("SUB_ADDR", 5571)):
        for module in (MQ, broker):
            monkeypatch.setattr(module, name, f"tcp://127.0.0.1:{port + SHIFT}")
    made = []

    def make(**changes):
        cfg = config(**changes)
        cfg["PORTS"] = {k: v + SHIFT for k, v in cfg["PORTS"].items()}
        made.append(Live(cfg))
        return made[-1]
    yield make
    for x in made:
        x.close()


def rows_of(got):
    return [(t, i, w) for t, rows in got if rows for i, w in rows.items()]


def test_live_front_to_rear_keeps_id(live):
    """작업자가 로봇 옆 사각지대를 지나 전방에서 후방으로 가도 번호가 같고, 그동안 visible이 false다."""
    options = SCENARIOS["blind_zone"][1]
    x = live(START_X=0.9)
    rows = rows_of(x.play(scene(x.cfg, options["paths"], 5.5, (0.9, -0.123))[0]))
    assert {i for _, i, _ in rows} == {1}
    assert all(set(w) == {"id", "x", "y", "visible", "dist_to_line", "time_to_line"} for _, _, w in rows)
    changes = [w["visible"] for _, _, w in rows]
    assert [a for a, b in zip(changes, changes[1:] + [None]) if a != b] == [True, False, True]
    for t, _, w in rows:
        want = options["paths"][0](t)[0] - 0.9 - x.cfg["FRONT_CAM_X"]
        assert w["x"] == pytest.approx(want, abs=0.10)
        assert w["dist_to_line"] == pytest.approx(0.323, abs=0.05 if w["visible"] else 0.10)
    assert rows[0][2]["x"] > 0.5 and rows[-1][2]["x"] < -0.5


def test_live_hidden_behind_other_keeps_id(live):
    """서 있는 사람 뒤로 지나가는 동안 visible이 false이고, 다시 보이면 같은 번호다."""
    x = live()
    walker = line((1.6, -0.55), (0, 0.08))
    got = x.play(scene(x.cfg, [line((0.95, -0.2), (0, 0)), walker], 5.5)[0])
    rows = rows_of(got)
    assert {i for _, i, _ in rows} == {1, 2}
    back = next(i for _, i, w in rows if w["x"] > 0.9)
    seen = [w["visible"] for _, i, w in rows if i == back]
    assert [a for a, b in zip(seen, seen[1:] + [None]) if a != b] == [True, False, True]
    assert seen.count(False) > 10
    assert all(w["visible"] for _, i, w in rows if i != back)


def test_live_two_workers_crossing_keep_ids(live):
    options = SCENARIOS["crossing"][1]
    x = live()
    rows = rows_of(x.play(scene(x.cfg, options["paths"], 4)[0]))
    assert len({i for _, i, _ in rows}) == 2
    for i in {i for _, i, _ in rows}:       # 번호마다 끝까지 한 사람을 따라간다
        near = {min((0, 1), key=lambda k: abs(options["paths"][k](t)[1] + 0.30 - w["y"])) for t, j, w in rows if j == i}
        assert len(near) == 1


def test_live_standing_worker_while_robot_moves(live):
    x = live()
    items, _ = scene(x.cfg, [line((1.6, -0.40), (0, 0))], 4, wheels=lambda t: AHEAD if 1 <= t < 3 else STOP)
    rows = rows_of(x.play(items))
    assert {i for _, i, _ in rows} == {1}
    speed = [math.hypot(w["vx"], w["vy"]) for t, w in x.speeds if t > 1]
    assert len(speed) > 30 and max(speed) < 0.05


def test_live_ultrasonic_keeps_worker_beside(live):
    """멈춘 뒤 5초 넘게 카메라에 안 보여도 남는다."""
    x = live(START_X=0.9)
    got = x.play(scene(x.cfg, [TO_ROBOT], 8, (0.9, -0.123), right=lambda t: 0.10 if t > ARRIVED else None)[0])
    rows = rows_of(got)
    assert {i for _, i, _ in rows} == {1}
    assert all(rows for t, rows in got if t > 1)
    last = rows[-1][2]
    assert last["visible"] is False and abs(last["x"] + x.cfg["FRONT_CAM_X"]) < 0.10


def test_live_nothing_is_sent_when_an_input_stops(live):
    """한쪽 카메라나 모터값이 끊기면 옛 값을 계속 보내지 않고, 다시 오면 이어서 보낸다."""
    x = live()
    cuts = {"front": (1.0, 2.5), "rear": (3.5, 5.0), WHEELS: (6.0, 8.0)}

    def skip(topic, data, t):
        return any(a <= t < b and name in (topic, data.get("camera") if topic == DETECTIONS else None)
                   for name, (a, b) in cuts.items())
    got = x.play(scene(x.cfg, [line((1.2, -0.35), (0, 0))], 9)[0], skip)
    delays = {}
    for name, (a, b) in cuts.items():
        sent = [t for t, rows in got if rows is not None and a <= t < b]
        delays[name] = max(sent) - a
        assert any(rows for t, rows in got if b + 0.5 < t < b + 1.0), name      # 다시 오면 이어진다
    print("끊긴 뒤 마지막으로 보낸 때 (초):", {k: round(v, 2) for k, v in delays.items()})
    age = x.cfg["MSG_MAX_AGE"]
    assert delays["front"] < age + 0.15 and delays["rear"] < age + 0.15
    assert delays[WHEELS] < 2 * age + 0.15      # odom이 age 동안 이어지고, worker_tracker가 마지막 odom을 age 동안 더 쓴다
