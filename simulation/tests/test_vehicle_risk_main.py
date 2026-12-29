"""main -> team_input -> vehicle_risk -> 팀 토픽 VEHICLE_RISK. 가짜 main이 DETECTIONS와 LANE_POSE를 보낸다.

실제 브로커를 켜고, 같은 장면을 detections와 line_state로 직접 받는 vehicle_risk를 하나 더 켜서 비교한다.
"""
import math
import os
import threading
import time

import pytest

import messages
import vehicle_risk.node as node
from bus import Publisher, Subscriber
from detector.__main__ import to_message
from detector.ground import make_ground
from fake import IMAGE_H, IMAGE_W, VEHICLE_LENGTH, VEHICLE_WIDTH, WORKER_HEIGHT, car_detection, detection, vehicle_config
from team_input.__main__ import run as run_team_input
from team_input.topics import DETECTIONS, LANE_POSE
from communication import MQ, broker        # topics가 찾는 곳을 더한 뒤에 부른다
from communication.interface import recv, send
from communication.topics import VEHICLE_RISK

SHIFT = 41000 + os.getpid() // 4 % 80 * 100         # 켜져 있는 프로그램이나 동시에 도는 다른 시험과 겹치지 않게
DIRECT = 50             # 직접 받는 쪽의 포트는 여기서 이만큼 더 옮긴다
FPS, SPEED = 15, 0.3
ROBOT_Y, LANE1 = 0.123, 0.29        # 라인에서 로봇 중심까지, 라인에서 옆 차로 가운데까지 (vehicle_approach와 같다)
FRONT = [("car", 0.9, [250, 200, 420, 330]), ("person", 0.8, [100, 150, 160, 400])]


@pytest.fixture(params=[2, 1], ids=["work2", "work1"])
def cfg(monkeypatch, request):
    c = {**vehicle_config(CAR_LENGTH=VEHICLE_LENGTH, CAR_WIDTH=VEHICLE_WIDTH), "WORK_LANE": request.param}
    c["PORTS"] = {k: v + SHIFT for k, v in c["PORTS"].items()}
    for name, port in (("PUB_ADDR", 5570), ("SUB_ADDR", 5571)):
        for module in (MQ, broker):
            monkeypatch.setattr(module, name, f"tcp://127.0.0.1:{port + SHIFT}")
    return c


def side(cfg):
    """옆 차로가 있는 쪽. 로봇 왼쪽이면 1, 오른쪽이면 -1."""
    return 1 if cfg["WORK_LANE"] == 2 else -1


# ---------- 장면 ----------
def rear_box(obj):
    """fake의 박스를 camera가 보내는 640x480 형식으로 옮긴다: 위 120줄이 검고 렌즈의 가운데가 60줄 내려온다."""
    if obj is None:
        return []
    x1, y1, x2, y2 = (round(v) for v in obj["bbox"])
    y1, y2 = max(IMAGE_H // 4, y1 + IMAGE_H // 8), min(IMAGE_H, y2 + IMAGE_H // 8)
    return [(obj["cls"], obj["conf"], [x1, y1, x2, y2])]


def car(cfg, gap, y):
    """로봇 뒤 끝에서 gap만큼 뒤, 로봇 좌표 y에 앞면이 있는 차."""
    return rear_box(car_detection((-gap - cfg["ROBOT_LENGTH"] / 2, y), cfg))


def beside(cfg):
    return side(cfg) * (LANE1 + ROBOT_Y)


def main_pixels(box):
    """640x480 형식 -> main의 후방 영상 1280x720"""
    x1, y1, x2, y2 = box
    return [x1 * 2, (y1 - 120) * 2, x2 * 2, (y2 - 120) * 2]


def approach(cfg, seconds):
    """옆 차로로 차가 다가와 지나간다. 프레임마다의 후방 박스. 처음 TTC는 4초다."""
    return [car(cfg, 1.2 - SPEED * i / FPS, beside(cfg)) for i in range(round(seconds * FPS))]


# ---------- 가짜 main ----------
class Quiet:
    """팀 통신으로 보내지 않는 TeamSender. 직접 받는 쪽의 경고가 팀 토픽에 섞이지 않게 한다."""

    def send(self, msg):
        pass

    def close(self):
        pass


class Rig:
    """브로커, team_input, vehicle_risk 두 개와 가짜 main."""

    def __init__(self, cfg):
        self.cfg, self.latency = cfg, cfg["PI"]["DETECT_LATENCY"]
        self.ground = make_ground(cfg, "rear", IMAGE_W, IMAGE_H, True)
        direct = {**cfg, "PORTS": {k: v + DIRECT for k, v in cfg["PORTS"].items()}}
        self.stop = threading.Event()
        going = lambda: not self.stop.is_set()      # noqa: E731
        broker.start()
        self.threads = [threading.Thread(target=run_team_input, args=(cfg, going, True)),
                        threading.Thread(target=node.run, args=(cfg, going)),
                        threading.Thread(target=node.run, args=(direct, going), name="direct")]
        self.mq, self.cache = MQ.MQ([VEHICLE_RISK]), {}
        self.pubs = {c: Publisher(direct, direct["CHANNELS"][c]) for c in ("detections", "line_state")}
        self.subs = {"team": Subscriber(cfg, ("vehicle_risk",)), "direct": Subscriber(direct, ("vehicle_risk",))}
        for thread in self.threads:
            thread.start()
        end = time.monotonic() + 10
        ready = set()
        while ready != {"team", "direct", "recv"}:      # 모두 연결될 때까지 빈 화면을 보낸다
            assert time.monotonic() < end and all(t.is_alive() for t in self.threads), f"연결된 것: {ready}"
            self.shoot([], time.monotonic() - self.latency, True)
            time.sleep(1 / FPS)
            ready |= {k for k, sub in self.subs.items() if sub.poll()}
            ready |= {"recv"} if recv(self.mq, self.cache, VEHICLE_RISK) else set()

    def shoot(self, boxes, t, front):
        """시각 t에 찍은 프레임 하나를 main처럼, 그리고 detector와 line_follow처럼 보낸다."""
        # coordinate.py의 y: 차로 가운데에서 카메라가 보는 쪽의 왼쪽으로 떨어진 거리
        y = side(self.cfg) * (self.cfg["LANE_WIDTH"] / 2 + self.cfg["LINE_WIDTH"] - ROBOT_Y)
        cameras = [("rear", -y, [(c, s, main_pixels(b)) for c, s, b in boxes])]
        if front:
            cameras.insert(0, ("front", y, FRONT))
        for camera, robot_y, seen in cameras:
            assert send(self.mq, DETECTIONS, t=t, camera=camera,
                        boxes=[{"label": c, "score": s, "bbox": b} for c, s, b in seen])
            assert send(self.mq, LANE_POSE, t=t, camera=camera, ok=True, y=robot_y, psi_deg=0.0)
        half = self.cfg["ROBOT_WIDTH"] / 2
        self.pubs["line_state"].send("line_state", messages.make_line_state(
            True, "rear", side(self.cfg) * ROBOT_Y - half, 0.0, t=t))
        self.pubs["detections"].send("detections", to_message("rear", boxes, self.ground, t))

    def play(self, frames, front=True):
        """프레임을 실제 시간에 맞춰 보낸다. {받은 곳: [(장면의 시각, 단계 또는 None)]}"""
        out, start = {"team": [], "direct": [], "recv": []}, time.monotonic() + 0.05
        for sub in self.subs.values():
            sub.poll()
        for i, boxes in enumerate(frames):
            while (left := start + i / FPS + self.latency - time.monotonic()) > 0:
                self.collect(out, start)
                time.sleep(min(0.01, left))
            self.shoot(boxes, start + i / FPS, front)
        self.collect(out, start)
        return out

    def collect(self, out, start):
        for name, sub in self.subs.items():
            out[name] += [(m["t"] - start, m["level"]) for _, m in sub.poll()]
        m = recv(self.mq, self.cache, VEHICLE_RISK)
        out["recv"].append((time.monotonic() - start, m and m["level"]))

    def close(self):
        self.stop.set()
        for thread in self.threads:
            thread.join(5)
        for sock in (self.mq, *self.pubs.values(), *self.subs.values()):
            sock.close()
        broker.stop()


@pytest.fixture
def rig(cfg, monkeypatch):
    real = node.TeamSender
    monkeypatch.setattr(node, "TeamSender", lambda: Quiet() if threading.current_thread().name == "direct" else real())
    r = Rig(cfg)
    yield r
    r.close()
    assert not any(t.is_alive() for t in r.threads)


def changes(out):
    """[(단계, 시작된 시각)]"""
    return [(level, t) for i, (t, level) in enumerate(out) if i == 0 or level != out[i - 1][1]]


# ---------- 시험 ----------
def test_scene_is_same_place_after_conversion(cfg):
    """장면이 맞는지: 640x480 형식으로 옮긴 박스가 fake가 말한 바닥 위치와 같은 곳을 가리킨다."""
    ground = make_ground(cfg, "rear", IMAGE_W, IMAGE_H, True)
    for gap in (1.2, 0.8, 0.5, 0.3, 0.1):
        obj = car_detection((-gap - cfg["ROBOT_LENGTH"] / 2, beside(cfg)), cfg)
        (_, _, (x1, _, x2, y2)), = rear_box(obj)
        assert y2 < IMAGE_H and math.dist(ground.locate((x1 + x2) / 2, y2), obj["ground"]) < 0.001


@pytest.mark.parametrize("front", [True, False], ids=["with_front", "rear_only"])
def test_levels_through_team_input(rig, front):
    """팀 토픽의 단계가 0, 1, 2, 3으로 오르고 지나가면 0이 된다. 바뀌는 시점은 직접 넣었을 때와 거의 같다."""
    frames = approach(rig.cfg, 6.0)
    rig.play([[]] * 8, front)       # 느린 PC에서 장면을 만드는 사이에 끊긴 값을 되살린다
    out = rig.play(frames, front)
    got = {name: changes(v) for name, v in out.items()}
    for name, v in got.items():
        print(name, [(level, round(t, 2)) for level, t in v])
        assert [level for level, _ in v] == [0, 1, 2, 3, 0], name
        assert [t for _, t in v[1:4]] == pytest.approx([1, 2, 3], abs=0.35), name
    for (_, a), (_, b), (_, c) in zip(got["team"][1:], got["direct"][1:], got["recv"][1:]):
        assert a == pytest.approx(b, abs=0.15) and c == pytest.approx(b, abs=0.2)


def test_work_lane_and_people_are_ignored(rig):
    """작업 차로 안의 차와 사람, 옆 차로로 다가오는 사람은 경고하지 않는다."""
    frames, y = [], side(rig.cfg) * (ROBOT_Y - LANE1)       # 작업 차로 가운데
    for i in range(round(3.6 * FPS)):
        gap = 1.2 - SPEED * i / FPS
        x = -gap - rig.cfg["ROBOT_LENGTH"] / 2
        frames.append(car(rig.cfg, gap, y))
        for side_y in (y, beside(rig.cfg)):
            frames[-1] += rear_box(detection("rear", (x, side_y), WORKER_HEIGHT, rig.cfg))
    assert {cls for boxes in frames for cls, _, _ in boxes} == {"car", "person"}
    out = rig.play(frames)
    assert {level for v in out.values() for _, level in v} == {0}


def test_none_after_main_stops(rig):
    """경고 중에 main이 멈추면 0단계가 되지 않고 recv가 None이 된다. main이 다시 보내면 다시 온다."""
    frames = approach(rig.cfg, 2.5)
    assert rig.play(frames)["recv"][-1][1] == 2
    stopped, seen = time.monotonic(), []
    while time.monotonic() < stopped + 1.5:
        m = recv(rig.mq, rig.cache, VEHICLE_RISK)
        seen.append((time.monotonic() - stopped, m and m["level"]))
        time.sleep(0.01)
    print("main이 멈춘 뒤", [(level, round(t, 2)) for level, t in changes(seen)])
    none = next(t for t, level in seen if level is None)
    assert all(level is None for t, level in seen if t >= none) and all(level for t, level in seen if t < none)
    assert none < rig.cfg["MSG_MAX_AGE"] + 0.3 + 0.15       # 후방 탐지의 유효시간 + recv의 유효시간
    assert rig.play([[]] * FPS)["recv"][-1][1] == 0
