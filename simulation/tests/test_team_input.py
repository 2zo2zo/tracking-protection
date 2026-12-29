"""team_input: 팀 토픽을 simulation 채널로 바꾸는 계산과, 실제 브로커로 받아 보내는 것."""
import io
import json
import math
import os
import threading
import time
from collections import Counter

import pytest

import messages
from bus import Publisher, Subscriber
from config import DEFAULT_PATH, load_config
from detector.__main__ import to_message
from detector.ground import make_ground
from line_follow.core import LineFollowCore
from team_input.__main__ import CHANNELS, open_ports, run
from team_input.core import TeamInputCore
from team_input.topics import DETECTIONS, LANE_POSE, TOPICS, ULTRASONICS, WHEELS
from worker_tracker.wheel_odom import WheelOdom
from communication import MQ, broker, topics as team     # topics가 찾는 곳을 더한 뒤에 부른다
from communication.interface import send

SHIFT = 17000 + os.getpid() // 4 % 100 * 100        # 켜져 있는 프로그램이나 동시에 도는 다른 시험과 겹치지 않게
CAR = {"label": "car", "score": 0.8, "bbox": [700, 330, 780, 560]}
PERSON = {"label": "person", "score": 0.7, "bbox": [300.4, 100.0, 360.0, 400.6]}


def lane(t, camera="front", ok=True, y=0.1, psi_deg=2.0):
    return {"t": t, "camera": camera, "ok": ok, "y": y, "psi_deg": psi_deg}


def convert(core, topic, data, now=10.0, stamp=None):
    return core.convert(topic, {"timestamp": now if stamp is None else stamp, "data": data}, now)


@pytest.fixture(params=[True, False], ids=["virtual", "real"])
def virtual(request):
    return request.param


# ---------- 바꾸는 계산 ----------
def test_rear_box_is_moved_to_640x480(virtual):
    core = TeamInputCore(load_config(), virtual)
    (channel, msg), = convert(core, DETECTIONS, {"t": 9.9, "camera": "rear", "boxes": [CAR]})
    assert channel == "detections" and messages.validate("detections", msg) == []
    assert (msg["t"], msg["camera"]) == (9.9, "rear")
    assert [(o["cls"], o["conf"], o["bbox"]) for o in msg["objects"]] == [("car", 0.8, [350, 285, 390, 400])]


@pytest.mark.parametrize("camera, sent, box", [
    ("front", [300.4, 100.0, 360.0, 400.6], [300.4, 100.0, 360.0, 400.6]),
    ("rear", [600.8, 100.0, 720.0, 561.2], [300.4, 170.0, 360.0, 400.6])])
@pytest.mark.parametrize("cls", ["person", "car", "cone"])
def test_ground_is_same_as_detector(virtual, camera, sent, box, cls):
    cfg = load_config()
    want = to_message(camera, [(cls, 0.7, box)], make_ground(cfg, camera, 640, 480, virtual), 9.9)
    (_, msg), = convert(TeamInputCore(cfg, virtual), DETECTIONS,
                        {"t": 9.9, "camera": camera, "boxes": [{"label": cls, "score": 0.7, "bbox": sent}]})
    assert len(want["objects"]) == 1
    assert msg["objects"][0].pop("ground") == pytest.approx(want["objects"][0].pop("ground"))
    assert msg == want


def test_boxes_without_place_or_unused_class_are_left_out(virtual):
    """지평선 위에서 끝나는 박스와 쓰지 않는 종류만 빠지고 나머지는 남는다."""
    sky, kite = {**PERSON, "bbox": [300, 10, 340, 60]}, {**PERSON, "label": "kite"}
    (_, msg), = convert(TeamInputCore(load_config(), virtual), DETECTIONS,
                        {"t": 9.9, "camera": "front", "boxes": [sky, kite, PERSON]})
    assert [o["bbox"] for o in msg["objects"]] == [[300, 100, 360, 401]]


@pytest.mark.parametrize("camera", messages.CAMERAS)
def test_empty_list_is_passed(camera):
    out = convert(TeamInputCore(load_config(), True), DETECTIONS, {"t": 9.9, "camera": camera, "boxes": []})
    assert out == [("detections", {"t": 9.9, "camera": camera, "objects": []})]


def test_line_uses_line_follow(virtual):
    """계산은 line_follow와 같다. 전방에서 찾는 동안에는 후방에서 못 찾았다고 알리지 않는다."""
    cfg = load_config()
    core, line = TeamInputCore(cfg, virtual), LineFollowCore(cfg, virtual)
    for camera in messages.CAMERAS:
        want = line.line_state(camera, {"ok": True, "y": 0.1, "psi_deg": 2.0}, 9.9)
        assert convert(core, LANE_POSE, lane(9.9, camera)) == [("line_state", want)]
    lost = lane(10.0, "rear", False, None, None)
    assert convert(core, LANE_POSE, lost) == []
    lost["t"] = 11.0
    assert convert(core, LANE_POSE, lost, now=11.0) == [("line_state", line.line_state("rear", {"ok": False}, 11.0))]


def test_ultrasonic_uses_envelope_time():
    core = TeamInputCore(load_config(), True)
    assert convert(core, ULTRASONICS, {"side_f": 0.5, "side_d": 0.12}, stamp=9.8) == [
        ("ultrasonic", {"t": 9.8, "front": 0.5, "right": 0.12})]
    (_, msg), = convert(core, ULTRASONICS, {"side_f": None, "side_d": None}, stamp=9.9)
    assert (msg["front"], msg["right"]) == (None, None)


def test_odom_uses_wheel_odom_and_stops():
    cfg = load_config()
    core, odom = TeamInputCore(cfg, True), WheelOdom(cfg)
    assert core.odom_message(10.0) is None
    for t, wheels in ((10.0, (20, 20, 20, 20)), (10.2, (19, 21, 22, 18))):
        assert convert(core, WHEELS, dict(zip(("fl", "rl", "fr", "rr"), wheels), t=t), now=t) == []
        odom.set_wheels(wheels, t)
    assert core.odom_message(10.3) == odom.message(10.3) and core.odom_message(10.3)["x"] > cfg["START_X"]
    assert core.odom_message(10.2 + cfg["MSG_MAX_AGE"] + 0.01) is None


BAD = [
    (DETECTIONS, {"t": 9.9, "camera": "front"}),
    (DETECTIONS, {"t": 9.9, "camera": "left", "boxes": []}),
    (DETECTIONS, {"t": None, "camera": "front", "boxes": []}),
    (DETECTIONS, {"t": 9.9, "camera": None, "boxes": []}),
    (DETECTIONS, {"t": 9.9, "camera": "front", "boxes": None}),
    (DETECTIONS, {"t": 9.9, "camera": "front", "boxes": [{**CAR, "bbox": []}]}),
    (DETECTIONS, {"t": 9.9, "camera": "front", "boxes": [{**CAR, "bbox": None}]}),
    (DETECTIONS, {"t": 9.9, "camera": "front", "boxes": [{**CAR, "bbox": [0, 0, 0, 0]}]}),
    (DETECTIONS, {"t": 9.9, "camera": "front", "boxes": [{**CAR, "score": 1.5}]}),
    (LANE_POSE, lane(9.9, y=None)),
    (LANE_POSE, lane(9.9, ok=None)),
    (WHEELS, {"t": 9.9, "fl": 300, "rl": 0, "fr": 0, "rr": 0}),
    (WHEELS, {"t": 9.9, "fl": None, "rl": 0, "fr": 0, "rr": 0}),
    (ULTRASONICS, {"side_f": None, "side_d": -1}),
    (WHEELS, [1, 2]),
]


@pytest.mark.parametrize("topic, data", BAD)
def test_broken_values_are_refused(topic, data):
    with pytest.raises(ValueError):
        convert(TeamInputCore(load_config(), True), topic, data)


@pytest.mark.parametrize("t", [9.0, 1.7e9])
def test_wrong_clock_does_not_block_later_values(t):
    """오래된 시각이나 유닉스 시각은 버리고, 그 뒤에 온 바른 값은 그대로 받는다."""
    core = TeamInputCore(load_config(), True)
    for topic, data in ((LANE_POSE, lane(t)), (WHEELS, {"t": t, "fl": 9, "rl": 9, "fr": 9, "rr": 9}),
                        (DETECTIONS, {"t": t, "camera": "rear", "boxes": []})):
        with pytest.raises(ValueError, match="시각"):
            convert(core, topic, data)
    assert core.odom_message(10.0) is None
    convert(core, WHEELS, {"t": 10.0, "fl": 0, "rl": 0, "fr": 0, "rr": 0})
    assert core.odom_message(10.0) and convert(core, LANE_POSE, lane(10.0, "rear"))


HUGE = 10 ** 400        # JSON으로는 올 수 있지만 float로 바꿀 수 없는 정수
ODD = [
    (DETECTIONS, {"t": 9.9, "camera": "rear", "boxes": [{"cls": "car", "score": 0.8, "bbox": CAR["bbox"]}]}),     # 예전 이름
    (DETECTIONS, {"t": 9.9, "camera": "rear", "boxes": [{**CAR, "bbox": [HUGE] * 4}]}),
    (DETECTIONS, {"t": 9.9, "camera": "front", "boxes": [{**CAR, "bbox": [1e308, 1e308, 1.7e308, 1.7e308]}]}),
    (DETECTIONS, {"t": 9.9, "camera": "\ud800", "boxes": []}),
    (DETECTIONS, {"t": 9.9, "camera": "rear", "boxes": [], "\ud800": 1}),
    (LANE_POSE, lane(HUGE)),
    (LANE_POSE, lane(math.nan)),
    (WHEELS, {"t": 9.9, "fl": HUGE, "rl": 0, "fr": 0, "rr": 0}),
    (ULTRASONICS, {"side_f": None, "side_d": HUGE}),
    (ULTRASONICS, "글자"),
    (ULTRASONICS, None),
]


@pytest.mark.parametrize("topic, data", ODD)
def test_unexpected_values_never_become_messages(topic, data):
    """어떤 예외든 나야 한다. 틀린 값이 그대로 채널로 나가지 않는다."""
    with pytest.raises(Exception):
        convert(TeamInputCore(load_config(), True), topic, data)


def test_formats_come_from_team_file():
    assert set(TOPICS) <= set(team.FIELDS)
    assert set(team.FIELDS[DETECTIONS]["boxes"][0]) == set(CAR)


# ---------- 실제 브로커 ----------
@pytest.fixture
def cfg(monkeypatch):
    c = load_config()
    c["PORTS"] = {k: v + SHIFT for k, v in c["PORTS"].items()}
    for name, port in (("PUB_ADDR", 5570), ("SUB_ADDR", 5571)):
        for module in (MQ, broker):
            monkeypatch.setattr(module, name, f"tcp://127.0.0.1:{port + SHIFT}")
    return c


@pytest.fixture
def linked(cfg):
    """브로커와 team_input을 켜고 (main 역할의 MQ, simulation 쪽 Subscriber)를 준다."""
    stop, sub = threading.Event(), Subscriber(cfg, CHANNELS)
    broker.start()
    node = threading.Thread(target=run, args=(cfg, lambda: not stop.is_set(), True))
    node.start()
    mq = MQ.MQ()
    try:
        end = time.monotonic() + 10
        while not sub.poll(0.05):           # 연결될 때까지 기다린다
            assert node.is_alive() and time.monotonic() < end, "team_input이 값을 보내지 않습니다"
            send(mq, ULTRASONICS, side_f=None, side_d=None)
        time.sleep(0.2)
        sub.poll()
        yield mq, sub
    finally:
        stop.set()
        node.join(5)
        mq.close()
        sub.close()
        broker.stop()
    assert not node.is_alive()


def collect(sub, seconds):
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
        out += sub.poll(0.05)
    return out


def test_both_cameras_sent_together_arrive(linked):
    """쌓인 값도 하나씩 모두 전달한다. 깨진 메시지가 사이에 있어도 나머지는 온다."""
    mq, sub = linked
    times = []
    for i in range(5):
        times.append(t := time.monotonic())
        for camera, boxes in (("front", [PERSON]), ("rear", [CAR] if i else [])):
            assert send(mq, DETECTIONS, t=t, camera=camera, boxes=boxes)
        mq.pub.send_string(DETECTIONS + " {깨진 JSON")
        mq.pub.send_string(DETECTIONS + " " + json.dumps({"timestamp": t, "data": {"t": t, "camera": "rear"}}))
    got = [m for c, m in collect(sub, 0.5) if c == "detections"]
    assert [(m["t"], m["camera"], len(m["objects"])) for m in got] == [
        (t, camera, int(camera == "front" or i > 0)) for i, t in enumerate(times) for camera in messages.CAMERAS]


def test_unexpected_messages_do_not_stop_program(linked, capsys):
    """예상하지 못한 값이 잇달아 와도 꺼지지 않고 이유를 출력하며, 그 뒤의 바른 값은 받는다."""
    mq, sub = linked
    t = time.monotonic()
    for topic, data in BAD + ODD:
        if isinstance(data, dict) and data.get("t") == 9.9:
            data = {**data, "t": t}
        mq.pub.send_string(f"{topic} " + json.dumps({"timestamp": t, "data": data}))
    for text in ("", "[]", "1", "null", "{}", "[" * 100000, '{"timestamp": null, "data": {"side_f": 1, "side_d": 1}}'):
        for topic in TOPICS:
            mq.pub.send_string(f"{topic} {text}")
    mq.pub.send(DETECTIONS.encode() + b" \xff\xfe")
    send(mq, DETECTIONS, t=t, camera="rear", boxes=[CAR])
    assert [(c, m["t"], len(m["objects"])) for c, m in collect(sub, 0.7)] == [("detections", t, 1)]
    out = capsys.readouterr().out
    assert all(f"{topic}을(를) 버립니다" in out for topic in TOPICS) and "팀 통신을(를) 버립니다" in out


def test_reason_is_printed_on_any_terminal(cfg, monkeypatch):
    """터미널(윈도우의 cp949)이 표시할 수 없는 글자가 섞인 값이 와도 꺼지지 않는다."""
    raw = io.BytesIO()
    monkeypatch.setattr("sys.stdout", io.TextIOWrapper(raw, "cp949"))
    left = [(DETECTIONS, {"timestamp": 0, "data": {"t": 1, "camera": "\U0001f600 한글", "boxes": []}}), None]

    class Fake:
        sub = type("Sub", (), {"poll": lambda self, ms: 0})()

        def receive(self):
            return left.pop(0)

        def close(self):
            pass
    monkeypatch.setattr("team_input.__main__.MQ", lambda topics: Fake())
    run(cfg, lambda: bool(left), True)
    assert f"{DETECTIONS}을(를) 버립니다: camera: 잘못된 값 '? 한글'" in raw.getvalue().decode("cp949")


def test_all_channels_and_nothing_after_main_stops(cfg, linked):
    mq, sub = linked
    got, end = [], time.monotonic() + 1.0
    while time.monotonic() < end:
        t = time.monotonic()
        send(mq, DETECTIONS, t=t, camera="rear", boxes=[CAR])
        send(mq, LANE_POSE, **lane(t))
        send(mq, WHEELS, t=t, fl=20, rl=20, fr=20, rr=20)
        send(mq, ULTRASONICS, side_f=None, side_d=0.2)
        got += collect(sub, 0.05)
    assert all(messages.validate(c, m) == [] for c, m in got)
    count = Counter(c for c, _ in got)
    assert set(count) == set(CHANNELS) and count["odom"] == pytest.approx(30, abs=4)
    xs = [m["x"] for c, m in got if c == "odom"]
    assert xs == sorted(xs) and xs[-1] > xs[0]
    last = {c: m["t"] for c, m in collect(sub, cfg["MSG_MAX_AGE"] + 0.2)}
    assert all(t2 <= t + cfg["MSG_MAX_AGE"] for t2 in last.values())
    assert collect(sub, 0.7) == []


def test_busy_ports_are_named(cfg):
    used = [Publisher(cfg, "motor"), Publisher(cfg, "detector")]
    try:
        with pytest.raises(RuntimeError) as e:
            open_ports(cfg)
        assert f"motor({cfg['PORTS']['motor']})" in str(e.value) and "detector(" in str(e.value)
        assert "sensors(" not in str(e.value)
        Publisher(cfg, "sensors").close()       # 열었던 포트는 다시 닫혀 있다
    finally:
        for p in used:
            p.close()
