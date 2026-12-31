"""tools/의 도구들."""
import argparse
import json
import time
from collections import Counter, defaultdict

import pygame
import pytest

import messages as m
from bus import Publisher, Subscriber
from config import load_config
from tools.common import channel_list
from tools.keyboard_cmd import keys_to_cmd
from tools.logger import Recorder
from tools.monitor import RED, Monitor
from tools.replay import load, open_ports, play


@pytest.mark.parametrize("keys, expected", [
    ([], (0, 0, 0)),
    ([pygame.K_RIGHT], (0.30, 0, 0)),
    ([pygame.K_LEFT], (-0.20, 0, 0)),
    ([pygame.K_RIGHT, pygame.K_LEFT], (0, 0, 0)),
    ([pygame.K_UP], (0, 0.15, 0)),
    ([pygame.K_DOWN], (0, -0.15, 0)),
    ([pygame.K_q], (0, 0, 0.5)),
    ([pygame.K_RIGHT, pygame.K_UP, pygame.K_e], (0.30, 0.15, -0.5)),
])
def test_keys_to_cmd(keys, expected):
    pressed = defaultdict(bool, {k: True for k in keys})
    assert keys_to_cmd(pressed, load_config()["KEYBOARD_CMD"]) == pytest.approx(expected)


def test_monitor_table():
    mon = Monitor(["odom", "ultrasonic", "detections"], stale=0.5, window=2.0)
    person = m.make_object("person", .8, [0, 0, 0, 0], [0.4, -0.1])
    for i in range(16):
        mon.add("detections", m.make_detections("front", [person]), i / 15)
        mon.add("ultrasonic", m.make_ultrasonic(None, 0.07), i / 15)
    row = {ln[:18].strip(): ln for ln in mon.render(1.1, 160, False)}
    assert "15.0" in row["detections front"] and "0.1" in row["detections front"]
    assert "cls=person" in row["detections front"] and "ground=[0.400, -0.100]" in row["detections front"]
    assert "front=null right=0.070" in row["ultrasonic"]
    assert "수신 없음" in row["odom"] and "수신 없음" in row["detections rear"]
    late = mon.render(1.6, 160, True)
    assert all(RED in ln for ln in late[1:]) and "끊김" in late[2] and "0.6" in late[2]


def test_monitor_warns_on_invalid():
    mon = Monitor(["cmd", "detections"], 0.5, 2.0)
    mon.add("cmd", {"t": 1, "vx": "빠름"}, 0)
    mon.add("cmd", None, 0.1)                       # JSON이 깨진 메시지
    mon.add("detections", {"t": 1, "camera": "side", "objects": []}, 0.1)
    text = "\n".join(mon.render(0.2, 200, False))
    assert "경고 cmd: 형식 오류 2건" in text and "경고 detections" in text


def test_channels_option():
    parse = channel_list(load_config())
    assert parse("workers, cmd") == ["workers", "cmd"]
    for wrong in ("wokers", ""):
        with pytest.raises(argparse.ArgumentTypeError, match="가능한 채널"):
            parse(wrong)


@pytest.fixture
def cfg():
    c = load_config()
    c["PORTS"] = {k: v + 2000 for k, v in c["PORTS"].items()}
    return c


def test_logger_keeps_original_and_frames(cfg, tmp_path):
    rec = Recorder(tmp_path, "a")
    sub = Subscriber(cfg, list(cfg["CHANNELS"]))
    cam, bm = Publisher(cfg, "camera", watch=True), Publisher(cfg, "behavior_manager", watch=True)
    assert cam.sock.poll(10000) and bm.wait_subscriber("cmd", 10)
    time.sleep(0.2)
    good = m.make_cmd(0.1, 0, 0)
    bm.send("cmd", good)
    bm.send("cmd", {"t": 1, "vx": None})
    bm.sock.send_string("cmd {깨진")
    cam.sock.send_multipart([b"frame_rear", json.dumps({"t": 5.0}).encode(), b"\xff\xd8jpeg"])
    end = time.monotonic() + 3
    while time.monotonic() < end and sum(rec.count.values()) + sum(rec.broken.values()) < 4:
        for r in sub.poll_raw(0.1):
            rec.add(r)
    for x in (rec, sub, cam, bm):
        x.close()
    rows = [json.loads(ln) for ln in rec.path.read_text(encoding="utf-8").splitlines()]
    assert all(list(d) == ["recv_t", "channel", "data"] for d in rows)
    assert [d["data"] for d in rows if d["channel"] == "cmd"] == [good, {"t": 1, "vx": None}]
    frame = next(d for d in rows if d["channel"] == "frame_rear")
    assert [f.name for f in rec.frame_dir.iterdir()] == [f"frame_rear_{frame['recv_t']:.6f}.jpg"]
    s = rec.summary(1)
    assert "형식 오류 1개" in s and "저장하지 못함" in s


def write_log(path, n=11, gap=0.05):
    rows = [{"recv_t": 1000 + i * gap, "channel": "odom", "data": m.make_odom(i, 0, 0, t=1000 + i * gap - 0.01)}
            for i in range(n)]
    path.write_text("\n".join(map(json.dumps, rows)) + '\n{"recv_t": 10', encoding="utf-8")


@pytest.mark.parametrize("speed", [1.0, 2.0])
def test_replay_timing_and_t(cfg, tmp_path, speed):
    write_log(tmp_path / "a.jsonl")
    items, bad = load(tmp_path / "a.jsonl", ["odom"])
    assert len(items) == 11 and bad == 1            # 잘린 마지막 줄은 건너뜀
    sub = Subscriber(cfg, ["odom"])
    pubs = open_ports(cfg, ["motor"])
    time.sleep(2.5)
    sent, began = Counter(), time.monotonic()
    play(items, pubs, cfg["CHANNELS"], speed, sent)
    time.sleep(0.2)
    got = sub.poll_raw()
    sub.close()
    pubs["motor"].close()
    assert [r.data["x"] for r in got] == list(range(11)) and sent["odom"] == 11
    ts = [r.data["t"] for r in got]
    assert ts[-1] - ts[0] == pytest.approx(0.5 / speed, abs=1e-5)
    assert ts[0] == pytest.approx(began - 0.01 / speed, abs=0.05)     # 현재 시각으로 옮겨짐


def test_replay_reports_every_busy_port(cfg):
    used = [Publisher(cfg, "motor"), Publisher(cfg, "sensors")]
    with pytest.raises(RuntimeError) as e:
        open_ports(cfg, ["detector", "motor", "sensors"])
    assert f"motor({cfg['PORTS']['motor']})" in str(e.value) and "sensors(" in str(e.value)
    Publisher(cfg, "detector").close()              # 열었던 포트는 다시 닫혀 있다
    for p in used:
        p.close()
