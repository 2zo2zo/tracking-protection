"""worker_tracker가 팀 통신(communication)으로 보내는 내용. 실제 브로커와 팀의 recv로 받는다."""
import math
import os
import threading
import time

import pytest

import messages
from fake import detection, tracker_config
from tools.fake_publisher import make_items, publish
from worker_tracker import team
from worker_tracker.core import WorkerTrackerCore
from worker_tracker.node import run
from communication import MQ, broker        # team이 찾는 곳을 더한 뒤에 부른다
from communication.interface import recv
from communication.topics import WORKERS, check

SHIFT = 17000 + os.getpid() // 4 % 100 * 100        # 켜져 있는 프로그램이나 동시에 도는 다른 시험과 겹치지 않게


@pytest.fixture
def cfg(monkeypatch):
    c = tracker_config()
    c["PORTS"] = {k: v + SHIFT for k, v in c["PORTS"].items()}
    for name, port in (("PUB_ADDR", 5570), ("SUB_ADDR", 5571)):
        for module in (MQ, broker):
            monkeypatch.setattr(module, name, f"tcp://127.0.0.1:{port + SHIFT}")
    return c


@pytest.mark.parametrize("yaw", [0.0, 0.3])
def test_contents(cfg, yaw):
    """x는 렌즈 아래에서 로봇 앞쪽, y는 차선 가운데(라인 가운데에서 0.30 m)에서 왼쪽. 로봇이 돌아가 있어도 y는 차선 기준이다."""
    (rx, ry), (x, y), core = (0.3, -0.123), (1.2, -0.2), WorkerTrackerCore(cfg)
    c, s = math.cos(yaw), math.sin(yaw)
    ground = c * (x - rx) + s * (y - ry), -s * (x - rx) + c * (y - ry)
    for i in range(30):
        t, camera = i / 30, ("front", "rear")[i % 2]
        core.on_odom(messages.make_odom(rx, ry, yaw, t=t), t)
        seen = [detection("front", ground, 0.294, cfg)] if camera == "front" else []
        core.on_detections(messages.make_detections(camera, seen, t=t), t)
    msg, center = core.update(t), team.lane_center(cfg)
    assert center == pytest.approx(-0.30)
    out = team.visible_workers(msg, core.tracks_at(t), center)
    assert check(WORKERS, {"workers": out}) == [] and [w["id"] for w in out] == [1]
    assert (out[0]["x"], out[0]["y"]) == pytest.approx((ground[0] - cfg["FRONT_CAM_X"], 0.10), abs=0.005)


def test_predicted_worker_is_not_sent():
    seen, hidden = (messages.make_worker(i, 0.6, -0.2, 0, 0, 0.3, "observe", v) for i, v in ((3, True), (7, False)))
    tracks = [{"id": 3, "y": -0.3}, {"id": 7, "y": -0.3}]
    out = team.visible_workers(messages.make_workers([seen, hidden], None, t=5.0), tracks, -0.3)
    assert [w["id"] for w in out] == [3]


def test_teammate_receives_every_worker(cfg):
    """브로커를 거쳐 recv로 받으면 보이는 작업자가 다 들어 있고, 보내는 것이 멈추면 None이 된다."""
    broker.start()
    stop, mq, cache, got = threading.Event(), MQ.MQ([WORKERS]), {}, []
    node = threading.Thread(target=run, args=(cfg, lambda: not stop.is_set()))
    sender = threading.Thread(target=publish, args=(cfg, make_items(cfg, "crossing")))
    try:
        node.start()
        node.join(0.5)          # 포트를 못 열면 바로 끝난다. 그때 sender를 켜면 연결을 끝없이 기다린다
        assert node.is_alive(), "worker_tracker가 켜지지 않았습니다"
        sender.start()
        while sender.is_alive():
            got.append(recv(mq, cache, WORKERS))
            time.sleep(0.02)
        got = [m["workers"] for m in got if m]
        assert got and max(map(len, got)) == 2
        assert {w["id"] for m in got for w in m} == {1, 2}
        ys = {i: [w["y"] for m in got for w in m if w["id"] == i] for i in (1, 2)}      # 라인에서 0.2 m, 0.4 m
        assert sorted(sum(y) / len(y) for y in ys.values()) == pytest.approx([-0.10, 0.10], abs=0.03)
        stop.set()
        node.join(5)
        time.sleep(0.4)
        assert recv(mq, cache, WORKERS) is None
    finally:
        stop.set()
        if sender.ident:        # 켠 적이 있으면
            sender.join()
        node.join(5)
        mq.close()
        broker.stop()
