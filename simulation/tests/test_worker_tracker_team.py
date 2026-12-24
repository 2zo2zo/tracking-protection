"""worker_tracker가 팀 통신(communication)으로 보내는 내용. 실제 브로커와 팀의 recv로 받는다."""
import os
import threading
import time

import pytest

import messages
from fake import tracker_config
from tools.fake_publisher import make_items, publish
from worker_tracker import team
from worker_tracker.node import run
from communication import MQ, broker        # team이 찾는 곳을 더한 뒤에 부른다
from communication.interface import recv
from communication.topics import PREDICTION, TRACKING

SHIFT = 17000 + os.getpid() // 4 % 100 * 100        # 켜져 있는 프로그램이나 동시에 도는 다른 시험과 겹치지 않게


@pytest.fixture
def cfg(monkeypatch):
    c = tracker_config()
    c["PORTS"] = {k: v + SHIFT for k, v in c["PORTS"].items()}
    for name, port in (("PUB_ADDR", 5570), ("SUB_ADDR", 5571)):
        for module in (MQ, broker):
            monkeypatch.setattr(module, name, f"tcp://127.0.0.1:{port + SHIFT}")
    return c


def worker(id, x, y, vx, vy):
    return messages.make_worker(id, x, y, vx, vy, 0.3, "observe", True)


def test_contents():
    msg = messages.make_workers([worker(3, 0.6, -0.2, 0.1, 0.05), worker(7, 1.0, -0.4, 0, 0)], None, t=5.0,
                                cones=[messages.make_cone(1, 0.5, -0.3, True)])
    out = team.tracking(msg)
    assert out["t"] == 5.0 and out["cones"] == msg["cones"]
    assert [w["worker_id"] for w in out["workers"]] == [3, 7] and "id" not in out["workers"][0]
    assert {"x", "y", "vx", "vy", "dist_to_line", "zone", "visible"} < set(out["workers"][0])
    first, second = team.prediction(msg, 2.0)["workers"]
    assert first == {"worker_id": 3, "predicted_x": pytest.approx(0.8), "predicted_y": pytest.approx(-0.1)}
    assert (second["predicted_x"], second["predicted_y"]) == (1.0, -0.4)


def test_teammate_receives_every_worker(cfg):
    """브로커를 거쳐 recv로 받으면 두 토픽 모두 작업자가 다 들어 있고, 보내는 것이 멈추면 None이 된다."""
    broker.start()
    stop, mq, cache, got = threading.Event(), MQ.MQ([TRACKING, PREDICTION]), {}, []
    node = threading.Thread(target=run, args=(cfg, lambda: not stop.is_set()))
    sender = threading.Thread(target=publish, args=(cfg, make_items(cfg, "crossing")))
    try:
        node.start()
        node.join(0.5)          # 포트를 못 열면 바로 끝난다. 그때 sender를 켜면 연결을 끝없이 기다린다
        assert node.is_alive(), "worker_tracker가 켜지지 않았습니다"
        sender.start()
        while sender.is_alive():
            got.append((recv(mq, cache, TRACKING), recv(mq, cache, PREDICTION)))
            time.sleep(0.02)
        got = [(a, b) for a, b in got if a and b]
        assert got and max(len(a["workers"]) for a, _ in got) == 2
        pairs = [(a, b) for a, b in got if a["t"] == b["t"]]
        assert pairs and all([w["worker_id"] for w in a["workers"]] == [w["worker_id"] for w in b["workers"]]
                             for a, b in pairs)
        stop.set()
        node.join(5)
        time.sleep(0.4)
        assert recv(mq, cache, TRACKING) is None
    finally:
        stop.set()
        if sender.ident:        # 켠 적이 있으면
            sender.join()
        node.join(5)
        mq.close()
        broker.stop()
