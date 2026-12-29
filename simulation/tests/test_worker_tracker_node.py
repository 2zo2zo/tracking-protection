"""worker_tracker/node.py와 tools/fake_publisher.py를 실제 ZeroMQ로 연결한다."""
import os
import threading
import time

import pytest

import messages
from bus import Publisher, Subscriber
from fake import SCENARIOS, tracker_config
from tools.fake_publisher import make_items, publish
from worker_tracker.core import WorkerTrackerCore
from worker_tracker.node import dispatch, run


@pytest.fixture
def cfg():
    c = tracker_config()
    shift = 17000 + os.getpid() // 4 % 100 * 100        # 켜져 있는 프로그램이나 동시에 도는 다른 시험과 겹치지 않게
    c["PORTS"] = {k: v + shift for k, v in c["PORTS"].items()}
    return c


@pytest.fixture
def node(cfg):
    """node를 켜 두고 workers를 받는 Subscriber를 준다."""
    stop = threading.Event()
    sub = Subscriber(cfg, ("workers",))
    thread = threading.Thread(target=run, args=(cfg, lambda: not stop.is_set()))
    thread.start()
    thread.join(0.5)        # 포트를 못 열면 바로 끝난다. 그때 publish를 부르면 연결을 끝없이 기다린다
    assert thread.is_alive(), "worker_tracker가 켜지지 않았습니다"
    yield sub
    stop.set()
    thread.join(5)
    sub.close()
    assert not thread.is_alive()


def collect(sub, seconds, until=lambda: False):
    out, end = [], time.monotonic() + seconds
    while time.monotonic() < end and not until():
        out += [m for _, m in sub.poll(0.05)]
    return out


def test_approach_over_zeromq(cfg, node):
    sender = threading.Thread(target=publish, args=(cfg, make_items(cfg, "approach")))
    sender.start()
    out = collect(node, 15, until=lambda: not sender.is_alive())
    sender.join()
    assert all(messages.validate("workers", m) == [] for m in out)
    zones = [w["zone"] for m in out for w in m["workers"]]
    assert list(dict.fromkeys(zones)) == ["observe", "approach", "block"]
    assert sum(a != b for a, b in zip(zones, zones[1:])) == 2           # 되돌아가지 않는다
    rate = (len(out) - 1) / (out[-1]["t"] - out[0]["t"])
    assert rate == pytest.approx(15, rel=0.1)


def test_old_messages_are_dropped(cfg, node):
    """0.6초 지난 메시지만 오면 아무것도 보내지 않는다. 새 메시지가 오면 보낸다."""
    pubs = {p: Publisher(cfg, p, watch=True) for p in ("motor", "detector")}
    try:
        assert pubs["motor"].wait_subscriber("odom", 5) and pubs["detector"].wait_subscriber("detections", 5)

        def send(age):
            for _ in range(15):
                t = time.monotonic() - age
                pubs["motor"].send("odom", messages.make_odom(0.9, -0.123, 0.0, t=t))
                for camera in messages.CAMERAS:
                    pubs["detector"].send("detections", messages.make_detections(camera, [], t=t))
                time.sleep(0.03)
        send(0.6)
        assert collect(node, 0.3) == []
        send(0.0)
        assert collect(node, 0.3)
    finally:
        for pub in pubs.values():
            pub.close()


def test_malformed_message_is_not_passed(cfg):
    core = WorkerTrackerCore(cfg)
    bad = messages.make_odom(0.9, -0.123, 0.0, t=1.0)
    del bad["yaw"]
    assert dispatch(core, "odom", bad, 1.0) and not core.odom
    assert dispatch(core, "odom", messages.make_odom(0.9, -0.123, 0.0, t=1.0), 1.0) == [] and core.odom


@pytest.mark.parametrize("name", SCENARIOS)
def test_scenarios_make_valid_messages(cfg, name):
    items = make_items(cfg, name)
    assert {c for _, c, _ in items} == ({"line_state", "detections", "state"} if name.startswith("vehicle") else
                                        {"odom", "line_state", "ultrasonic", "detections"})
    assert all(messages.validate(c, m) == [] for _, c, m in items)
