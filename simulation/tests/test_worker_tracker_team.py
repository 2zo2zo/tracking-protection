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
from communication.topics import (WORKER_LINE_DISTANCE, WORKER_LINE_TIME, WORKER_POSITION, WORKER_VISIBLE,
                                  WORKERS, check)

TOPICS = (WORKER_POSITION, WORKER_VISIBLE, WORKER_LINE_DISTANCE, WORKER_LINE_TIME)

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
    topics = team.worker_topics(msg, core.tracks_at(t), center)
    assert all(check(topic, {"t": t, "workers": rows}) == [] for topic, rows in topics.items())
    assert all([w["id"] for w in rows] == [1] for rows in topics.values())
    out = topics[WORKER_POSITION]
    assert (out[0]["x"], out[0]["y"]) == pytest.approx((ground[0] - cfg["FRONT_CAM_X"], 0.10), abs=0.005)


def test_each_topic_has_one_kind_of_value():
    """가려진 작업자도 들어가고, 토픽마다 id와 제 값만 담는다. 도달 시간은 0과 None을 구별한다."""
    rows = ((3, True, 0.3, None), (7, False, 0.2, 2.5), (9, True, 0.01, 0.0))
    workers = [messages.make_worker(i, 0.6, -0.2, 0, 0, d, "observe", v, time_to_line=s) for i, v, d, s in rows]
    tracks = [{"id": i, "y": -d} for i, _, d, _ in rows]
    out = team.worker_topics(messages.make_workers(workers, None, t=5.0), tracks, -0.3)
    assert out == {
        WORKER_POSITION: [{"id": i, "x": 0.6, "y": pytest.approx(0.3 - d)} for i, _, d, _ in rows],
        WORKER_VISIBLE: [{"id": i, "visible": v} for i, v, _, _ in rows],
        WORKER_LINE_DISTANCE: [{"id": i, "dist_to_line": d} for i, _, d, _ in rows],
        WORKER_LINE_TIME: [{"id": i, "time_to_line": s} for i, _, _, s in rows]}
    assert all(check(topic, {"t": 5.0, "workers": w}) == [] for topic, w in out.items())


def receive(cfg, scenario):
    """시나리오를 켜고 팀의 recv로 받은 {토픽: {t: {id: 값}}}. 보내는 것이 멈추면 None이 되는지도 본다."""
    broker.start()
    stop, mq, cache, got = threading.Event(), MQ.MQ((WORKERS, *TOPICS)), {}, {topic: {} for topic in TOPICS}
    node = threading.Thread(target=run, args=(cfg, lambda: not stop.is_set()))
    sender = threading.Thread(target=publish, args=(cfg, make_items(cfg, scenario)))
    try:
        node.start()
        node.join(0.5)          # 포트를 못 열면 바로 끝난다. 그때 sender를 켜면 연결을 끝없이 기다린다
        assert node.is_alive(), "worker_tracker가 켜지지 않았습니다"
        sender.start()
        while sender.is_alive():
            for topic in TOPICS:
                if data := recv(mq, cache, topic):
                    got[topic][data["t"]] = {w["id"]: w for w in data["workers"]}
            time.sleep(0.02)
        stop.set()
        node.join(5)
        time.sleep(0.4)
        assert all(recv(mq, cache, topic) is None for topic in TOPICS)
        assert WORKERS not in cache         # coordinate.py가 보내는 토픽에는 섞지 않는다
        return got
    finally:
        stop.set()
        if sender.ident:        # 켠 적이 있으면
            sender.join()
        node.join(5)
        mq.close()
        broker.stop()


def test_teammate_receives_every_worker(cfg):
    got = receive(cfg, "crossing")
    rows = [w for m in got[WORKER_POSITION].values() for w in m.values()]
    assert {w["id"] for w in rows} == {1, 2}
    ys = [[w["y"] for w in rows if w["id"] == i] for i in (1, 2)]       # 라인에서 0.2 m, 0.4 m
    assert sorted(sum(y) / len(y) for y in ys) == pytest.approx([-0.10, 0.10], abs=0.03)


def test_topics_match_by_time_and_id(cfg):
    """걸어와 로봇 옆에 가려지는 사람. t와 id로 네 토픽을 합칠 수 있고, 가려져도 계속 온다."""
    got = receive(cfg, "ultrasonic")
    times = set.intersection(*(set(got[topic]) for topic in TOPICS))
    assert len(times) > 0.8 * len(got[WORKER_POSITION])
    both = [[got[topic][t] for topic in TOPICS] for t in times]
    assert all(set(m) == set(ids[0]) for ids in both for m in ids)
    seen = {w["visible"] for _, visible, _, _ in both for w in visible.values()}
    left = [w["time_to_line"] for *_, times_left in both for w in times_left.values()]
    assert seen == {True, False} and None in left and any(v for v in left)
    for position, _, distance, _ in both:
        for i, w in position.items():       # 2차로 가운데는 라인에서 0.30 m
            assert distance[i]["dist_to_line"] == pytest.approx(0.30 - w["y"], abs=1e-6)
