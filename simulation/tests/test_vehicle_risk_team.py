"""vehicle_risk가 팀 통신(communication)으로 보내는 경고. 실제 브로커와 팀의 recv로 받는다."""
import os
import threading
import time

import pytest

from config import load_config
from tools.fake_publisher import make_items, publish
from vehicle_risk.node import INPUTS, run
from communication import MQ, broker        # vehicle_risk.team이 찾는 곳을 더한 뒤에 부른다
from communication.interface import recv
from communication.topics import VEHICLE_RISK

SHIFT = 30000 + os.getpid() // 4 % 100 * 100        # 켜져 있는 프로그램이나 동시에 도는 다른 시험과 겹치지 않게


@pytest.fixture
def cfg(monkeypatch):
    c = load_config()
    c["PORTS"] = {k: v + SHIFT for k, v in c["PORTS"].items()}
    for name, port in (("PUB_ADDR", 5570), ("SUB_ADDR", 5571)):
        for module in (MQ, broker):
            monkeypatch.setattr(module, name, f"tcp://127.0.0.1:{port + SHIFT}")
    return c


def play(cfg, each):
    """차가 다가오는 가짜 입력을 주면서 vehicle_risk를 돌리고, 그동안 each()를 되풀이한다."""
    # 받는 쪽이 모두 연결되기를 기다리므로 alarm만 받는 state는 뺀다
    items = [item for item in make_items(cfg, "vehicle_approach") if item[1] in INPUTS]
    stop = threading.Event()
    node = threading.Thread(target=run, args=(cfg, lambda: not stop.is_set()))
    sender = threading.Thread(target=publish, args=(cfg, items), daemon=True)
    try:
        node.start()
        sender.start()
        while sender.is_alive():
            each()
            time.sleep(0.02)
        assert node.is_alive()
    finally:
        stop.set()
        node.join(5)
        sender.join(5)


def test_teammate_receives_warning(cfg):
    """브로커를 거쳐 recv로 받으면 단계가 3까지 오르고, vehicle_risk가 꺼지면 None이 된다."""
    broker.start()
    mq, cache, got = MQ.MQ([VEHICLE_RISK]), {}, []
    try:
        play(cfg, lambda: got.append(recv(mq, cache, VEHICLE_RISK)))
        got = [m for m in got if m]
        assert got and all(set(m) == {"t", "level", "ttc", "distance", "track_id"} for m in got)
        assert max(m["level"] for m in got) == 3
        assert all(m["ttc"] is not None and m["distance"] is not None for m in got if m["level"])
        time.sleep(0.4)
        assert recv(mq, cache, VEHICLE_RISK) is None
    finally:
        mq.close()
        broker.stop()


def test_runs_without_broker(cfg):
    """브로커가 꺼져 있어도 vehicle_risk는 멈추지 않는다."""
    play(cfg, lambda: None)
