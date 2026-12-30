"""시뮬레이터가 실제 ZeroMQ 채널로 주고받는지 확인한다."""
import json
import time

import pytest

import messages as m
from bus import Publisher, Subscriber
from config import load_config
from sim.core import Sim

DT = 1 / 30


@pytest.fixture
def cfg():
    c = load_config()
    c["PORTS"] = {k: v + 1000 for k, v in c["PORTS"].items()}   # 켜져 있는 sim과 겹치지 않게
    return c


@pytest.fixture
def sim(cfg):
    s = Sim(cfg)
    yield s
    s.close()


@pytest.fixture
def boss(cfg, sim):
    p = Publisher(cfg, "behavior_manager", watch=True)
    assert p.wait_subscriber("cmd", 10) and p.wait_subscriber("state", 10)
    yield p
    p.close()


def run(sim, seconds, each=lambda: None):
    for _ in range(round(seconds / DT)):
        each()
        sim.step(DT)
        time.sleep(DT)


def test_moves_with_cmd_and_stops_without_it(sim, boss):
    x0 = sim.world.x
    run(sim, 0.5, lambda: boss.send("cmd", m.make_cmd(-0.2, 0, 0)))
    assert x0 - sim.world.x == pytest.approx(0.1, abs=0.015)
    run(sim, 0.4)                       # 0.3초 제한이 지남
    x1 = sim.world.x
    run(sim, 0.2)
    assert sim.world.x == x1 and not sim.cmd_alive


def test_old_and_broken_cmd_ignored(sim, boss):
    x0 = sim.world.x

    def bad():
        boss.send("cmd", m.make_cmd(0.2, 0, 0, t=time.monotonic() - 1))
        boss.sock.send_string("cmd {깨진 JSON")
        boss.sock.send_string("cmd " + json.dumps({"t": time.monotonic(), "vx": 0.2}))
    run(sim, 0.2, bad)
    assert sim.world.x == x0


@pytest.mark.parametrize("clock, shift, passed", [
    (time.monotonic, 0.0, True), (time.monotonic, -1.0, False),
    (time.monotonic, 0.2, True), (time.monotonic, 5.0, False),      # 조금 앞선 것은 받고, 너무 앞선 것은 버린다
    (time.time, 0.0, False), (time.time, -10.0, False)])            # 유닉스 시각이 섞여도 최신으로 보지 않는다
def test_poll_drops_old_and_future_messages(cfg, boss, clock, shift, passed):
    sub = Subscriber(cfg, ("cmd",))
    try:
        time.sleep(0.3)
        boss.send("cmd", m.make_cmd(0.2, 0, 0, t=clock() + shift))
        assert bool(sub.poll(1.0)) == passed
    finally:
        sub.close()


def test_publishes_all_channels_at_design_rates(cfg, sim):
    sub = Subscriber(cfg, ("detections", "line_state", "ultrasonic", "odom"))
    time.sleep(0.3)
    run(sim, 0.3)                       # 첫 탐지는 DETECT_LATENCY만큼 늦으므로 자리 잡은 뒤부터 센다
    sub.poll(0.05)
    got = []
    run(sim, 1.0, lambda: got.extend(sub.poll()))
    got.extend(sub.poll(0.2))
    sub.close()
    n = {c: sum(ch == c for ch, _ in got) for c, _ in got}
    assert n["odom"] == pytest.approx(30, abs=1) and n["line_state"] == pytest.approx(30, abs=1)
    assert n["ultrasonic"] == pytest.approx(20, abs=1)
    for cam in ("front", "rear"):
        assert sum(ch == "detections" and d["camera"] == cam for ch, d in got) == pytest.approx(15, abs=1)


def test_detections_alternate_and_arrive_late(cfg, sim):
    """AI HAT+ 재현: 카메라를 번갈아 처리하고, 찍은 시각(t)보다 약 0.1초 늦게 도착한다."""
    sub = Subscriber(cfg, ["detections"])
    time.sleep(0.3)
    got = []
    run(sim, 1.0, lambda: got.extend(sub.poll_raw()))
    sub.close()
    cams = [r.data["camera"] for r in got]
    assert all(a != b for a, b in zip(cams, cams[1:]))
    ages = sorted(r.recv_t - r.data["t"] for r in got)
    assert ages[len(ages) // 2] == pytest.approx(0.1, abs=0.045)


def test_detector_speed_limit(cfg):
    cfg["SIM"]["DETECTIONS_HZ"], cfg["PI"]["DETECTOR_FPS"] = 30, 20
    s = Sim(cfg)
    assert sum(s._due("detections") for _ in range(30)) == 20
    s.close()


def test_state_direction_switches_line_camera(sim, boss):
    run(sim, 0.2, lambda: boss.send("state", m.make_state("patrol", "backward", 4)))
    assert sim.block_target() == 4
    assert sim.direction == "backward"


def test_port_conflict_is_explained(cfg, sim):
    with pytest.raises(RuntimeError, match="이미 켜져"):
        Sim(cfg)
