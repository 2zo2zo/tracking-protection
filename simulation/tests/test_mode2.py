"""2모드 환경: 팀원의 follower와 behavior_manager를 받아들일 준비."""
import pytest

import messages as m
import tools.pi_run
from bus import Publisher
from config import load_config
from sim.core import Sim
from sim.world import World


def test_follower_starts_only_in_mode2(tmp_path, monkeypatch):
    cfg, find = load_config(), tools.pi_run.find_programs
    monkeypatch.setattr(tools.pi_run, "find_programs", lambda names: find(names, tmp_path))
    names = ["motor", "behavior_manager"]
    cfg["mode"] = "follow_worker"
    assert tools.pi_run.mode_programs(cfg, names) == ({}, ["motor", "behavior_manager", "follower"])
    (tmp_path / "follower").mkdir()
    (tmp_path / "follower" / "__main__.py").touch()
    assert tools.pi_run.mode_programs(cfg, names)[0] == {"follower": ["-m", "follower"]}
    cfg["mode"] = "guard_line"
    assert tools.pi_run.mode_programs(cfg, names)[0] == {}


def test_receives_follow_goal_from_follower():
    cfg = load_config()
    cfg["PORTS"] = {k: v + 5000 for k, v in cfg["PORTS"].items()}
    cfg["SIM"]["PARTS"].update(PORT=10560, BUZZER_SOUND=False)
    follower = Publisher(cfg, "follower", watch=True)
    sim = Sim(cfg, ("follower",))
    try:
        assert follower.wait_subscriber("follow_goal", 10)
        follower.send("follow_goal", m.make_follow_goal(5, "approach", [0.2, 0.1], 0.3))
        for _ in range(100):
            sim._receive()
            if sim.latest("goal"):
                break
            assert sim.sub.sock.poll(1000)
        assert sim.latest("goal") == pytest.approx(sim.world.to_track(0.2, 0.1))
        assert sim.mode_text() == "대상 5번 approach" and not sim.auto
    finally:
        sim.close()
        follower.close()


def test_line_is_visible_across_whole_lane_without_turning():
    """2모드는 회전 없이 2차로 안을 움직인다. 오른쪽 경계에서도 전방 카메라가 라인을 본다."""
    cfg = load_config()
    w = World(cfg)
    w.move_robot(0, -0.15, 0, (cfg["LANE_WIDTH"] - cfg["ROBOT_WIDTH"] - 2 * cfg["LINE_MARGIN"]) / 0.15)
    line = w.line_state("forward", 0)
    assert line["valid"] and line["angle"] == 0
    assert line["offset"] == pytest.approx(cfg["LANE_WIDTH"] - cfg["ROBOT_WIDTH"] - cfg["LINE_MARGIN"])
