"""messages.py와 config.yaml이 설계서와 같은지 확인한다."""
import json
import re
import time
from pathlib import Path

import pytest

import messages as m
from config import load_config

DESIGN = (Path(__file__).parent.parent / "docs" / "design.md").read_text(encoding="utf-8")
EXAMPLES = [json.loads(b) for b in re.findall(r"```json\n(.*?)```", DESIGN, re.S)]


def shape(v):
    """값은 빼고 키 구조만 남긴다."""
    if isinstance(v, dict):
        return {k: shape(x) for k, x in v.items()}
    if isinstance(v, list) and v and isinstance(v[0], dict):
        return [shape(v[0])]
    return None


MADE = {
    "detections": m.make_detections("rear", [m.make_object("car", .8, [0, 0, 1, 1], [-1, .3])]),
    "line_state": m.make_line_state(True, "front", .04, 0),
    "workers": m.make_workers([m.make_worker(3, .4, -.2, 0, .1, .3, "approach", True)], 3),
    "vehicle_risk": m.make_vehicle_risk(2, 1.6, .48, 7),
    "ultrasonic": m.make_ultrasonic(.85, None),
    "odom": m.make_odom(.7, -.12, 0),
    "state": m.make_state("intercept", "forward", 3),
    "cmd": m.make_cmd(.2, 0, 0),
    "follow_goal": m.make_follow_goal(5, "nearest", [.05, .12], .34),
}


def test_design_has_every_example():
    assert len(EXAMPLES) == len(MADE)


@pytest.mark.parametrize("name", MADE)
def test_keys_match_design(name):
    assert shape(MADE[name]) in [shape(e) for e in EXAMPLES]
    assert 0 < MADE[name]["t"] <= time.monotonic()      # 유닉스 시각이면 훨씬 크다


def test_ports_and_senders_match_design():
    cfg = load_config()
    ports = cfg["PORTS"]
    rows = re.findall(r"^\| ([a-z_, ]+) \| ([a-z_]+) \((\d+)\) \|", DESIGN, re.M)
    table = {c: (prog, int(port)) for chs, prog, port in rows for c in chs.split(", ")}
    table["follow_goal"] = ("follower", 5558)
    assert {c: (p, ports[p]) for c, p in cfg["CHANNELS"].items()} == table


def test_level_zero_clears_other_values():
    msg = m.make_vehicle_risk(0, 5.0, 1.0, 2)
    assert (msg["ttc"], msg["distance"], msg["track_id"]) == (None, None, None)


def test_wrong_values_rejected():
    with pytest.raises(ValueError):
        m.make_object("dog", .9, [0, 0, 1, 1], [0, 0])
    with pytest.raises(ValueError):
        m.make_state("run", "forward")


@pytest.mark.parametrize("name", MADE)
def test_validate_accepts_made_and_design_messages(name):
    assert m.validate(name, MADE[name]) == []
    example = next(e for e in EXAMPLES if shape(e) == shape(MADE[name])
                   or (name == "detections" and "objects" in e))
    assert m.validate(name, example) == []


@pytest.mark.parametrize("name, change, word", [
    ("cmd", {"vx": "0.2"}, "vx"), ("cmd", {"vx": float("nan")}, "vx"), ("cmd", {"vx": True}, "vx"),
    ("cmd", {"speed": 1}, "speed"), ("state", {"mode": "run"}, "mode"),
    ("vehicle_risk", {"level": 0}, "level"), ("vehicle_risk", {"ttc": None}, "level"),
    ("vehicle_risk", {"level": True}, "level"), ("line_state", {"offset": None}, "offset"),
    ("workers", {"workers": [{"id": 1}]}, "workers[0].zone"), ("detections", {"objects": None}, "objects"),
])
def test_validate_finds_problem(name, change, word):
    assert any(word in e for e in m.validate(name, {**MADE[name], **change}))


def test_worker_time_to_line():
    """null도 뜻이 있는 값이라 그대로 넣고, 주지 않으면 키가 없다."""
    base = (3, .4, -.2, 0, .1, .3, "approach", True)
    assert "time_to_line" not in m.make_worker(*base)
    for v in (None, 0, 2.3):
        w = m.make_worker(*base, time_to_line=v)
        assert w["time_to_line"] == v and m.validate("workers", m.make_workers([w], None)) == []
    for bad in (-0.1, "1", True, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            m.make_worker(*base, time_to_line=bad)
        assert len(m.validate("workers", m.make_workers([{**w, "time_to_line": bad}], None))) == 1


def test_worker_optional_keys():
    """움직임과 가능성은 없어도 되지만, 있으면 값이 맞아야 한다."""
    base = (3, .4, -.2, 0, .1, .3, "approach", True)
    w = m.make_worker(*base, move="to_line", enter_prob=1)
    assert m.validate("workers", m.make_workers([w, m.make_worker(*base)], None)) == []
    for bad in ({"move": "up"}, {"enter_prob": 1.2}, {"enter_prob": None}):
        assert len(m.validate("workers", m.make_workers([{**w, **bad}], None))) == 1
        with pytest.raises(ValueError):
            m.make_worker(*base, **{**bad, "enter_prob": bad.get("enter_prob") or -1})


def test_cones_are_optional():
    cone = m.make_cone(1, .62, -.18, False)
    assert cone == {"id": 1, "x": .62, "y": -.18, "visible": False}
    assert "cones" not in m.make_workers([], None)
    for cones in ([], [cone]):
        msg = m.make_workers([], None, cones=cones)
        assert msg["cones"] == cones and m.validate("workers", msg) == []
    for bad in ({"id": 1.5}, {"x": None}, {"visible": 1}, {"zone": "block"}):
        assert len(m.validate("workers", m.make_workers([], None, cones=[{**cone, **bad}]))) == 1
    assert m.validate("workers", {**m.make_workers([], None), "cones": None})
    assert m.validate("workers", m.make_workers([], None, cones=[{"id": 1, "x": 0, "y": 0}]))


def test_validate_missing_key_and_non_object():
    assert m.validate("odom", {"t": 1, "x": 0, "y": 0}) == ["yaw: 키 없음"]
    assert m.validate("odom", None) and m.validate("odom", [1]) and m.validate("nope", {})


def test_move_probs_is_optional_and_checked():
    base = (3, 0.42, -0.31, 0.01, 0.05, 0.31, "approach", True)
    good = {"to_line": 0.6, "away": 0.1, "along": 0.1, "still": 0.2}
    assert "move_probs" not in m.make_worker(*base)
    w = m.make_worker(*base, move_probs=good)
    assert w["move_probs"] == good and m.validate("workers", m.make_workers([w], None)) == []
    m.make_worker(*base, move_probs={**good, "still": 0.21})        # 합의 오차 0.01까지
    for bad in ({**good, "still": 0.3}, {**good, "to_line": 1.2, "away": -0.5}, {"to_line": 1.0}, {**good, "up": 0.0}, {}):
        with pytest.raises(ValueError):
            m.make_worker(*base, move_probs=bad)
        assert m.validate("workers", m.make_workers([{**w, "move_probs": bad}], None))
    for bad in (None, [0.6, 0.1, 0.1, 0.2], {**good, "still": "0.2"}):
        assert m.validate("workers", m.make_workers([{**w, "move_probs": bad}], None))
