"""통합 자동 검증의 거리 계산과 판정: sim/scenario.py, tools/check_rules.py. 만든 기록으로 통과와 실패를 구분하는지 본다."""
import math

import numpy as np
import pytest

from config import load_config
from features.check_hook import kind_of
from sim.scenario import SCENARIOS, polygon_gap, robot_corners, worker_corners
from tools import check_rules
from tools.check_rules import OWNER, RED, YELLOW, judge

CFG = load_config()
HZ = 30
STATE = dict(mode="AUTO", ready=True, cut="IDLE", target=None, ppc="", guard="NORMAL", why="", drive="DRIVE", direction=1, risk=0, ttc=None, error="",
             front=0, rear=0, cone=0, busy=0.0)


def y_of(d):
    return -CFG["LINE_WIDTH"] / 2 - d


def record(scenario, seconds, sample, marks, motor=(), hz=15, ms=30, cone=0):
    """sample(t) -> 바꿀 값들. 아무것도 안 적으면 라인에서 15 cm에 서 있는 로봇."""
    log = {"scenario": scenario, "samples": [], "motor": list(motor), "marks": [[0.0, "ready"], *map(list, marks)], "main": []}
    for i in range(round(seconds * HZ)):
        t = i / HZ
        s = dict(x=1.5, d=0.15, yaw=0.0, pwm=[0] * 4, led=[0, 0, 0], beep=False, people={}, cars=[], state={}) | sample(t)
        log["samples"].append([t, s["x"], y_of(s["d"]), s["yaw"], s["pwm"], s["led"], s["beep"],
                               {n: [x, y_of(d)] for n, (x, d) in s["people"].items()}, s["cars"]])
        log["main"].append([t, {**STATE, "front": t * hz, "rear": t * hz, "cone": t * cone, "busy": t * (2 * hz + cone) * ms / 1000, **s["state"]}])
    return log


def test_gap_between_boxes():
    robot = robot_corners(CFG, 1.0, 0.0, 0.0)
    x = 1.0 + CFG["ROBOT_LENGTH"] / 2 + CFG["SIM"]["WORKER_BOX"]["DEPTH"] / 2
    assert polygon_gap(robot, worker_corners(CFG, x + 0.05, 0.0)) == pytest.approx(0.05)
    assert polygon_gap(robot, worker_corners(CFG, x - 0.01, 0.0)) == pytest.approx(-0.01)
    y = (CFG["ROBOT_WIDTH"] + CFG["SIM"]["WORKER_BOX"]["WIDTH"]) / 2
    assert polygon_gap(robot, worker_corners(CFG, x + 0.03, y + 0.04)) == pytest.approx(0.05)      # 모서리끼리
    assert polygon_gap(robot_corners(CFG, 1.0, 0.0, math.pi / 2), worker_corners(CFG, 1.0, CFG["ROBOT_LENGTH"])) > 0


def test_every_scenario_has_an_owner():
    assert {n.split("_")[0].rstrip("abcdy") for n in SCENARIOS} == set(OWNER)


def follow(gap):
    x = 1.5 + CFG["FRONT_CAM_X"] + gap
    return judge(record("1a", 8, lambda t: dict(people={"A": (x, 0.36)}), [(1, "key 2"), (2, "stood")]), CFG)


def test_follow_distance():
    assert follow(0.50)["ok"], follow(0.50)
    assert not follow(0.70)["ok"] and not follow(0.35)["ok"]


def guard(robot_x, stop, crossing=0.28):
    def sample(t):
        d = max(crossing, 0.50 - 0.10 * max(0, t - 2))
        return dict(x=robot_x, d=0.15, people={"A": (1.7, d)}, pwm=[0] * 4 if t > stop else [10] * 4)
    return judge(record("6_10", 10, sample, [(1, "key 3"), (2, "approach")]), CFG)


def test_guard_needs_robot_beside_without_contact():
    good = guard(1.7, 3)
    assert good["ok"], good
    assert good["values"]["막는 시간"] == pytest.approx(1.03, abs=0.05)
    assert "옆에 서지 못함" in guard(1.2, 3)["fails"][0]
    assert any("접촉" in f for f in guard(1.7, 3, crossing=0.26)["fails"])        # 몸이 겹침
    assert any("라인에 닿음" in f for f in guard(1.2, 3, crossing=-0.1)["fails"])


def test_line_crossing_and_slow_detection_fail():
    still = dict(people={"A": (1.5 + CFG["FRONT_CAM_X"] + 0.5, 0.36)})
    marks = [(1, "key 2"), (2, "stood")]
    assert any("라인을" in f for f in judge(record("1a", 8, lambda t: dict(still, d=0.07), marks), CFG)["fails"])
    slow = judge(record("1a", 8, lambda t: still, marks, hz=6, ms=80), CFG)["fails"]
    assert len(slow) == 1 and "PC가 느림" in slow[0]
    assert "코드 문제" in judge(record("1a", 8, lambda t: still, marks, hz=6, ms=20), CFG)["fails"][0]


def test_cone_model_is_not_counted_as_front_camera():
    small, wide = np.zeros((640, 640, 3), np.uint8), np.zeros((720, 1280, 3), np.uint8)
    assert kind_of(["cone"], small) == "cone"                               # 후방에서 줄인 영상도 이 크기로 온다
    assert kind_of(["person", "car", "cone"], np.zeros((480, 640, 3), np.uint8)) == "front"      # 합친 모델은 카메라로 센다
    assert kind_of(["person"], wide) == "rear"
    still = dict(people={"A": (1.5 + CFG["FRONT_CAM_X"] + 0.5, 0.36)})
    got = judge(record("1a", 8, lambda t: still, [(1, "key 2"), (2, "stood")], hz=7.5, ms=34, cone=15), CFG)
    v = got["values"]
    assert (v["전방 탐지/초"], v["후방 탐지/초"], v["라바콘 탐지/초"], v["YOLO ms"]) == pytest.approx((7.5, 7.5, 15, 34))
    assert any("전방 7.5, 후방 7.5, 라바콘 15.0번/초" in f for f in got["fails"])


def car(first=3.0, wrong_light=False):
    def sample(t):
        x = 0.3 * max(0, t - 1)
        ttc = (1.5 - CFG["ROBOT_LENGTH"] / 2 - x) / 0.3
        level = 0 if t < 1 or ttc > first or ttc < 0 else 1 if ttc > 2 else 2 if ttc > 1 else 3
        blink = t * 5 % 1 < 0.5
        led, beep = {0: ([0, 0, 0], False), 1: (YELLOW, False), 2: (YELLOW if blink else [0, 0, 0], blink),
                     3: (RED if blink else [0, 0, 0], True)}[level]
        return dict(cars=[[x, 0.3]] if t >= 1 else [], led=RED if wrong_light and level == 1 else led, beep=beep, state=dict(risk=level),
                    people={"A": (2.2, 0.36)})
    return judge(record("11a", 8, sample, [(0.5, "key 2"), (1, "car")]), CFG)


def test_vehicle_levels():
    assert car()["ok"], car()
    assert car()["values"]["단계 순서"] == "1→2→3"
    assert any("1단계가 실제 TTC 4.0초" in f for f in car(first=4.0)["fails"])
    assert any("1단계의 LED·부저가 다름" in f for f in car(wrong_light=True)["fails"])


def lost(red_at, blink=False):
    return judge(record("13a", 10, lambda t: dict(led=RED if t > 2 + red_at and not (blink and t * 5 % 1 < 0.5) else YELLOW), [(1, "key 3"), (2, "kill team_input")]),
                 CFG)


def test_lost_link_keeps_warning_then_red():
    assert lost(1.0)["ok"], lost(1.0)
    assert not lost(0.2)["ok"] and not lost(3.0)["ok"] and not lost(1.0, blink=True)["ok"]


def tracker_off(name, stop=3.0, killed=True, hz=15):
    """x = 1.7의 작업자가 라인으로 다가오다 비켜서고, 로봇은 stop초에 그 옆에 선다. 추적기는 2.5초에 꺼진다."""
    key, moving, standing = ("cut", "CUTIN", "GUARD") if name == "13c" else ("guard", "CUT_IN", "HOLD")

    def sample(t):
        d = 0.50 - 0.15 * max(0, t - 0.4) if t < 2.5 else 0.30       # 2.5초 직전에 라인 20 cm 안
        return dict(x=1.7 if t > stop else 1.3, people={"A": (1.7, d)}, pwm=[0] * 4 if t > stop else [10] * 4, state={key: moving if t < stop else standing})
    end = [(2.2, "blocking"), (2.5, "kill worker_tracker")] if killed else [(9, "not blocking")]
    return judge(record(name, 10, sample, [(0.2, "key 2" if name == "13c" else "key 3"), (0.4, "approach"), *end], hz=hz), CFG)


@pytest.mark.parametrize("name, states", [("13c", "CUTIN → GUARD"), ("13d", "CUT_IN → HOLD")])
def test_tracker_off_uses_the_block_rules(name, states):
    good = tracker_off(name)
    assert good["ok"] is True and good["values"]["방호"] == "됨", good
    assert good["values"]["끈 뒤 상태"] == states and good["values"]["끈 뒤 옆에 서기까지"] == pytest.approx(0.5, abs=0.1)
    never = tracker_off(name, stop=99)
    assert never["ok"] is False and never["values"]["방호"] == "안 됨" and "옆에 서지 못함" in never["fails"][0]
    slow = tracker_off(name, hz=7)       # 방호는 됐지만 탐지가 느리면 실패이고, 둘을 나누어 적는다
    assert slow["ok"] is False and slow["values"]["방호"] == "됨" and len(slow["fails"]) == 1


@pytest.mark.parametrize("name", ["13c", "13d"])
def test_not_tested_is_neither_pass_nor_fail(name):
    got = tracker_off(name, killed=False)
    assert got["ok"] is None and "막기를 시작하지 않아" in got["untested"]


def test_main_off_reports_running_wheels():
    def off(pwm):
        return judge(record("14b", 8, lambda t: dict(pwm=[15] * 4 if t < 3 else pwm, x=1 + 0.1 * t), [(1, "key 3"), (3, "kill main")]), CFG)
    assert off([0] * 4)["ok"], off([0] * 4)
    assert "바퀴가 계속 돎" in off([15] * 4)["fails"][0]


def switching(first):
    marks = [(1.5 * i + 1, "key " + k) for i, k in enumerate("23213121")]
    motor = [[t + 0.01, m, first] for t, _ in marks for m in range(4)]
    return judge(record("10", 14, lambda t: {}, marks, motor), CFG)


def test_mode_switch_stops_wheels_first():
    assert switching(0)["ok"], switching(0)
    assert "바퀴를 먼저 멈추지 않음" in switching(15)["fails"][0]


def test_true_ttc_counts_robot_motion():
    log = record("11b", 3, lambda t: dict(x=2.0 - 0.15 * t, cars=[[0.3 * t, 0.3]]), [])
    r = check_rules.Record(log, CFG)
    assert check_rules.true_ttc(r, 2.0) == pytest.approx((2.0 - CFG["ROBOT_LENGTH"] / 2) / 0.45 - 2, abs=0.05)
