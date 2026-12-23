"""vehicle_risk/core.py (설계서 ②의 1~5번)."""
import math
import random

import pytest

import messages
from fake import car_detection, events, line, vehicle_config
from vehicle_risk.core import VehicleRiskCore

ROBOT = (1.6, -0.123)
REAR_END = ROBOT[0] - 0.20874 / 2       # 로봇 뒤 끝의 트랙 x
LANE1 = 0.29                            # 1차로 가운데


@pytest.fixture(scope="module")
def cfg():
    return vehicle_config()


def run(cfg, vehicles, duration, **options):
    """[(t, vehicle_risk 메시지)]. 탐지를 받을 때마다 update를 부르고 형식도 검사한다."""
    options.setdefault("robot", lambda t: ROBOT)
    core, out = VehicleRiskCore(cfg), []
    for t, channel, msg in events([], duration, cfg, vehicles=vehicles, **options):
        if channel not in ("detections", "line_state"):
            continue
        getattr(core, "on_" + channel)(msg, t)
        if channel == "detections" and (risk := core.update(t)) is not None:
            assert messages.validate("vehicle_risk", risk) == []
            out.append((t, risk))
    return out


def level_times(out):
    """[(단계, 그 단계가 시작된 시각)]"""
    levels = [(m["level"], t) for t, m in out]
    return [v for i, v in enumerate(levels) if i == 0 or v[0] != levels[i - 1][0]]


def car(distance, speed, y=LANE1, cls="car"):
    """로봇 뒤 끝에서 distance만큼 떨어져 출발하는 차량."""
    return cls, line((REAR_END - distance, y), (speed, 0))


# ---------- 단계 ----------
@pytest.mark.parametrize("latency", [0.0, 0.1])
@pytest.mark.parametrize("cls", messages.VEHICLE_CLASSES)
def test_levels_rise_at_ttc_limits(cfg, cls, latency):
    """1.2m 뒤에서 0.3m/s로 오면 TTC는 4초에서 시작해 1, 2, 3초 뒤에 3, 2, 1초가 된다."""
    out = run(cfg, [car(1.2, 0.3, cls=cls)], 3.8, latency=latency)
    changes = level_times(out)
    assert [level for level, _ in changes] == [0, 1, 2, 3]
    assert [t for _, t in changes[1:]] == pytest.approx([1, 2, 3], abs=0.1)
    for t, m in out:
        if m["level"]:
            assert m["ttc"] == pytest.approx(4 - t, abs=0.05)
            assert m["distance"] == pytest.approx(1.2 - 0.3 * t, abs=0.02)
    assert len({m["track_id"] for _, m in out if m["level"]}) == 1


def test_robot_speed_is_included(cfg):
    """로봇이 같은 방향으로 0.1m/s로 가면 접근 속도는 0.2m/s다."""
    out = run(cfg, [car(1.0, 0.3)], 3.5, robot=lambda t: (ROBOT[0] + 0.1 * t, ROBOT[1]))
    changes = level_times(out)
    assert [level for level, _ in changes] == [0, 1, 2]
    assert [t for _, t in changes[1:]] == pytest.approx([2, 3], abs=0.1)


def test_level_goes_down_after_hold(cfg):
    """멈춘 차량: 내려가기 전 0.5초 동안 이전 단계와 값을 유지한다."""
    core = VehicleRiskCore(cfg)
    core.on_line_state(messages.make_line_state(True, "front", 0.04, 0.0, t=0.0), 0.0)
    out = []
    for i in range(60):
        t = i / 15
        x = -0.104 - max(1.0 - 0.3 * t, 0.7)        # 0.7m 뒤(화면 안)에서 멈춘다
        vehicle = messages.make_object("car", 0.8, [300, 100, 500, 300], [x, 0.413])
        core.on_detections(messages.make_detections("rear", [vehicle], t=t), t)
        out.append((t, core.update(t)))
    zero = next(t for t, m in out if t > 1 and m["level"] == 0)
    last = max(t for t, m in out if m["level"] and m["ttc"] != out[out.index((t, m)) - 1][1]["ttc"])
    assert zero - last == pytest.approx(0.5, abs=0.07)
    held = [m for t, m in out if last <= t < zero]
    assert len({(m["level"], m["ttc"], m["distance"], m["track_id"]) for m in held}) == 1
    assert all(m["t"] == t for t, m in out)


def test_level_does_not_flicker_between_steps(cfg):
    core = VehicleRiskCore(cfg)
    levels = []
    for i in range(30):         # 매번 2단계와 1단계를 오간다
        risk = messages.make_vehicle_risk(2 if i % 2 else 1, 1.9 if i % 2 else 2.1, 0.6, 1, t=i / 15)
        levels.append(core._hold(risk, i / 15)["level"])
    assert levels[1:] == [2] * 29


def test_passed_vehicle_is_cleared(cfg):
    """로봇 옆을 지나간 뒤에는 경고가 꺼진다."""
    out = run(cfg, [car(0.9, 0.3)], 5)
    assert [level for level, _ in level_times(out)][-2:] == [3, 0]
    assert level_times(out)[-1][1] < 3 + 0.35 + 0.5 + 0.2      # 도착 + 로봇 중심까지 + 유지 시간


# ---------- 무시할 것 ----------
@pytest.mark.parametrize("vehicle", [
    car(1.2, 0.3, y=-0.29),                             # 2차로
    car(1.2, 0.3, y=0.7),                               # 1차로 바깥
    car(0.6, -0.1),                                     # 멀어진다
    car(0.7, 0.0),                                      # 서 있다
    ("car", line((1.8, 0.1), (-0.1, 0))),               # 앞쪽에서 반대 방향으로 온다 (전방 카메라)
    car(1.2, 0.3, cls="person"),
], ids=["lane2", "outside", "leaving", "standing", "front", "person"])
def test_ignored(cfg, vehicle):
    out = run(cfg, [vehicle], 3.8)
    assert out and all(m["level"] == 0 for _, m in out)
    assert all(m["ttc"] is m["distance"] is m["track_id"] is None for _, m in out)


def test_front_camera_is_not_used(cfg):
    """전방 카메라의 탐지는 위치가 어떻든 쓰지 않는다."""
    core = VehicleRiskCore(cfg)
    core.on_line_state(messages.make_line_state(True, "front", 0.04, 0.0, t=0.0), 0.0)
    for i in range(10):
        vehicle = messages.make_object("car", 0.8, [0, 0, 0, 0], [-0.8 + 0.02 * i, 0.4])
        core.on_detections(messages.make_detections("front", [vehicle], t=i / 15), i / 15)
    assert not core.tracks and core.update(0.6) is None


# ---------- 1차로 판정 ----------
def sway(t):
    """2모드처럼 2차로 안을 좌우로 오간다. offset 0.04 ~ 0.34m."""
    return ROBOT[0], -0.273 + 0.15 * math.cos(2 * t)


def test_lane_follows_line_offset(cfg):
    """로봇이 좌우로 움직여도 1차로 차량은 계속 잡고 2차로 차량은 계속 무시한다."""
    out = run(cfg, [car(1.2, 0.3)], 3.8, robot=sway)
    assert [level for level, _ in level_times(out)] == [0, 1, 2, 3]
    assert [t for _, t in level_times(out)[1:]] == pytest.approx([1, 2, 3], abs=0.15)
    assert len({m["track_id"] for _, m in out if m["level"]}) == 1

    out = run(cfg, [car(1.2, 0.3, y=-0.05)], 3.8, robot=sway)       # 라인 바로 옆 2차로
    assert {m["level"] for _, m in out} == {0}


def test_lane_uses_line_angle(cfg):
    """로봇이 틀어져 있으면 라인도 기울어 보인다."""
    core, yaw = VehicleRiskCore(cfg), 0.1
    core.on_line_state(messages.make_line_state(True, "front", 0.04, yaw, t=0.0), 0.0)
    robot_y = -(0.04 + core.half_width * math.cos(yaw))
    for x in (-0.3, -1.2):      # 로봇 좌표 x에서 구한 라인을 트랙 좌표로 옮기면 y = 0이다
        y = core._line_y_at(x)
        assert robot_y + x * math.sin(yaw) + y * math.cos(yaw) == pytest.approx(0)


def test_keeps_last_line_when_lost(cfg):
    core = VehicleRiskCore(cfg)
    core.on_line_state(messages.make_line_state(True, "front", 0.2, 0.0, t=0.0), 0.0)
    core.on_line_state(messages.make_line_state(False, "front", None, None, t=0.1), 0.1)
    assert core.line == (0.2, 0.0)


# ---------- 여러 대, 입력 끊김 ----------
def test_most_urgent_vehicle_is_reported(cfg):
    """멀어도 더 빨리 오는 차량의 TTC가 짧으면 그 차량을 알린다."""
    out = run(cfg, [car(0.75, 0.1, y=0.45), car(1.4, 0.6, y=0.15)], 1.0)
    assert out[-1][1]["distance"] == pytest.approx(1.4 - 0.6 * out[-1][0], abs=0.03)


def test_missed_frames_keep_track_id(cfg):
    for seed in range(20):
        out = run(cfg, [car(1.2, 0.3)], 3.8, miss=0.2, seed=seed)
        assert len({m["track_id"] for _, m in out if m["level"]}) == 1, seed
        assert out[-1][1]["level"] == 3, seed


def test_no_output_when_input_stops(cfg):
    core = VehicleRiskCore(cfg)
    empty = messages.make_detections("rear", [], t=0.0)
    core.on_detections(empty, 0.0)
    assert core.update(0.0) is None             # 라인을 아직 못 봤다
    core.on_line_state(messages.make_line_state(True, "front", 0.04, 0.0, t=0.1), 0.1)
    assert core.update(0.1)["level"] == 0
    assert core.update(0.6) is None             # 후방 탐지가 끊겼다


# ---------- 화면에 잘린 박스 ----------
def drive(cfg, speed, distance=1.4, noise=0.0, seed=0, extra=lambda obj: [], stop=None, duration=None,
          core=None):
    """실물처럼 박스에서 위치를 구한 탐지로 본 접근. [(실제 거리, vehicle_risk)]. stop = 멈추는 거리."""
    core, rng, out = core or VehicleRiskCore(cfg), random.Random(seed), []
    for i in range(round((duration or (distance + 0.8) / speed) * 15)):
        t = i / 15
        gap = distance - speed * t if stop is None else max(stop, distance - speed * t)
        obj = car_detection((-gap - core.half_length, LANE1 - ROBOT[1]), cfg)
        core.on_line_state(messages.make_line_state(True, "front", 0.04, 0.0, t=t), t)
        if obj:
            obj["ground"] = [v + rng.gauss(0, noise) for v in obj["ground"]]
        core.on_detections(messages.make_detections("rear", [obj, *extra(obj)] if obj else [], t=t), t)
        out.append((gap, core.update(t)))
    return out


def first_ttc(out, speed):
    """단계별로 처음 켜진 순간의 실제 TTC"""
    first = {}
    for gap, m in out:
        first.setdefault(m["level"], gap / speed)
    return first


def test_fake_box_points_at_side_when_front_is_cut(cfg):
    """이 시험들이 흉내 내는 상황: 가까이 오면 측정 위치가 실제보다 훨씬 뒤로 나온다."""
    far, near = (car_detection((x, 0.413), cfg) for x in (-1.1, -0.25))
    assert far["ground"][0] == pytest.approx(-1.1, abs=0.03) and far["bbox"][2] < 640
    assert near["ground"][0] < -0.45 and near["bbox"][2] == 640


@pytest.mark.parametrize("speed", [0.2, 0.3, 0.5])
def test_danger_is_reached_when_front_leaves_the_view(cfg, speed):
    first = first_ttc(drive(cfg, speed), speed)
    assert first[2] == pytest.approx(2.0, abs=0.35) and first[3] == pytest.approx(1.0, abs=0.35)


def test_danger_is_reached_with_noise(cfg):
    for seed in range(30):
        out = drive(cfg, 0.3, noise=0.015, seed=seed)
        assert 0.5 < first_ttc(out, 0.3).get(3, 0) < 1.7, seed


def test_side_of_near_car_is_not_a_new_car(cfg):
    """앞면이 화면을 벗어난 뒤 0.2m 넘게 뒤로 나오는 옆면을 두 번째 차량으로 세지 않는다."""
    core = VehicleRiskCore(cfg)
    out = drive(cfg, 0.3, duration=1.3 / 0.3, core=core)
    assert out[-1][0] < 0.15 and [k.id for k in core.tracks] == [1] and core.next_id == 2


def test_no_warning_after_car_has_passed(cfg):
    """앞면이 로봇 옆을 지나간 뒤 남아 보이는 옆면으로 다시 경고하지 않는다."""
    out = drive(cfg, 0.3)
    assert all(m["level"] == 0 for gap, m in out if gap < -0.45)


def test_second_box_on_same_car_is_ignored(cfg):
    """YOLO가 차의 일부만 담은 작은 박스를 함께 줘도 속도와 단계가 달라지지 않는다."""
    def part(obj):
        x1, y1, x2, y2 = obj["bbox"]
        return [messages.make_object("truck", 0.5, [(x1 + x2) // 2, y1, x2, y2 - 5],
                                     [obj["ground"][0] - 0.1, obj["ground"][1] + 0.1])]
    assert [m["level"] for _, m in drive(cfg, 0.3, extra=part)] == [m["level"] for _, m in drive(cfg, 0.3)]


def test_car_stopping_near_robot_is_cleared(cfg):
    """앞면이 안 보이는 곳에서 멈추면 알 수 없으므로, 경고는 남더라도 PREDICT_MAX와 HOLD 안에 꺼진다."""
    out = drive(cfg, 0.3, stop=0.35, duration=12)
    stopped = (1.4 - 0.35) / 0.3
    limit = stopped + cfg["VEHICLE_RISK"]["PREDICT_MAX"] + cfg["VEHICLE_RISK"]["HOLD"] + 0.2
    assert all(m["level"] == 0 for i, (_, m) in enumerate(out) if i / 15 > limit)
