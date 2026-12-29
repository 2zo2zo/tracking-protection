"""vehicle_risk/core.py (설계서 ②의 1~5번)."""
import json
import math
import random
from pathlib import Path

import pytest

import messages
from config import load_config
from detector.ground import Ground
from fake import (IMAGE_H, IMAGE_W, VEHICLE_LENGTH, VEHICLE_WIDTH, car_detection, events, line,
                  vehicle_config)
from vehicle_risk.core import VehicleRiskCore

ROBOT = (1.6, -0.123)
REAR_END = ROBOT[0] - 0.20874 / 2       # 로봇 뒤 끝의 트랙 x
LANE1 = 0.29                            # 1차로 가운데


@pytest.fixture(scope="module")
def cfg():
    return vehicle_config(CAR_LENGTH=VEHICLE_LENGTH, CAR_WIDTH=VEHICLE_WIDTH)      # car_detection의 차 크기


@pytest.fixture(params=[2, 1], ids=["work2", "work1"])
def both(cfg, request):
    """2차로 작업(1차로로 차가 온다)과 1차로 작업(2차로로 차가 온다)"""
    return {**cfg, "WORK_LANE": request.param}


def side(cfg):
    """차가 오는 쪽. 로봇 왼쪽이면 1, 오른쪽이면 -1."""
    return 1 if cfg["WORK_LANE"] == 2 else -1


def line_seen(cfg, gap, t):
    """로봇의 라인 쪽 끝에서 라인까지 gap일 때의 line_state. offset은 언제나 왼쪽 끝에서 잰다."""
    return messages.make_line_state(True, "front", gap if side(cfg) > 0 else -gap - cfg["ROBOT_WIDTH"], 0.0, t=t)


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
    """1모드처럼 2차로 안을 좌우로 오간다. offset 0.04 ~ 0.34m."""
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


# ---------- 작업 차로 ----------
@pytest.mark.parametrize("y", [0.29, -0.29])
def test_only_the_lane_beside_the_robot_is_watched(both, y):
    """작업 차로의 옆 차로에서 오는 차에만 경고한다."""
    robot_y = side(both) * ROBOT[1]
    out = []
    core = VehicleRiskCore(both)
    for i in range(57):
        t = i / 15
        core.on_line_state(line_seen(both, 0.04, t), t)
        obj = car_detection((-1.2 + 0.3 * t - core.half_length, y - robot_y), both)
        core.on_detections(messages.make_detections("rear", [obj] if obj else [], t=t), t)
        out.append(core.update(t)["level"])
    assert max(out) == (3 if y * side(both) > 0 else 0)


def test_lane1_is_the_mirror_of_lane2(cfg):
    """좌우를 뒤집은 장면(라인 각도와 카메라 각도도 반대)에서는 두 차로의 결과가 같다."""
    other = {**cfg, "WORK_LANE": 1, "REAR_CAM_YAW_DEG": -cfg["REAR_CAM_YAW_DEG"]}
    a, b, levels, yaw = VehicleRiskCore(cfg), VehicleRiskCore(other), set(), 0.05
    for i in range(80):
        t = i / 15
        a.on_line_state(messages.make_line_state(True, "front", 0.1, yaw, t=t), t)
        b.on_line_state(messages.make_line_state(True, "front", -0.1 - 2 * a.half_width * math.cos(yaw), -yaw, t=t), t)
        x = -1.4 + 0.3 * t
        for core, sign, c in ((a, 1, cfg), (b, -1, other)):
            obj = car_detection((x, sign * (a._line_y_at(x) + a.lane_width / 2)), c)
            core.on_detections(messages.make_detections("rear", [obj] if obj else [], t=t), t)
        one, two = a.update(t), b.update(t)
        levels.add(one["level"])
        assert one["level"] == two["level"] and one["track_id"] == two["track_id"]
        if one["level"]:
            assert one["ttc"] == pytest.approx(two["ttc"], abs=0.1)
    assert levels == {0, 1, 2, 3}


def test_detection_without_box(both):
    """detector 없이 시뮬레이터가 보내는 탐지는 박스가 [0, 0, 0, 0]이다. 위치만으로 두 차로에서 똑같이 경고한다."""
    core, first = VehicleRiskCore(both), {}
    for i in range(57):
        t = i / 15
        core.on_line_state(line_seen(both, 0.04, t), t)
        spot = [-1.2 + 0.3 * t - core.half_length, side(both) * (LANE1 - ROBOT[1])]
        core.on_detections(messages.make_detections("rear", [messages.make_object("car", 0.8, [0, 0, 0, 0], spot)], t=t), t)
        first.setdefault(core.update(t)["level"], (1.2 - 0.3 * t) / 0.3)
    assert [first[level] for level in (1, 2, 3)] == pytest.approx([3, 2, 1], abs=0.1)


def test_box_cut_at_the_bottom(both):
    """아랫변이 화면 끝에 붙은 박스는 바퀴가 화면 밖이라, 옆이 잘린 박스처럼 바닥 위치를 믿지 않는다."""
    core = VehicleRiskCore(both)
    def cut(*box):
        return core._cut(messages.make_object("car", 0.8, list(box), [-0.4, 0.3]))
    assert cut(200, 200, 400, IMAGE_H) and cut(200, 200, 400, IMAGE_H - 1) and not cut(200, 200, 400, IMAGE_H - 10)


def test_wrong_work_lane_is_rejected(cfg):
    with pytest.raises(RuntimeError, match="WORK_LANE"):
        VehicleRiskCore({**cfg, "WORK_LANE": 0})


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


def approach(core, cfg, times, distance, seen=lambda t: True, lined=lambda t: True):
    """distance(t)만큼 뒤에 있는 차를 위치로만 넣고 update한 [(t, vehicle_risk)]. seen, lined = 탐지와 라인을 보내는지."""
    out = []
    for t in times:
        if lined(t):
            core.on_line_state(line_seen(cfg, 0.04, t), t)
        spot = [-distance(t) - core.half_length, side(cfg) * (LANE1 - ROBOT[1])]
        obj = messages.make_object("car", 0.8, [0, 0, 0, 0], spot)
        core.on_detections(messages.make_detections("rear" if seen(t) else "front", [obj], t=t), t)
        out.append((t, core.update(t)))
    return out


def test_no_output_when_rear_stops_during_warning(both):
    """경고 중에 후방 탐지만 끊기면(전방은 계속 온다) 0단계가 아니라 None이고, 다시 오면 다시 보낸다."""
    core, end = VehicleRiskCore(both), 2.4
    out = approach(core, both, [i / 15 for i in range(60)], lambda t: 1.2 - 0.3 * t, seen=lambda t: t <= end)
    last = max(t for t, _ in out if t <= end)
    assert dict(out)[last]["level"] == 2
    assert all(m and m["level"] >= 2 for t, m in out if last <= t <= last + both["MSG_MAX_AGE"])
    assert all(m is None for t, m in out if t > last + both["MSG_MAX_AGE"] + 0.01)
    core.on_detections(messages.make_detections("rear", [], t=5.0), 5.0)
    assert core.update(5.0)["level"] == 0


@pytest.mark.parametrize("how", ["invalid", "stopped"])
def test_warning_continues_with_last_line(both, how):
    """차가 오는 중에 라인을 잃어도(valid: false, 또는 line_state가 끊김) 마지막 라인으로 3단계까지 오른다."""
    core, first = VehicleRiskCore(both), {}
    for i in range(57):
        t = i / 15
        if how == "invalid" and t > 0.5:
            core.on_line_state(messages.make_line_state(False, "front", None, None, t=t), t)
        (_, m), = approach(core, both, [t], lambda t: 1.2 - 0.3 * t, lined=lambda t: t <= 0.5)
        first.setdefault(m["level"], (1.2 - 0.3 * t) / 0.3)
    assert [first[level] for level in (1, 2, 3)] == pytest.approx([3, 2, 1], abs=0.1)


# ---------- 화면에 잘린 박스 ----------
def drive(cfg, speed, distance=1.4, noise=0.0, seed=0, extra=lambda obj: [], stop=None, duration=None,
          core=None, fps=15, miss=0.0, offset=0.04):
    """실물처럼 박스에서 위치를 구한 탐지로 본 접근. [(실제 거리, vehicle_risk)].

    stop = 멈추는 거리, fps = 초당 탐지 횟수, miss = 탐지 누락 확률, offset = 로봇에서 라인까지 거리.
    """
    core, rng, out = core or VehicleRiskCore(cfg), random.Random(seed), []
    for i in range(round((duration or (distance + 0.8) / speed) * fps)):
        t = i / fps
        gap = distance - speed * t if stop is None else max(stop, distance - speed * t)
        obj = car_detection((-gap - core.half_length, side(cfg) * (LANE1 - ROBOT[1] + offset - 0.04)), cfg)
        core.on_line_state(line_seen(cfg, offset, t), t)
        if miss and rng.random() < miss:
            obj = None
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
    assert near["ground"][0] < -0.25 - 0.15 and near["bbox"][2] == 640     # 실제보다 15 cm 넘게 뒤


@pytest.mark.parametrize("speed", [0.2, 0.3, 0.5])
def test_danger_is_reached_when_front_leaves_the_view(both, speed):
    first = first_ttc(drive(both, speed), speed)
    assert first[2] == pytest.approx(2.0, abs=0.35) and first[3] == pytest.approx(1.0, abs=0.35)


@pytest.mark.parametrize("speed", [0.15, 0.3, 0.5])
@pytest.mark.parametrize("offset", [0.12, 0.2])
def test_danger_is_reached_away_from_line(both, offset, speed):
    """라인에서 멀어 차 앞면이 일찍 화면을 벗어나도 3단계가 제때 켜지고 닿을 때까지 유지된다."""
    for seed in range(8):
        out = drive(both, speed, distance=1.1, noise=0.01, seed=seed, offset=offset)
        assert first_ttc(out, speed)[3] == pytest.approx(1.0, abs=0.35), seed
        assert all(m["level"] == 3 for gap, m in out if 0 < gap / speed < 0.6), seed


def test_danger_is_reached_with_noise(both):
    for seed in range(30):
        out = drive(both, 0.3, noise=0.015, seed=seed)
        assert 0.5 < first_ttc(out, 0.3).get(3, 0) < 1.7, seed


def test_side_of_near_car_is_not_a_new_car(cfg):
    """앞면이 화면을 벗어난 뒤 0.2m 넘게 뒤로 나오는 옆면을 두 번째 차량으로 세지 않는다."""
    core = VehicleRiskCore(cfg)
    out = drive(cfg, 0.3, duration=1.3 / 0.3, core=core)
    assert out[-1][0] < 0.15 and [k.id for k in core.tracks] == [1] and core.next_id == 2


def test_no_warning_after_car_has_passed(both):
    """앞면이 로봇 옆을 지나간 뒤 남아 보이는 옆면으로 다시 경고하지 않는다."""
    out = drive(both, 0.3)
    assert all(m["level"] == 0 for gap, m in out if gap < -0.45)


def test_second_box_on_same_car_is_ignored(cfg):
    """YOLO가 차의 일부만 담은 작은 박스를 함께 줘도 속도와 단계가 달라지지 않는다."""
    def part(obj):
        x1, y1, x2, y2 = obj["bbox"]
        return [messages.make_object("truck", 0.5, [(x1 + x2) // 2, y1, x2, y2 - 5],
                                     [obj["ground"][0] - 0.1, obj["ground"][1] + 0.1])]
    assert [m["level"] for _, m in drive(cfg, 0.3, extra=part)] == [m["level"] for _, m in drive(cfg, 0.3)]


@pytest.mark.parametrize("extra", [False, True], ids=["alone", "with_whole_box"])
@pytest.mark.parametrize("lost", [0.2, 0.3, 0.5])
def test_box_of_front_part_does_not_make_a_nearer_car(both, lost, extra):
    """YOLO가 옆이 잘린 차의 앞부분만 담은 박스를 줘도(전체 박스와 함께 줄 때도) 더 가까운 차가 있다고 보지 않는다."""
    core, out = VehicleRiskCore(both), []
    ground = Ground(both, "rear", IMAGE_W, IMAGE_H)
    for i in range(round(1.3 / 0.15 * 15)):
        t = i / 15
        gap = 1.3 - 0.15 * t
        obj = car_detection((-gap - core.half_length, side(both) * (LANE1 - ROBOT[1])), both)
        objects, (x1, y1, x2, y2) = [obj], obj["bbox"]
        cut = x1 <= 0 or x2 >= IMAGE_W - 1
        if cut and gap / 0.15 > 1.5 and i % 5 < 3:      # 꼬리 쪽이 lost만큼 빠진 박스
            gone = lost * (x2 - x1)
            box = [x1 + gone, y1, x2, y2] if side(both) > 0 else [x1, y1, x2 - gone, y2]
            part = messages.make_object("car", 0.6, box, ground.locate((box[0] + box[2]) / 2, y2))
            objects = [obj, part] if extra else [part]
        core.on_line_state(line_seen(both, 0.04, t), t)
        core.on_detections(messages.make_detections("rear", objects, t=t), t)
        out.append((gap, core.update(t)))
    assert first_ttc(out, 0.15)[3] == pytest.approx(1.0, abs=0.5)


def test_car_stopping_near_robot_is_cleared(cfg):
    """앞면이 안 보이는 곳에서 멈추면 알 수 없으므로, 경고는 남더라도 PREDICT_MAX와 HOLD 안에 꺼진다."""
    out = drive(cfg, 0.3, stop=0.35, duration=12)
    stopped = (1.4 - 0.35) / 0.3
    limit = stopped + cfg["VEHICLE_RISK"]["PREDICT_MAX"] + cfg["VEHICLE_RISK"]["HOLD"] + 0.2
    assert all(m["level"] == 0 for i, (_, m) in enumerate(out) if i / 15 > limit)


@pytest.mark.parametrize("back", [0.0, 0.3], ids=["stops", "backs_away"])
@pytest.mark.parametrize("near", [0.8, 0.6, 0.4, 0.3])
def test_level_goes_down_when_car_stops_or_backs_away(both, near, back):
    """실물처럼 박스가 있으면, 앞면이 화면을 벗어난 거리에서 멈추거나 물러나도 더 오르지 않고 1초 안에 0단계가 된다."""
    core, turn, levels = VehicleRiskCore(both), (1.4 - near) / 0.3, []
    for i in range(round((turn + 4) * 15)):
        t = i / 15
        gap = 1.4 - 0.3 * min(t, turn) + back * max(0.0, t - turn)
        core.on_line_state(line_seen(both, 0.04, t), t)
        obj = car_detection((-gap - core.half_length, side(both) * (LANE1 - ROBOT[1])), both)
        core.on_detections(messages.make_detections("rear", [obj] if obj else [], t=t), t)
        levels.append((t, core.update(t)["level"]))
    after = [(t, level) for t, level in levels if t >= turn]
    assert after[0][1] > 0 and max(level for _, level in after) == after[0][1]
    assert all(level == 0 for t, level in after if t > turn + 1.0)


# ---------- 느린 탐지 ----------
@pytest.mark.parametrize("fps", [5, 7.5, 10, 30])
@pytest.mark.parametrize("speed", [0.3, 0.5])
def test_danger_is_reached_at_any_detection_rate(both, fps, speed):
    """탐지가 느려 AVG_FRAMES를 다 못 모아도, 빨라서 MIN_TIME 전에 다 모아도 3단계가 제때 켜진다."""
    first = first_ttc(drive(both, speed, distance=1.2, fps=fps), speed)
    assert first.get(3, 0) == pytest.approx(1.0, abs=0.35)


def test_danger_is_reached_with_slow_and_missed_detections(cfg):
    """초당 5번에 20%를 놓치면 차가 보이는 동안 네 번을 못 볼 때도 있어, 열에 아홉 번 이상인지 본다."""
    outs = [drive(cfg, 0.3, distance=1.2, noise=0.015, seed=seed, fps=5, miss=0.2) for seed in range(50)]
    assert sum(first_ttc(out, 0.3).get(3, 0) > 0.5 for out in outs) >= 45


@pytest.mark.parametrize("fps, frames", [(5, 4), (7.5, 6), (15, 10), (30, 10)])
def test_frames_needed_for_speed(cfg, fps, frames):
    """AVG_FRAMES가 모이거나, MIN_FRAMES 이상이 MIN_TIME 넘게 모이면 속도를 구한다."""
    core = VehicleRiskCore(cfg)
    core.on_line_state(messages.make_line_state(True, "front", 0.04, 0.0, t=0.0), 0.0)
    speeds = []
    for i in range(12):
        t = i / fps
        vehicle = messages.make_object("car", 0.8, [300, 100, 500, 300], [-1.2 + 0.3 * t, 0.413])
        core.on_detections(messages.make_detections("rear", [vehicle], t=t), t)
        speeds.append(core._speed(core.tracks[0]))
    assert speeds[:frames - 1] == [0.0] * (frames - 1)
    assert speeds[frames - 1:] == pytest.approx([0.3] * (13 - frames))


@pytest.mark.parametrize("fps", [5, 7.5, 15])
def test_standing_car_with_noise_is_ignored(cfg, fps):
    """막 나타난 서 있는 차의 위치가 떨려도 경고하지 않는다."""
    for seed in range(30):
        out = drive(cfg, 0.3, distance=0.8, stop=0.8, noise=0.015, seed=seed, fps=fps, duration=4)
        assert all(m["level"] == 0 for _, m in out), seed


# ---------- 이어서 오는 차량 ----------
def follow(cfg, speeds, gap, merge=lambda t: True, stop=None, duration=None, noise=0.01, seed=0):
    """앞차와 gap만큼 뒤의 차가 함께 온다. [(시각, 뒤차까지 거리, 단계)]. stop = 뒤차가 멈추는 거리.

    merge(t)가 참이면 실제 YOLO처럼 두 차를 한 박스로 묶고, 아니면 뒤차는 앞차에 가려지지 않은 띠만 보인다.
    """
    core, rng, out = VehicleRiskCore(cfg), random.Random(seed), []
    ground = Ground(cfg, "rear", IMAGE_W, IMAGE_H)
    focal = IMAGE_W / 2 / math.tan(math.radians(cfg["REAR_FOV_DEG"] / 2))
    yaw = math.radians(cfg["REAR_CAM_YAW_DEG"])
    y, second = side(cfg) * (LANE1 - ROBOT[1]), 1.2 + VEHICLE_LENGTH + gap
    for i in range(round((duration or second / speeds[1]) * 15)):
        t = i / 15
        d1, d2 = 1.2 - speeds[0] * t, max(stop or -9, second - speeds[1] * t)
        front = car_detection((-d1 - core.half_length, y), cfg) if d1 > -0.7 else None
        back = car_detection((-d2 - core.half_length, y), cfg)
        boxes = [front["bbox"]] if front else []
        if back:
            x1, y1, x2, y2 = back["bbox"]
            if d1 + VEHICLE_LENGTH > 0:         # 앞차 뒤쪽 모서리부터 화면 바깥쪽은 가려진다
                corner = math.atan((y - side(cfg) * VEHICLE_WIDTH / 2) / (d1 + VEHICLE_LENGTH))
                edge = IMAGE_W / 2 + focal * math.tan(corner + yaw)
                x1, x2 = (x1, min(x2, edge)) if y > 0 else (max(x1, edge), x2)
            if front and merge(t):
                a1, b1, a2, b2 = front["bbox"]
                boxes = [[min(x1, a1), min(y1, b1), a2, b2] if y > 0 else [a1, min(y1, b1), max(x2, a2), b2]]
            elif x2 - x1 >= 12:
                boxes.append([x1, y1, x2, y2])
        objects = [messages.make_object("car", 0.8, b, [v + rng.gauss(0, noise) for v in
                   ground.locate((b[0] + b[2]) / 2, b[3])]) for b in boxes]
        core.on_line_state(line_seen(cfg, 0.04, t), t)
        core.on_detections(messages.make_detections("rear", objects, t=t), t)
        out.append((t, d2, core.update(t)["level"]))
    return out


@pytest.mark.parametrize("merge", [lambda t: True, lambda t: False, lambda t: int(t * 15) % 5 < 3],
                         ids=["merged", "separate", "flicker"])
@pytest.mark.parametrize("speeds, gap", [((0.3, 0.3), 0.1), ((0.5, 0.5), 0.1), ((0.3, 0.35), 0.1), ((0.5, 0.5), 0.3)])
def test_following_car_is_warned(both, speeds, gap, merge):
    """YOLO가 두 차를 한 박스로 묶어도, 따로 봐도, 둘을 오가도 0.5초 전부터 닿을 때까지 3단계다."""
    for seed in range(8):
        out = follow(both, speeds, gap, merge, seed=seed)
        assert all(level == 3 for _, distance, level in out if 0 < distance / speeds[1] < 0.5), seed


# 시뮬레이터의 후방 영상에 실제 YOLO를 돌린 결과. 앞차와 뒤차가 0.1m 간격으로 온다.
# frames = [시각, 앞차가 닿을 때까지 초, 뒤차가 닿을 때까지 초, [[cls, conf, bbox, ground], ...]] (초당 15장)
TWO_CARS = json.loads((Path(__file__).parent / "two_cars.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize("keep", [{0}, {1}, {2}, {0, 1}, {1, 2}, {0, 1, 2}],
                         ids=["5fps_a", "5fps_b", "5fps_c", "10fps_a", "10fps_b", "15fps"])
@pytest.mark.parametrize("scene", TWO_CARS, ids=lambda s: f"work{s['work_lane']}_{s['line_gap']}m_{s['speed']}")
def test_both_cars_are_warned_with_real_boxes(scene, keep):
    """두 차가 한 박스로 묶이면 앞차의 앞면이 화면을 벗어난 것을 놓치기 쉽다. 두 차 모두 0.5초 전부터 닿을 때까지 3단계다."""
    cfg = {**load_config(), "WORK_LANE": scene["work_lane"]}
    core, late = VehicleRiskCore(cfg), cfg["PI"]["DETECT_LATENCY"]
    for i, (t, front, rear, boxes) in enumerate(scene["frames"]):
        if i % 3 in keep:
            core.on_line_state(line_seen(cfg, scene["line_gap"], t), t)
            objects = [messages.make_object(*box) for box in boxes]
            core.on_detections(messages.make_detections("rear", objects, t=t), t + late)
        risk = core.update(t + late)
        if 0 < front - late < 0.5 or 0 < rear - late < 0.5:
            assert risk["level"] == 3, (round(front - late, 2), round(rear - late, 2))


def test_warning_drops_between_cars(both):
    """앞차가 지나간 뒤 뒤차가 아직 멀면 3단계를 유지하지 않는다."""
    for seed in range(8):
        out = follow(both, (0.3, 0.3), 0.6, seed=seed)
        passed = (1.2 + VehicleRiskCore(both).half_length) / 0.3 + both["VEHICLE_RISK"]["HOLD"] + 0.2
        assert all(level < 3 for t, d, level in out if t > passed and d / 0.3 > 1.6), seed


def test_following_car_that_stops_is_cleared(cfg):
    """뒤차가 멈추면 꼬리로 멈춘 것을 알 수 있으므로, 앞차가 지나간 뒤 경고가 꺼진다."""
    for seed in range(8):
        out = follow(cfg, (0.3, 0.3), 0.1, stop=0.6, duration=12, seed=seed)
        assert all(level == 0 for t, _, level in out if t > 9.5), seed


def test_partly_boxed_following_car_is_not_used(cfg):
    """박스가 뒤차를 일부만 담으면 꼬리가 앞차와 겹치는 곳을 가리킨다. 그 위치로 새 차를 만들지 않는다."""
    core = VehicleRiskCore(cfg)
    core.on_line_state(messages.make_line_state(True, "front", 0.04, 0.0, t=0.0), 0.0)
    for i in range(20):
        t = i / 15
        obj = car_detection((-1.0 + 0.2 * t, LANE1 - ROBOT[1]), cfg)
        obj["bbox"][0] -= 15        # 왼쪽으로 조금 넓은 박스
        core.on_detections(messages.make_detections("rear", [obj], t=t), t)
    assert [track.by_tail for track in core.tracks] == [False]


@pytest.mark.parametrize("cam_yaw", [-3, 0, 1.6, 3])
def test_tail_gives_front_of_car(cfg, cam_yaw):
    """박스 왼쪽 끝과 차 길이로 구한 앞면 위치. 앞면이 화면을 벗어나도, 로봇이나 카메라가 틀어져 있어도 맞는다."""
    cfg = {**cfg, "REAR_CAM_YAW_DEG": cam_yaw}
    core = VehicleRiskCore(cfg)
    for offset in (0.04, 0.1):
        core.on_line_state(messages.make_line_state(True, "front", offset, 0.0, t=0.0), 0.0)
        for x in (-1.2, -0.6, -0.3):
            obj = car_detection((x, core._line_y_at(x) + core.lane_width / 2), cfg)
            assert core._x_from_tail(obj) == pytest.approx(x, abs=0.05)
    yaw = 0.05
    core.on_line_state(messages.make_line_state(True, "front", 0.04, yaw, t=1.0), 1.0)
    tail = -1.6             # 기울어진 1차로의 차 옆면 위에 있는 꼬리
    side = core._line_y_at(tail) + (core.lane_width - VEHICLE_WIDTH) / 2
    direction = math.atan(side / (core.cam_x - tail)) + math.radians(cam_yaw)
    u = IMAGE_W / 2 * (1 + math.tan(direction) / core.cam_tan)
    box = messages.make_object("car", 0.8, [u, 90, 640, 200], [-0.8, 0.4])
    assert core._x_from_tail(box) == pytest.approx(tail + VEHICLE_LENGTH, abs=0.03)
