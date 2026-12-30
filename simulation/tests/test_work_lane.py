"""WORK_LANE이 1일 때: 로봇, 작업자, 라바콘은 1차로에, 차량은 2차로에 나온다."""
import math

import pytest

from config import load_config
from motor.drive import Drive
from sim.cones import Cones
from sim.crowd import Crowd
from sim.traffic import Traffic
from sim.world import World, work_strip
from vehicle_risk.core import VehicleRiskCore


def make(lane, seed=1, **crowd):
    cfg = load_config()
    cfg["WORK_LANE"] = lane
    cfg["SIM"]["CROWD"].update({"SEED": seed, "MOVE": True, "START_COUNT": [7, 7], **crowd})
    cfg["SIM"]["CONE"]["SEED"] = seed
    return World(cfg)


def inside(world, y, r=0.0):
    low, high = work_strip(world.cfg)
    return low + r - 1e-9 <= y <= high - r + 1e-9


def test_everything_is_mirrored():
    one, two = make(1), make(2)
    assert (one.x, one.y, one.yaw) == (two.x, -two.y, two.yaw) and one.y > 0
    assert [(o.x, o.y) for o in one.workers] == [(o.x, -o.y) for o in two.workers]
    placed = []
    for w in (one, two):
        crowd, traffic = Crowd(w), Traffic(w)
        crowd.spawn()
        cones = Cones(crowd)
        while cones.add():
            pass
        assert traffic.add()
        placed.append(([(o.x, o.y) for o in w.workers], [(o.x, o.y) for o in w.cones], [(v.x, v.y) for v in w.vehicles]))
    for a, b in zip(*placed):
        assert len(a) == len(b) and all(p == pytest.approx((q[0], -q[1])) for p, q in zip(a, b))
    assert one.vehicles[0].y < 0 and all(inside(one, o.y, 0.04) for o in one.workers + one.cones)


def test_line_state_is_measured_from_left_side():
    w, c = make(1), load_config()
    for direction in ("forward", "backward"):
        m = w.line_state(direction, 1.0)
        assert m["valid"] and m["offset"] == pytest.approx(-(c["LINE_MARGIN"] + c["ROBOT_WIDTH"]))


@pytest.mark.parametrize("seed", range(4))
def test_workers_stay_in_lane_1_and_approach_the_line(seed):
    w = make(1, seed, APPROACH_CHANCE=0.5)
    w.x = -5.0          # 로봇이 길을 막지 않게
    crowd = Crowd(w)
    crowd.spawn()
    closest = math.inf
    for _ in range(30 * 90):
        crowd.step(1 / 30)
        assert all(crowd.outside_zone(o.x, o.y) <= 1e-9 for o in w.workers)
        closest = min(closest, min(o.y for o in w.workers))
    assert closest == pytest.approx(crowd.y_near, abs=2e-3) and crowd.y_near > 0


def test_cross_in_lane_1():
    w = make(1, APPROACH_CHANCE=0, START_COUNT=[2, 2])
    w.x = -5.0
    crowd = Crowd(w)
    crowd.spawn()
    crowd.people[0].body.y = crowd.y_near       # 라인 앞에 있던 자리는 평소 일하는 곳으로 물린다
    assert crowd.cross()
    assert all(p.goal[1] >= crowd.y_work - 1e-9 for p in crowd.people)


@pytest.mark.parametrize("lane", (1, 2))
@pytest.mark.parametrize("speed", (0.3, 0.5))
def test_vehicle_risk_warns_for_the_other_lane(lane, speed):
    """시뮬레이터의 line_state와 detections로 vehicle_risk가 3단계까지 켠다. 작업 차로의 차에는 켜지 않는다."""
    for same_lane in (False, True):
        w = make(lane)
        w.workers.clear()
        core, traffic, t, levels = VehicleRiskCore(w.cfg), Traffic(w), 100.0, set()
        traffic.speed = speed
        assert traffic.add()
        if same_lane:
            w.vehicles[0].y *= -1
        while w.vehicles and w.vehicles[0].x < w.x - w.cfg["ROBOT_LENGTH"] / 2:
            traffic.step(1 / 30)
            t += 1 / 30
            core.on_line_state(w.line_state("backward", t), t)
            core.on_detections(w.detections("rear", t), t)
            levels.add((core.update(t) or {"level": 0})["level"])
        assert levels == {0} if same_lane else 3 in levels


@pytest.mark.parametrize("lane", (1, 2))
def test_motor_starts_where_the_robot_stands(lane):
    w = make(lane)
    d = Drive(w.cfg)
    assert (d.x, d.y, d.yaw) == pytest.approx((w.x, w.y, w.yaw))


def test_wrong_lane_is_an_error():
    with pytest.raises(RuntimeError, match="WORK_LANE"):
        make(3)
    with pytest.raises(RuntimeError, match="WORK_LANE"):
        Drive({**load_config(), "WORK_LANE": 3})
