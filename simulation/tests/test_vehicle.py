"""1차로 차량: 움직임, 탐지, 가림, 초음파와 vehicle_risk의 경고 시점."""
import math

import pytest

import messages
from config import load_config
from sim.world import World, ray_box
from vehicle_risk.core import VehicleRiskCore


@pytest.fixture
def world():
    w = World(load_config())
    for o in w.workers:
        o.x, o.y = w.x, -8.0        # 모든 센서 밖
    return w


def place(w, x, y=None):
    w.vehicle.on, w.vehicle.x = True, x
    if y is not None:
        w.vehicle.y = y


def test_drive_stop_and_leave(world):
    v = world.vehicle
    assert not v.on and world.vehicle_ttc() is None
    world.move_vehicle(1.0)
    assert v.x == world.cfg["SIM"]["VEHICLE"]["START_X"]
    world.drive_vehicle()
    world.move_vehicle(1.0)
    assert v.x == pytest.approx(0.3)
    gap = world.x - world.cfg["ROBOT_LENGTH"] / 2 - 0.3
    assert world.vehicle_ttc() == pytest.approx(gap / 0.3)
    world.drive_vehicle()
    world.move_vehicle(1.0)
    assert v.x == pytest.approx(0.3) and world.vehicle_ttc() is None
    world.drive_vehicle()
    v.held = True
    world.move_vehicle(1.0)
    assert v.x == pytest.approx(0.3)
    v.held = False
    for _ in range(80):
        world.move_vehicle(0.1)
        if not v.on:
            break
    assert not v.on and not v.moving
    world.drive_vehicle()
    assert v.on and v.x == world.cfg["SIM"]["VEHICLE"]["START_X"]


def test_vehicle_is_inside_lane_1(world):
    _, _, low, high = world.vehicle.box
    assert low > world.cfg["LINE_WIDTH"] and high < world.cfg["LINE_WIDTH"] + world.cfg["LANE_WIDTH"]


def test_rear_camera_reports_front_of_car(world):
    place(world, 0.1)
    objects = world.detections("rear", 1.0)["objects"]
    assert [o["cls"] for o in objects] == ["car"]
    assert objects[0]["ground"] == pytest.approx(world.to_robot(0.1, world.vehicle.y))
    assert messages.validate("detections", world.detections("rear", 1.0)) == []
    assert world.detections("front", 1.0)["objects"] == []
    place(world, 0.8)               # 옆에 가까이 오면 후방 화각을 벗어난다
    assert world.detections("rear", 1.0)["objects"] == []


def test_front_camera_reports_back_after_passing(world):
    place(world, world.x + 0.4 + world.vehicle.length)
    assert world.detections("front", 1.0)["objects"][0]["ground"] == pytest.approx(world.to_robot(world.x + 0.4, world.vehicle.y))


def test_worker_and_car_hide_each_other(world):
    place(world, 0.1)
    o, (rx, ry) = world.workers[0], world.to_robot(0.1, world.vehicle.y)
    o.x, o.y = world.to_track(-0.9 + 0.0, ry * 0.9 / -rx)
    world.vehicle.width = 0.06      # 차가 넓어 사람 하나로는 다 가려지지 않으므로 좁혀서 확인
    world.vehicle.length = 0.01
    assert "car" not in [k["cls"] for k in world.detections("rear", 1.0)["objects"]]
    world.vehicle.length, world.vehicle.width = 0.76, 0.30
    o.x, o.y = world.to_track(-2.2, ry * 2.2 / -rx)      # 차 뒤에 선 사람
    assert world.sight("rear")[0] == pytest.approx(0.0, abs=1e-6)
    world.cfg["SIM"]["OCCLUSION"] = False
    assert world.sight("rear")[0] == 1.0


def test_ultrasonic_sees_car_in_front(world):
    place(world, world.x + 0.5 + world.vehicle.length, world.y)
    us = world.ultrasonic(1.0)
    assert us["front"] == pytest.approx(0.5 - world.cfg["FRONT_US_X"], abs=1e-3) and us["right"] is None


def test_ray_box():
    assert ray_box((0, 0), (1, 0), (2, 3, -1, 1)) == 2
    assert ray_box((0, 0), (-1, 0), (2, 3, -1, 1)) is None
    assert ray_box((0, 5), (1, 0), (2, 3, -1, 1)) is None
    assert ray_box((2.5, 0), (1, 0), (2, 3, -1, 1)) == 0
    k = math.sqrt(0.5)
    assert ray_box((0, 0, 1), (k, 0, -k), (0.5, 2, -1, 1, 0, 0.2)) == pytest.approx(0.8 / k)


@pytest.mark.parametrize("speed", [0.2, 0.3, 0.5])
def test_warning_rises_as_car_approaches(world, speed):
    """참 위치로 만든 탐지를 넣으면 단계가 1, 2, 3으로 올라가고, 지나가면 꺼진다."""
    core, t, first, dt, late = VehicleRiskCore(world.cfg), 100.0, {}, 1 / 30, []
    world.vehicle.speed = speed
    world.drive_vehicle()
    for k in range(int(5 / speed / dt)):
        t += dt
        world.move_vehicle(dt)
        core.on_line_state(world.line_state("forward", t), t)
        if k % 2:
            late.append(world.detections("rear", t))
        if late and late[0]["t"] <= t - world.cfg["PI"]["DETECT_LATENCY"]:
            core.on_detections(late.pop(0), t)
        risk = core.update(t)
        if risk:
            assert messages.validate("vehicle_risk", risk) == []
            ttc = world.vehicle_ttc()
            if ttc is not None:
                first.setdefault(risk["level"], ttc)
    assert risk["level"] == 0
    assert first[2] == pytest.approx(2.0, abs=0.2) and first[3] == pytest.approx(1.0, abs=0.2) if speed < 0.5 else 3 in first
