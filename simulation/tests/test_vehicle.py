"""1차로 차량: 움직임, 여러 대, 탐지, 가림, 초음파와 vehicle_risk의 경고 시점."""
import math

import pytest

import messages
from config import load_config
from sim.traffic import Traffic
from sim.world import Vehicle, World, ray_box
from vehicle_risk.core import VehicleRiskCore


@pytest.fixture
def world():
    w = World(load_config())
    w.place_robot(1.575, w.y, 0.0)      # 뒤에 차량이 보일 만큼 도로가 남은 곳
    for o in w.workers:
        o.x, o.y = w.x, -8.0        # 모든 센서 밖
    return w


def place(w, x, y=None, speed=0.3):
    """앞 범퍼가 x인 차량을 더한다."""
    c = w.cfg["SIM"]["VEHICLE"]
    v = Vehicle(x, c["LANE_Y"] if y is None else y, c["LENGTH"], c["WIDTH"], speed)
    w.vehicles.append(v)
    return v


def run(traffic, seconds, each=lambda: None, dt=1 / 30):
    for _ in range(round(seconds / dt)):
        traffic.step(dt)
        each()


def test_drive_stop_and_leave(world):
    t, start = Traffic(world), world.cfg["SIM"]["VEHICLE"]["START_X"]
    run(t, 1)
    assert world.vehicles == [] and world.vehicle_ttc() is None
    assert t.add()
    v = world.vehicles[0]
    assert v.x == start
    v.speed = 0.3
    run(t, 1)
    assert v.x == pytest.approx(start + 0.3)
    assert world.vehicle_ttc() == pytest.approx((world.x - world.cfg["ROBOT_LENGTH"] / 2 - v.x) / 0.3)
    t.toggle_moving()
    run(t, 1)
    assert v.x == pytest.approx(start + 0.3) and world.vehicle_ttc() is None
    t.toggle_moving()
    v.held = True
    run(t, 1)
    assert v.x == pytest.approx(start + 0.3)
    v.held = False
    run(t, (world.cfg["TRACK_LENGTH"] + v.length - v.x) / 0.3 + 0.2)       # 트랙을 다 지나갈 때까지
    assert world.vehicles == [] and t.add()


def test_first_car_is_seen_behind_the_start_position():
    """로봇은 도로 맨 뒤에서 시작하고, 막 나온 차는 그 뒤에서 후방 카메라에 보인다."""
    w = World(load_config())
    w.workers.clear()
    rear = w.x - w.cfg["ROBOT_LENGTH"] / 2
    assert 0 <= rear < 0.02
    t = Traffic(w)
    assert t.add()
    run(t, 0.1)
    assert [o["cls"] for o in w.detections("rear", 1.0)["objects"]] == ["car"]
    assert rear - w.vehicles[0].x > 1.3


def test_vehicle_is_inside_lane_1(world):
    _, _, low, high = place(world, 0.5).box
    assert low > world.cfg["LINE_WIDTH"] and high < world.cfg["LINE_WIDTH"] + world.cfg["LANE_WIDTH"]


def test_cars_come_with_different_speeds_and_never_touch(world):
    """계속 오게 하면 속도가 저마다 다르고, 추월하거나 겹치지 않으며, 최대 대수를 넘지 않는다."""
    c = world.cfg["SIM"]["VEHICLE"]
    c["SEED"], c["INTERVAL"] = 3, [0.2, 2.0]
    t, seen, slowed = Traffic(world), {}, []

    def check():
        cars = world.vehicles
        seen.update((id(v), v) for v in cars)
        assert len(cars) + t.waiting <= c["MAX_COUNT"]
        for front, back in zip(cars, cars[1:]):         # 들어온 순서 = 앞에서부터
            assert front.box[0] - back.x >= c["GAP"] - 1e-9
        assert all(0 <= v.now <= v.speed for v in cars)
        slowed.extend(v for v in cars if v.now < v.speed - 0.01)
    t.toggle_auto()
    run(t, 90, check)
    speeds = [v.speed for v in seen.values()]
    assert len(speeds) >= 8 and all(c["SPEED"][0] <= s <= c["SPEED"][1] for s in speeds)
    assert max(speeds) - min(speeds) > 0.15 and slowed
    t.toggle_auto()
    run(t, 40)
    assert world.vehicles == [] and t.waiting == 0


def test_seed_repeats_the_same_cars():
    def speeds():
        cfg = load_config()
        cfg["SIM"]["VEHICLE"]["SEED"] = 7
        w, out = World(cfg), {}
        t = Traffic(w)
        t.toggle_auto()
        run(t, 20, lambda: out.update((id(v), v) for v in w.vehicles))
        return [v.speed for v in out.values()]
    assert speeds() == speeds()


def test_speed_can_be_set(world):
    """정한 속도는 달리는 차와 다음 차에 모두 적용된다. 무작위로 돌려도 나온 차는 그대로다."""
    t, c = Traffic(world), world.cfg["SIM"]["VEHICLE"]
    t.add()
    car = world.vehicles[0]
    t.change_speed(1)
    assert t.speed == car.speed == 0.3
    t.change_speed(1)
    assert t.speed == car.speed == 0.35
    run(t, 1)
    assert car.now == 0.35
    car.x = 1.5
    t.add()
    assert world.vehicles[1].speed == 0.35
    t.change_car(car, -2)
    assert (car.speed, world.vehicles[1].speed, t.speed) == (0.25, 0.35, 0.35)
    t.random_speed()
    assert (car.speed, world.vehicles[1].speed, t.speed) == (0.25, 0.35, None)
    for by, end in ((100, 1), (-100, 0)):
        t.change_speed(0)
        t.change_speed(by)
        assert t.speed == c["SPEED_LIMIT"][end]


def test_speed_from_config():
    cfg = load_config()
    cfg["SIM"]["VEHICLE"]["SPEED_SET"] = 0.4
    w = World(cfg)
    t = Traffic(w)
    t.add()
    assert w.vehicles[0].speed == 0.4


def test_next_car_waits_until_entrance_is_free(world):
    t = Traffic(world)
    assert [t.add() for _ in range(4)] == [True, True, True, False]
    assert len(world.vehicles) == 1 and t.waiting == 2
    c = world.cfg["SIM"]["VEHICLE"]
    world.vehicles[0].x = c["START_X"] + c["LENGTH"] + c["GAP"] + 0.01
    t.step(0.001)
    assert len(world.vehicles) == 2 and t.waiting == 1


def test_fast_car_follows_slow_car(world):
    t, slow, fast = Traffic(world), place(world, 0.9, speed=0.15), place(world, 0.0, speed=0.5)
    run(t, 4)
    assert fast.now == pytest.approx(0.15, abs=0.01) and slow.now == 0.15
    assert slow.box[0] - fast.x == pytest.approx(world.cfg["SIM"]["VEHICLE"]["GAP"], abs=0.01)
    slow.y = -0.3       # 손으로 옆으로 치우면 다시 제 속도로 달린다
    run(t, 0.1)
    assert fast.now == 0.5


def test_true_ttc_is_the_first_car_to_arrive(world):
    rear = world.x - world.cfg["ROBOT_LENGTH"] / 2
    near, far = place(world, rear - 0.6), place(world, rear - 1.0)
    near.now, far.now = 0.1, 0.5
    assert world.vehicle_ttc() == pytest.approx(2.0)
    far.now = 0.0
    assert world.vehicle_ttc() == pytest.approx(6.0)
    near.x = rear + 0.1
    assert world.vehicle_ttc() is None


def test_car_behind_another_is_hidden(world):
    """후방 카메라에는 앞차만 보이고, 앞차가 지나가면 뒤차가 보인다."""
    front, back = place(world, 0.1), place(world, -0.6)
    assert [o["ground"] for o in world.detections("rear", 1.0)["objects"]] == [pytest.approx(world.to_robot(0.1, front.y))]
    world.vehicles.remove(front)
    assert [o["ground"] for o in world.detections("rear", 1.0)["objects"]] == [pytest.approx(world.to_robot(-0.6, back.y))]


def test_rear_camera_reports_front_of_car(world):
    v = place(world, 0.1)
    objects = world.detections("rear", 1.0)["objects"]
    assert [o["cls"] for o in objects] == ["car"]
    assert objects[0]["ground"] == pytest.approx(world.to_robot(0.1, v.y))
    assert messages.validate("detections", world.detections("rear", 1.0)) == []
    assert world.detections("front", 1.0)["objects"] == []
    v.x = world.x - 0.325           # 옆에 가까이 오면 후방 화각을 벗어난다
    assert world.detections("rear", 1.0)["objects"] == []


def test_front_camera_reports_back_after_passing(world):
    v = place(world, world.x + 1.2 + world.cfg["SIM"]["VEHICLE"]["LENGTH"])     # 전방 카메라가 좁아 이만큼 멀어져야 보인다
    assert world.detections("front", 1.0)["objects"][0]["ground"] == pytest.approx(world.to_robot(world.x + 1.2, v.y))


def test_worker_and_car_hide_each_other(world):
    v = place(world, 0.1)
    o, (rx, ry) = world.workers[0], world.to_robot(0.1, v.y)
    o.x, o.y = world.to_track(-0.9 + 0.0, ry * 0.9 / -rx)
    v.width = 0.06      # 차가 넓어 사람 하나로는 다 가려지지 않으므로 좁혀서 확인
    v.length = 0.01
    assert "car" not in [k["cls"] for k in world.detections("rear", 1.0)["objects"]]
    v.length, v.width = 0.76, 0.30
    o.x, o.y = world.to_track(-2.2, ry * 2.2 / -rx)      # 차 뒤에 선 사람
    assert world.sight("rear")[0] == pytest.approx(0.0, abs=1e-6)
    world.cfg["SIM"]["OCCLUSION"] = False
    assert world.sight("rear")[0] == 1.0


def test_ultrasonic_sees_car_in_front(world):
    place(world, world.x + 0.5 + world.cfg["SIM"]["VEHICLE"]["LENGTH"], world.y)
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
    traffic = Traffic(world)
    place(world, world.cfg["SIM"]["VEHICLE"]["START_X"], speed=speed)
    for k in range(int(5 / speed / dt)):
        t += dt
        traffic.step(dt)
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
