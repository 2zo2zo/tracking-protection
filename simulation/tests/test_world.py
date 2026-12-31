"""시뮬레이터의 좌표·센서 계산."""
import math

import pytest

from config import load_config
from sim.core import Sim
from sim.world import Worker, World, line_strips

near = pytest.approx
DEEP, WIDE = 0.297 / 8, 0.297 / 8 * 2      # 작업자 모형(접은 A4)의 두께와 폭


@pytest.fixture
def world():
    w = World(load_config())
    w.workers = []
    return w


def test_start_pose_keeps_line_margin(world):
    s = world.line_state("forward", 0)
    assert s["valid"] and s["camera"] == "front"
    assert s["offset"] == near(0.04) and s["angle"] == near(0)


def test_robot_axes(world):
    x, y = world.x, world.y
    world.move_robot(0.2, 0, 0, 1)
    assert (world.x, world.y) == (near(x + 0.2), near(y))
    world.move_robot(0, 0.03, 0, 1)      # 왼쪽 = 라인 쪽
    assert world.y == near(y + 0.03)
    assert world.line_state("forward", 0)["offset"] == near(0.01)


def test_rotated_transform_round_trip(world):
    world.yaw = 0.4
    assert world.to_robot(*world.to_track(0.3, -0.2)) == (near(0.3), near(-0.2))


@pytest.mark.parametrize("yaw", [0.3, -0.1])      # 오른쪽으로 더 틀어지면 전방 카메라에서 라인이 벗어난다
def test_design_line_control_converges(world, yaw):
    """설계서 제어식 vy = KP(offset - margin), wz = -KA*angle이 이 부호로 안정적인가."""
    world.yaw = yaw
    world.y -= 0.05
    for _ in range(300):
        s = world.line_state("forward", 0)
        world.move_robot(0, 2 * (s["offset"] - 0.04), -2 * s["angle"], 1 / 30)
    s = world.line_state("forward", 0)
    assert s["angle"] == near(0, abs=1e-3) and s["offset"] == near(0.04, abs=1e-3)


def test_backward_uses_rear_camera(world):
    assert world.line_state("backward", 0)["camera"] == "rear"


def test_line_lost_outside_view(world):
    world.y = -0.9
    s = world.line_state("forward", 0)
    assert (s["valid"], s["offset"], s["angle"]) == (False, None, None)


def test_worker_seen_by_the_right_camera(world):
    world.workers = [Worker(world.x + 0.4, world.y)]
    obj = world.detections("front", 0)["objects"][0]
    assert obj["ground"] == [near(0.4 - DEEP / 2), near(0)]      # 카메라 쪽 사진 면
    assert obj["cls"] == "person" and obj["bbox"] == [0, 0, 0, 0]
    assert world.detections("rear", 0)["objects"] == []
    world.workers = [Worker(world.x, world.y - 0.3)]     # 바로 옆 = 사각지대
    assert not world.visible_workers("front") and not world.visible_workers("rear")


def test_ultrasonic(world):
    u = world.ultrasonic(0)
    assert u["front"] is None and u["right"] is None
    world.workers = [Worker(world.x + world.cfg["FRONT_US_X"] + 0.14, world.y),
                     Worker(world.x + world.cfg["RIGHT_US_X"], world.y + world.cfg["RIGHT_US_Y"] - 0.12)]
    u = world.ultrasonic(0)
    assert u["front"] == near(0.14 - DEEP / 2) and u["right"] == near(0.12 - WIDE / 2)


def test_right_ultrasonic_needs_worker_right_beside(world):
    """우측 센서 앞의 옆면은 두께가 3.7 cm뿐이라, 앞뒤로 벗어나면 놓친다. 빔은 상자의 먼 모서리에서 가장 넓다."""
    x, y = world.to_track(world.cfg["RIGHT_US_X"], world.cfg["RIGHT_US_Y"])
    gap = 0.10
    reach = DEEP / 2 + (gap + WIDE) * math.tan(math.radians(world.cfg["SIM"]["ULTRASONIC_BEAM_DEG"] / 2))
    for off, seen in ((0, True), (reach - 0.003, True), (reach + 0.003, False), (-reach + 0.003, True), (-reach - 0.003, False)):
        world.workers = [Worker(x + off, y - gap - WIDE / 2)]
        assert (world.ultrasonic(0)["right"] is not None) is seen


@pytest.mark.parametrize("camera, sign, low, high, gap", [("front", 1, -1.6 - 24.9, -1.6 + 24.9, 2), ("rear", -1, -1.6 - 35.4, -1.6 + 35.4, 1)])
def test_fov_edges(world, camera, sign, low, high, gap):
    """전방은 오른쪽으로 1.6도 틀어져 달려 있어 오른쪽이 조금 더 넓게 보인다. 후방은 카메라가 보는 쪽에서 왼쪽으로 1.6도."""
    for deg, seen in ((high - gap, True), (high + gap, False), (low + gap, True), (low - gap, False)):
        a = math.radians(deg)
        p = world.to_track(world.cameras[camera][0] + sign * 0.5 * math.cos(a), 0.5 * math.sin(a))
        world.workers = [Worker(*p)]
        assert bool(world.visible_workers(camera)) is seen


def test_ultrasonic_beam_edge(world):
    front = world.x + world.cfg["FRONT_US_X"]
    world.workers = [Worker(front + 0.4, world.y + 0.4 * math.tan(math.radians(20)))]
    assert world.ultrasonic(0)["front"] is None


def test_six_boards_make_two_580mm_lanes():
    c = load_config()
    assert (3 * c["BOARD_LENGTH"], 2 * c["BOARD_WIDTH"]) == (near(c["TRACK_LENGTH"]), near(c["TRACK_WIDTH"]))
    s = line_strips(c)
    assert s == [(near(-0.60), near(-0.59)), (near(-0.01), near(0)), (near(0), near(0.01)), (near(0.59), near(0.60))]
    assert s[1][0] - s[0][1] == near(c["LANE_WIDTH"]) and s[3][0] - s[2][1] == near(c["LANE_WIDTH"])


def put(world, camera, *spots):
    """카메라에서 (거리, 각도(도))인 곳에 작업자를 놓는다."""
    cam_x, sign, _ = world.cameras[camera]
    world.workers = [Worker(*world.to_track(cam_x + sign * d * math.cos(math.radians(a)), d * math.sin(math.radians(a))))
                     for d, a in spots]


@pytest.mark.parametrize("camera", ["front", "rear"])
@pytest.mark.parametrize("order", [1, -1])
def test_person_behind_another_is_not_detected(world, camera, order):
    world.yaw = 0.3
    put(world, camera, *[(0.3, 5), (0.6, 5)][::order])
    assert world.sight(camera)[::order] == [1.0, pytest.approx(0)]
    got = world.detections(camera, 0)["objects"]
    assert len(got) == 1
    assert math.hypot(got[0]["ground"][0] - world.cameras[camera][0], got[0]["ground"][1]) == pytest.approx(0.3 - DEEP / 2, abs=3e-3)
    assert world.worker_marks()[::order] == ["seen", "hidden"]


def cover_angle(world, near, far, part):
    """far 거리 사람(0도)의 폭 중 part만큼 가리는 near 거리 사람의 각도(도)."""
    def edges(d, deg):
        x, y = d * math.cos(math.radians(deg)), d * math.sin(math.radians(deg))
        corners = [math.degrees(math.atan2(y + j * WIDE / 2, x + i * DEEP / 2)) for i in (1, -1) for j in (1, -1)]
        return min(corners), max(corners)

    low, high = edges(far, 0)
    a, b = 0.0, 60.0
    for _ in range(50):         # 가까운 사람의 오른쪽 끝이 (1 - part) 지점에 오는 각도
        mid = (a + b) / 2
        a, b = (mid, b) if edges(near, mid)[0] < high - part * (high - low) else (a, mid)
    return a


@pytest.mark.parametrize("part, seen", [(0.4, True), (0.6, False)])
def test_partly_hidden(world, part, seen):
    put(world, "front", (0.6, 0), (0.3, cover_angle(world, 0.3, 0.6, part)))
    assert world.sight("front")[0] == pytest.approx(1 - part)
    assert (world.worker_marks()[0] == "seen") is seen


def test_two_people_hide_together(world):
    a = cover_angle(world, 0.3, 0.6, 0.3)
    put(world, "front", (0.6, 0), (0.3, a), (0.3, -a))
    assert world.sight("front")[0] == pytest.approx(0.4) and world.worker_marks()[0] == "hidden"
    b = cover_angle(world, 0.4, 0.6, 0.3)       # 같은 쪽에서 겹쳐 가리면 두 번 세지 않는다
    put(world, "front", (0.6, 0), (0.3, a), (0.4, b))
    assert world.sight("front")[0] == pytest.approx(0.7)


def test_side_by_side_and_outside(world):
    put(world, "front", (0.4, 15), (0.4, -15), (0.5, 80))
    assert world.sight("front") == [1.0, 1.0, None]
    assert world.worker_marks() == ["seen", "seen", "out"]


def test_person_just_outside_view_can_hide(world):
    put(world, "front", (0.3, 26), (0.6, 22.5))
    assert world.sight("front") == [None, pytest.approx(0)]


def test_occlusion_switch(world):
    world.cfg["SIM"]["OCCLUSION"] = False
    put(world, "front", (0.3, 0), (0.6, 0))
    assert len(world.detections("front", 0)["objects"]) == 2 and world.worker_marks() == ["seen", "seen"]


def test_camera_mount_speed_and_limits():
    cfg = load_config()
    w, m = World(cfg), cfg["SIM"]["CAMERA_MOUNT"]
    w.turn_camera(9, 9)
    w.move_camera(0.1)
    home = cfg["FRONT_CAM_YAW_DEG"]
    assert math.degrees(w.pan) == pytest.approx(home + m["SPEED_DEG"] * 0.1)
    w.move_camera(10)
    assert (math.degrees(w.pan), math.degrees(w.tilt)) == pytest.approx((home + m["PAN_DEG"][1], m["TILT_DEG"][1]))


def test_turned_camera_changes_detections_and_line():
    """왼쪽을 보면 라인만, 오른쪽을 보면 오른쪽 작업자만 보인다. 탐지 위치는 로봇 좌표 그대로다."""
    w = World(load_config())
    del w.workers[1:]
    w.x, w.y = 0.9, -0.123
    w.workers[0].x, w.workers[0].y = w.to_track(0.07, -0.35)
    assert not w.detections("front", 0)["objects"] and w.line_state("forward", 0)["valid"]
    w.turn_camera(math.radians(-90))
    w.move_camera(10)
    found = w.detections("front", 0)["objects"]
    assert len(found) == 1 and found[0]["ground"] == pytest.approx([0.07, -0.35], abs=DEEP / 2)      # 옆면에서 카메라에 가장 가까운 곳
    assert not w.line_state("forward", 0)["valid"]
    assert w.worker_marks() == ["seen"]


@pytest.fixture
def sim():
    cfg = load_config()
    cfg["PORTS"] = {k: v + 6000 for k, v in cfg["PORTS"].items()}
    s = Sim(cfg)
    s.crowd.spawn()
    yield s
    s.close()


def mess_up(s):
    w = s.world
    w.move_robot(0.5, -0.05, 0.4, 1)
    w.turn_camera(pan=0.5)
    w.move_camera(1)
    for _ in range(3):
        assert s.crowd.add() and s.cones.add() and s.traffic.add()
    s.crowd.moving = False
    s.traffic.toggle_auto()
    s.traffic.toggle_moving()
    s.traffic.change_speed(2)
    s.risk_level = 3
    s.step(0.05)
    s.shown["tracks"] = s.shown["cones"] = 0, []


def test_reset_brings_back_the_first_scene(sim):
    w, c = sim.world, sim.cfg["SIM"]
    start = w.x, w.y, w.yaw
    mess_up(sim)
    moved = w.x, w.y, w.yaw
    assert moved != start and w.camera_turned and w.vehicles and sim.delayed
    sim.reset()
    w.move_camera(9)
    assert (w.x, w.y, w.yaw) == moved and not w.camera_turned        # 로봇은 그 자리에 있다
    w.home_robot()
    assert (w.x, w.y, w.yaw) == start and w.moved() == (0, 0, 0)
    assert c["CROWD"]["START_COUNT"][0] <= len(w.workers) == len(sim.crowd.people) <= c["CROWD"]["START_COUNT"][1]
    assert sim.crowd.moving == c["CROWD"]["MOVE"] and not w.cones and not w.vehicles
    t = sim.traffic
    assert (t.moving, t.auto, t.waiting, t.speed) == (True, False, 0, c["VEHICLE"]["SPEED_SET"])
    assert sim.risk_level == 0 and not sim.shown and not sim.delayed
    for _ in range(100):        # 되돌린 뒤에 저절로 나오는 것이 없다
        sim.step(0.05)
    assert not w.vehicles and not w.cones
    assert sim.crowd.add() and sim.cones.add() and sim.traffic.add()       # 버튼은 계속 된다


def test_reset_with_fixed_workers(sim):
    """START_COUNT가 null이면 WORKERS의 자리에 다시 선다."""
    sim.crowd.c["START_COUNT"] = None
    sim.crowd.add()
    sim.reset()
    assert [(o.x, o.y) for o in sim.world.workers] == [(x, sim.world.flip * y) for x, y in sim.cfg["SIM"]["WORKERS"]]
    assert [p.body for p in sim.crowd.people] == sim.world.workers


def test_reset_leaves_robot_when_motor_is_real(sim):
    sim.movable = False
    mess_up(sim)
    before = sim.world.x, sim.world.y, sim.world.yaw
    sim.reset()
    assert (sim.world.x, sim.world.y, sim.world.yaw) == before and not sim.world.vehicles
