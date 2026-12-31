"""3D 화면의 조작과 표시가 시뮬레이터의 값과 맞는지 (창을 띄우지 않고 확인)."""
import math
import time

import pytest
import yaml
from panda3d.core import Point2, Point3

import messages
from config import load_config
from sim.core import Sim
from sim.teleop import screen_to_robot
from sim.calib import homography, image_size
from sim.world import Vehicle
from sim.view3d import GREEN, ORANGE, PHOTOS, SIDE, VIEWS, WINDOW_RATIO, View3D, led_name


@pytest.fixture(scope="module")
def view():
    cfg = load_config()
    cfg["PORTS"] = {k: v + 3000 for k, v in cfg["PORTS"].items()}
    sim = Sim(cfg)
    v = View3D(sim, offscreen=True)
    yield v
    v.close()
    sim.close()


@pytest.fixture(autouse=True)
def reset(view):
    w = view.sim.world
    w.x, w.y, w.yaw = 1.4, -0.123, 0.0
    for o, (x, y) in zip(w.workers, view.cfg["SIM"]["WORKERS"]):
        o.x, o.y, o.heading, o.held = x, y, 0.0, False
    view.set_view("전체")
    view.draw()


def project(view, x, y, z, cam=None, lens=None):
    """트랙 위의 점이 화면 어디에 보이는가 (-1~1). 안 보이면 None."""
    out = Point2()
    p = (cam or view.base.cam).getRelativePoint(view.render, Point3(x, y, z))
    return tuple(out) if (lens or view.base.camLens).project(p, out) else None


@pytest.mark.parametrize("name", VIEWS)
def test_drag_worker_in_every_view(view, name):
    w = view.sim.world
    for o in w.workers[1:]:     # 다른 사람이 앞을 가리지 않게
        o.x -= 1.0
    w.workers[0].x, w.workers[0].y = 1.75, -0.2
    view.set_view(name)
    view.draw()
    view.grab(*project(view, 1.75, -0.2, 0.15))
    assert view.drag and view.drag[0] is w.workers[0] and w.workers[0].held
    z = view.drag[1]
    dx, dy = view.drag[2:]
    view.drag_to(*project(view, 1.70 - dx, -0.30 - dy, z))
    assert (w.workers[0].x, w.workers[0].y) == (pytest.approx(1.70, abs=1e-3), pytest.approx(-0.30, abs=1e-3))
    view._release()
    assert not w.workers[0].held


def test_figure_walks_on_screen(view, monkeypatch):
    """3D 인형: 걸으면 팔다리가 움직이고 가는 쪽을 보며, 멈추면 바로 선다."""
    assert len(view.workers) == 7
    node = view._worker(0.29, 2)
    monkeypatch.setattr(view, "workers", [*view.workers[:2], node, *view.workers[3:]])
    o = view.sim.world.workers[2]
    legs = [n for n, _ in node.getPythonTag("limbs")]
    o.heading, seen = math.pi / 2, []
    for _ in range(40):
        o.walked += 0.005
        view.draw()
        seen.append(legs[0].getR())
    assert max(seen) > 15 and min(seen) < -15
    assert node.getH() == pytest.approx(90) and legs[0].getR() == pytest.approx(-legs[2].getR())
    for _ in range(40):
        view.draw()
    assert all(abs(n.getR()) < 0.1 for n in legs)
    node.removeNode()


def test_photos_on_both_sides_of_paper_box(view):
    """접은 A4 상자(폭 2칸, 두께 1칸)의 앞뒷면에 사진이 붙어 바닥에 서 있고, 사람의 가운데가 작업자의 위치다."""
    cell = 0.297 / 8
    photos = yaml.safe_load((PHOTOS / "photos.yaml").read_text(encoding="utf-8"))
    for o, node, p in zip(view.sim.world.workers, view.workers, photos):
        assert 0.22 < p["height"] < 0.30
        lo, hi = node.getPythonTag("box").getTightBounds(view.render)
        assert tuple(hi - lo) == pytest.approx((cell, 2 * cell, 0.21), abs=1e-3)
        assert tuple((lo + hi) / 2) == pytest.approx((o.x, o.y, 0.105), abs=1e-3)
        for side, card in zip((-1, 1), node.getPythonTag("cards"), strict=True):
            lo, hi = card.getTightBounds(view.render)
            assert (lo.z, hi.z) == (pytest.approx(0, abs=1e-4), pytest.approx(p["height"], abs=1e-4))
            assert (lo.x, hi.x) == (pytest.approx(o.x + side * cell / 2, abs=1e-3),) * 2
            left, right = hi.y - p["person"][0] * p["width"], hi.y - p["person"][2] * p["width"]
            assert (left + right) / 2 == pytest.approx(o.y, abs=1e-3)


def test_box_is_replaced_by_lying_photo_from_above(view):
    """위에서 볼 때만 상자 대신 눕힌 사진. 로봇 카메라에는 늘 서 있는 상자만 보인다."""
    main, robot = view.base.cam.node().getCameraMask(), view.pips["front"].getCamera().node().getCameraMask()
    for name, above in (("위", True), ("전체", False)):
        view.set_view(name)
        view.draw()
        for node in view.workers:
            stand, lying = node.getPythonTag("views")
            assert (stand.isHidden(main), lying.isHidden(main)) == (above, not above)
            assert not stand.isHidden(robot) and lying.isHidden(robot)


def test_space_and_button_toggle_movement(view):
    on = view.sim.crowd.moving
    view.base.messenger.send("space")
    assert view.sim.crowd.moving is not on
    view.button["작업자 움직임"].commandFunc(None)
    assert view.sim.crowd.moving is on


def test_click_on_floor_grabs_nothing(view):
    view.grab(*project(view, 0.5, 0.3, 0))
    assert view.drag is None


@pytest.mark.parametrize("name", ["전체", "위"])
def test_whole_track_and_start_workers_fit(view, name):
    view.set_view(name)
    view.draw()
    for x in (0, view.cfg["TRACK_LENGTH"]):
        for y in (-0.6, 0.6):
            assert project(view, x, y, 0), (x, y)
    crowd = view.sim.crowd
    spots = [(o.x, o.y) for o in view.sim.world.workers]
    for x, y in spots + [(x, y) for x in crowd.x_range for y in crowd.y_range]:     # 걸어갈 수 있는 끝까지
        assert project(view, x, y, 0) and project(view, x, y, 0.295), (x, y)


def test_arrow_keys_follow_screen_direction(view):
    k = view.cfg["KEYBOARD_CMD"]
    assert view.command_for(0, 0, 0) == (0, 0, 0)
    assert view.command_for(1, 0, 0) == (k["VX_FORWARD"], 0, 0)       # 전체 시점: 오른쪽 = 앞
    assert view.command_for(0, 1, 0) == (0, k["VY"], 0)
    view.set_view("로봇 뒤")
    assert view.command_for(0, 1, 0) == (0, k["VY"], 0)               # 누르는 중에는 그대로
    view.command_for(0, 0, 0)
    assert view.command_for(0, 1, 0) == (k["VX_FORWARD"], 0, 0)       # 로봇 뒤 시점: 위 = 앞
    assert view.command_for(0, -1, 1) == (-k["VX_BACKWARD"], 0, k["WZ"])
    assert view.command_for(-1, 0, 0) == (0, k["VY"], 0)              # 왼쪽 = 로봇 왼쪽


@pytest.mark.parametrize("quarter", range(-1, 5))
def test_screen_to_robot_matches_camera(view, quarter):
    """화살표로 움직인 방향이 실제로 화면에서 그 방향인가."""
    view.azimuth, view.tilt, view.dist, view.follow = quarter * 90, 45, 2.0, False
    view.draw()
    for right, up in ((1, 0), (0, 1)):
        fx, fy = screen_to_robot(right, up, quarter)
        x = view.cfg["TRACK_LENGTH"] / 2        # 화면 가운데
        a, b = project(view, x, 0, 0), project(view, x + 0.1 * fx, 0.1 * fy, 0)
        d = (b[0] - a[0], b[1] - a[1])
        assert d[0] * right + d[1] * up > 0.02 and abs(d[0] * up + d[1] * right) < 1e-3


@pytest.mark.parametrize("name, sign", [("front", 1), ("rear", -1)])
def test_robot_camera_view_matches_detections_fov(view, name, sign):
    """작은 화면의 좌우 끝이 detections의 화각과 같은가."""
    w = view.sim.world
    cam = view.pips[name].getCamera()
    cam_x, _, half = w.cameras[name]
    gap = 0.04 if name == "front" else 0.02     # 전방은 옆으로도 기울어 높이에 따라 끝이 조금 다르다
    for off, seen in ((-gap, True), (gap, False)):
        for side in (1, -1):
            a = half + off
            turn = math.radians(view.cfg[name.upper() + "_CAM_YAW_DEG"])       # 틀어져 달린 각도
            rx, ry = cam_x + sign * 0.5 * math.cos(turn + side * a), sign * 0.5 * math.sin(turn + side * a)
            x, y = w.to_track(rx, ry)
            assert w.in_view(name, rx, ry) is seen
            # 카메라가 기울어도 광축 높이에서는 좌우 끝이 같다
            z = cam.getZ(view.render) + math.tan(math.radians(cam.getP())) * 0.5 * math.cos(a)
            p = project(view, x, y, z, cam, cam.node().getLens())
            assert (p is not None) is seen


def test_mark_and_beam_show_sensor_values(view):
    w = view.sim.world
    w.x = 1.0
    w.workers[0].x, w.workers[0].y = 1.45, -0.123      # 로봇 앞
    w.workers[1].x, w.workers[1].y = 1.00, -0.40       # 로봇 오른쪽 (사각지대)
    view.draw()
    marks = [n.getPythonTag("mark").getColor() for n in view.workers]
    assert tuple(marks[0]) == pytest.approx(GREEN, abs=0.01) and tuple(marks[1]) != pytest.approx(GREEN, abs=0.01)
    us = w.ultrasonic(0)
    assert view.beams["front"].getSx() == pytest.approx(us["front"])
    assert view.beams["right"].getSx() == pytest.approx(us["right"])
    right = view.beam_texts["right"].node()
    assert right.getText() == f"우측 {us['right'] * 100:.1f}cm"     # 로봇 옆에 거리가 숫자로 나온다
    w.x = 0.2       # 오른쪽에 아무도 없는 곳
    view.draw()
    assert right.getText() == "우측 없음"


def test_hidden_worker_has_orange_mark(view):
    w = view.sim.world
    w.x = 1.0
    w.workers[0].x, w.workers[0].y = 1.45, -0.123
    w.workers[1].x, w.workers[1].y = 1.65, -0.123
    view.draw()
    marks = [tuple(n.getPythonTag("mark").getColor()) for n in view.workers]
    assert marks[0] == pytest.approx(GREEN, abs=0.01) and marks[1] == pytest.approx(ORANGE, abs=0.01)


def test_robot_model_size_and_pose(view):
    view.sim.world.yaw = 0.5
    view.draw()
    assert view.robot.getH() == pytest.approx(math.degrees(0.5))
    view.sim.world.yaw = 0
    view.sensor_root.detachNode()
    view.glow.detachNode()
    view.draw()
    lo, hi = view.robot.getTightBounds()
    view.sensor_root.reparentTo(view.robot)
    view.glow.reparentTo(view.robot)
    c = view.cfg
    assert hi.x - lo.x == pytest.approx(c["ROBOT_LENGTH"], abs=0.0015)
    assert hi.y - lo.y == pytest.approx(c["ROBOT_WIDTH"], abs=0.0015)
    top = max(view.v["ROBOT_HEIGHT"], c["REAR_CAM_Z"] + 0.012, c["FRONT_CAM_Z"] + 0.0175)      # 두 카메라 기판의 위쪽 끝
    assert hi.z == pytest.approx(top, abs=0.001) and lo.z == pytest.approx(0, abs=0.0015)


def test_events_and_buttons(view):
    send = view.base.messenger.send
    view.buttons[1].commandFunc(None)
    assert view.tilt == VIEWS["위"][1]
    view.toggle_sensors()
    assert view.sensor_root.isHidden()
    view.toggle_sensors()
    d = view.dist
    send("wheel_up")
    assert view.dist < d
    view.orbit_by(0, -5)
    assert view.tilt <= 89.5
    assert view.handle_events()
    send("escape")
    assert not view.handle_events()
    view.running = True


def test_worker_height_is_real_height_over_scale(view):
    for i, real in enumerate(view.v["WORKER_REAL_HEIGHTS"]):
        node = view._worker(real / 5.95, i)
        mark = node.getPythonTag("mark")
        mark.detachNode()
        lo, hi = node.getTightBounds()
        mark.reparentTo(node)
        assert (hi.z - lo.z) * 5.95 == pytest.approx(real, abs=0.01)
        assert 0.45 < (hi.y - lo.y) * 5.95 < 0.60       # 팔을 포함한 폭
        node.removeNode()


def test_front_camera_position(view):
    """렌즈가 로봇 맨 앞(도면), 폭 중앙. 높이는 보정값에 맞춘 근사값."""
    cam = view.pips["front"].getCamera()
    assert tuple(cam.getPos(view.robot)) == pytest.approx((0.20874 / 2, 0, view.cfg["FRONT_CAM_Z"]), abs=1e-4)


def test_boards(view):
    for b in view.boards:
        lo, hi = b.getTightBounds()
        assert (hi.x - lo.x, hi.y - lo.y) == (pytest.approx(0.9, abs=1e-3), pytest.approx(0.6, abs=1e-3))
    assert len(view.boards) == 6
    ends = [f(b.getTightBounds()[i].x for b in view.boards) for i, f in ((0, min), (1, max))]
    assert ends == pytest.approx([0, view.cfg["TRACK_LENGTH"]], abs=1e-3)


def test_leds_on_screen(view):
    n = len(view.leds)
    assert n == view.cfg["BOARD"]["LED_COUNT"]
    view._show_leds([(255, 255, 0)] * n)
    assert tuple(view.leds[0].getColor()) == (1, 1, 0, 1) and not view.glow.isHidden()
    assert led_name((255, 255, 0)) == "노랑" and led_name((0, 0, 0)) == "꺼짐"
    view._show_leds([(0, 0, 0)] * n)
    assert view.glow.isHidden()


def test_vehicle_button_key_and_drag(view):
    traffic, cars, send = view.sim.traffic, view.sim.world.vehicles, view.base.messenger.send
    send("v")
    send("v")
    view.draw()
    v = cars[0]
    assert len(cars) == 1 and view.button["차량 출발"]["text"] == "차량 대기 1"
    v.x = 0.9
    traffic.step(1e-6)
    v.now, v.speed, cars[1].now, cars[1].speed = 0.31, 0.31, 0.2, 0.4
    view.draw()
    view.grab(*project(view, 0.6, v.y, 0.2))
    assert view.drag and view.drag[0] is v and v.held
    z, dx, dy = view.drag[1:]
    view.drag_to(*project(view, 1.1 - dx, 0.25 - dy, z))
    dist, other = view.dist, cars[1].speed
    send("wheel_up")
    view.draw()
    assert v.speed == pytest.approx(0.35) and cars[1].speed == other and view.dist == dist      # 잡은 차만 빨라진다
    assert view.cars[0][1].node().getText().startswith("차속 7.5 km/h")
    v.speed = 0.31
    assert (v.x, v.y) == (pytest.approx(1.1, abs=1e-3), pytest.approx(0.25, abs=1e-3))
    view._release()
    assert not v.held and len(cars) == 2 and view.button["차량 출발"]["text"] == "차량 출발"
    view.draw()
    shown = [label.node().getText() for car, label in view.cars if not car.isHidden()]
    assert shown == ["6.6 km/h", "4.3 km/h 앞차 따라감"]
    label, mask = view.cars[0][1], view.pips["rear"].getCamera().node().getCameraMask()
    assert (label.node().getDrawControlMask() & mask) == mask and (label.node().getDrawShowMask() & mask).isZero()
    send("b")
    traffic.step(0.1)
    view.draw()
    assert view.cars[0][1].node().getText() == "멈춤"
    send("b")
    view.button["차량 연속"].commandFunc(None)
    assert traffic.auto and traffic.moving
    send("n")
    assert not traffic.auto
    cars.clear()
    view.draw()
    assert all(car.isHidden() for car, _ in view.cars)


def test_track_legend_stays_in_main_view(view):
    """추적 안내 글이 오른쪽 로봇 카메라 화면을 덮지 않는다."""
    width = view.base.getAspectRatio() * 2
    assert 0.04 + view.track_info[1].textNode.getWidth() * 0.036 < width * (1 - SIDE)


def test_risk_text_shows_real_road_speed(view):
    """접근 속도를 실제 도로로 환산해 보인다. 없거나 0으로 나눌 때는 뺀다. 글은 창을 넘지 않는다."""
    sim, saved = view.sim, view.sim.risk
    sim.traffic.add()
    car = sim.world.vehicles[-1]
    car.x, car.now = 0.5, 0.30

    def text(level, ttc, distance):
        sim.risk = time.monotonic(), messages.make_vehicle_risk(level, ttc, distance, 1)
        return sim.risk_text()
    try:
        assert text(2, 1.6, 0.48).startswith("차량 경고 2단계  TTC 1.6초  6.4 km/h  (실제 ")
        assert "km/h" not in text(0, None, None) + text(3, 0.0, 0.0) + text(3, 1.0, 0.0)
        assert "21.4 km/h" in text(3, 0.5, 0.5)
        view.draw()
        node = view.info[6]
        assert "\n(실제 " in node.getText()
        assert node.getPos()[0] + node.textNode.getWidth() * node.getScale()[0] < view.base.getAspectRatio()
    finally:
        sim.risk = saved
        sim.world.vehicles.remove(car)


def test_speed_buttons_and_keys(view):
    traffic, send = view.sim.traffic, view.base.messenger.send
    view.draw()
    assert traffic.speed is None and view.speed_text.getText() == "차속 무작위"
    send("]")           # 무작위 범위의 가운데에서 시작한다
    view.button["차속 +"].commandFunc(None)
    view.draw()
    assert traffic.speed == pytest.approx(0.35) and view.speed_text.getText() == "차속 7.5 km/h"
    send("[")
    view.button["차속 -"].commandFunc(None)
    assert traffic.speed == pytest.approx(0.25)
    send("m")
    view.draw()
    assert traffic.speed is None and view.speed_text.getText() == "차속 무작위"


def test_vehicle_box_has_photo_on_each_side(view):
    """앞면은 앞 범퍼 위치, 오른쪽 면은 2차로 쪽. 뒷면에서는 사진이 보이지 않는다."""
    v = Vehicle(0.8, 0.30, view.car_size[0], view.car_size[1], 0.3)
    view.sim.world.vehicles.append(v)
    view.draw()
    car = view.cars[0][0]
    x1, x2, y1, y2 = v.box
    faces = {n: car.find(f"**/{n}").getTightBounds(view.render) for n in ("front", "right", "left")}
    for name, want in (("front", (x2, x2, y1, y2)), ("right", (x1, x2, y1, y1)), ("left", (x1, x2, y2, y2))):
        lo, hi = faces[name]
        assert (lo.x, hi.x, lo.y, hi.y) == pytest.approx(want, abs=1e-4)
        assert (lo.z, hi.z) == pytest.approx((0, view.car_size[2]), abs=1e-4)
    for name, out in (("front", (1, 0, 0)), ("right", (0, -1, 0)), ("left", (0, 1, 0))):
        normal = view.render.getRelativeVector(car.find(f"**/{name}"), (0, -1, 0))     # 카드의 앞면은 -y
        assert tuple(normal) == pytest.approx(out, abs=1e-4)
    view.sim.world.vehicles.clear()


def test_change_worker_count_on_screen(view):
    crowd, keep = view.sim.crowd, view.workers[0]
    view.button["작업자 -"].commandFunc(None)
    view.base.messenger.send("-")
    gone = view.workers[-1]
    view.draw()
    assert len(view.workers) == len(crowd.people) == 5 and view.workers[0] is keep and gone.isEmpty()
    assert "작업자 5명" in view.info[5].getText()
    view.button["작업자 +"].commandFunc(None)
    for _ in range(4):
        view.base.messenger.send("+")
    view.draw()
    assert len(view.workers) == 7
    for o, node in zip(view.sim.world.workers, view.workers):
        assert (node.getX(), node.getY()) == (pytest.approx(o.x), pytest.approx(o.y))


def test_shows_mode_target_and_goal(view):
    sim = view.sim
    view.draw()
    assert view.goal_mark.isHidden() and view.target_mark.isHidden() and "고리" in view.info[4].getText()
    try:
        sim.plans = True            # follower만 켠 경우: 방향키는 그대로 쓴다
        view.draw()
        assert view.info[4].getText() == "follower 끊김"
        sim._remember("follow_goal", messages.make_follow_goal(3, "nearest", [0.1, -0.05], 0.45))
        sim._remember("workers", messages.make_workers([messages.make_worker(3, 0.4, -0.2, 0, 0, 0.3, "observe", True)], None))
        view.draw()
        assert view.info[4].getText() == "대상 3번 nearest"
        for node, p in ((view.goal_mark, (0.1, -0.05)), (view.target_mark, (0.4 + sim.cfg["FRONT_CAM_X"], -0.2))):      # 작업자의 x는 렌즈 아래에서 잰다
            assert not node.isHidden() and (node.getX(), node.getY()) == pytest.approx(sim.world.to_track(*p), abs=1e-5)
        sim.auto = True             # behavior_manager도 켠 경우
        sim._remember("state", messages.make_state("follow_nearest", "forward", 3))
        assert sim.mode_text() == "상태 follow_nearest  대상 3번 nearest"
        sim._remember("follow_goal", messages.make_follow_goal(None, None, None, None))
        view.draw()
        assert view.goal_mark.isHidden() and view.target_mark.isHidden() and "대상 없음" in view.info[4].getText()
    finally:
        sim.auto, sim.plans, sim.shown = False, False, {}


def test_drag_and_turn_robot(view, monkeypatch):
    """로봇도 마우스로 옮기고, 잡은 채 휠을 돌리면 방향이 바뀐다. 이동량은 놓은 자리부터 다시 잰다."""
    w = view.sim.world
    for o in w.workers:
        o.x -= 1.5
    view.set_view("위")
    view.draw()
    view.grab(*project(view, w.x, w.y, 0.1))
    assert view.drag and view.drag[0] is w
    z, (dx, dy) = view.drag[1], view.drag[2:]
    view.drag_to(*project(view, 0.50 - dx, -0.20 - dy, z))
    assert (w.x, w.y) == (pytest.approx(0.50, abs=1e-3), pytest.approx(-0.20, abs=1e-3))
    dist = view.dist
    view._zoom(0.9)
    assert w.yaw == pytest.approx(math.radians(5)) and view.dist == dist
    view._release()
    w.move_robot(0.1, 0, 0, 1)
    assert w.moved() == pytest.approx((0.1, 0, 0))
    view._zoom(0.9)
    assert view.dist < dist and w.yaw == pytest.approx(math.radians(5))
    monkeypatch.setattr(view.sim, "movable", False)     # motor가 odom을 계산할 때는 옮기지 않는다
    assert view.pick(*project(view, w.x, w.y, 0.1)) is None


def test_line_color(view):
    assert view.line_color == "red" and view.lines[0].getColor()[1] < 0.2
    view.base.messenger.send("l")
    assert view.line_color == "yellow" and view.lines[0].getColor()[1] > 0.5
    view.base.messenger.send("l")
    assert view.line_color == "red"


@pytest.mark.parametrize("name, side", [("front", 1), ("rear", -1)])
def test_calibration_matches_camera(view, name, side):
    """보정값으로 바꾼 바닥 위치가 가상 카메라의 실제 렌즈와 맞는다."""
    c, w = view.cfg, view.sim.world
    view.draw()
    H, cam = homography(c, name), view.pips[name].getCamera()
    for forward, right in ((0.4, 0.0), (0.7, 0.2), (1.5, -0.4)):
        p = w.to_track(w.cameras[name][0] + side * forward, -side * right)
        x, y = project(view, *p, 0.0, cam, cam.node().getLens())
        width, height = image_size(c, name)
        q = H @ ((x + 1) / 2 * width - 0.5, (1 - y) / 2 * height - 0.5, 1)
        assert q[:2] / q[2] == pytest.approx((right, forward), abs=2e-3)


def shown_labels(view):
    return [n[4].node().getText() for n in view.track_nodes if not n[0].isHidden()]


def test_track_labels(view):
    """추적 결과는 추적기가 말한 자리에 나온다. 구간은 색, 예측은 흐림, 막을 대상은 테두리."""
    sim, w = view.sim, view.sim.world
    view.draw()
    assert view.track_info[0].isHidden() and shown_labels(view) == []
    try:
        sim.tracking = True
        view.draw()
        assert view.track_info[0].getText() == "추적 끊김"
        t = time.monotonic()
        sim.poses.extend([(t - 0.2, w.x - 0.1, w.y, 0.0), (t, w.x, w.y, 0.0)])     # 0.2초 전에는 0.1 m 뒤에 있었다
        people = [messages.make_worker(3, 0.4, -0.2, 0, 0, 0.12, "block", True, "still", 0.7,
                                       {"to_line": 0.61, "away": 0.09, "along": 0.1, "still": 0.2}),
                  messages.make_worker(5, 0.2, -0.3, 0, 0, 0.44, "approach", False, "to_line", 0.69, time_to_line=2.34),
                  messages.make_worker(6, -0.5, -0.4, 0, 0, 0.52, "observe", True, time_to_line=None)]
        sim._remember("workers", messages.make_workers(people, None, t=t - 0.2))
        sim._remember("state", messages.make_state("block", "forward", 3))
        view.draw()
        assert shown_labels(view) == ["대상 3번\nx +0.40  y -0.20\n라인 0.12m\n라인 쪽 60%  멀어짐 10%\n라인 따라 10%  멈춤 20%\n20cm 안 진입 높음",
                                      "5번 예측\nx +0.20  y -0.30\n라인 0.44m  2.3초 뒤 도달  라인 쪽\n20cm 안 진입 보통",
                                      "6번\nx -0.50  y -0.40\n라인 0.52m"]       # 새 키를 안 보내는 추적기
        assert view.track_info[0].getText() == "추적 3명 (예측 1명)  대상 3번"
        (root, spot, edge, _, _), lost, _ = view.track_nodes[:3]
        assert (root.getX(), root.getY()) == pytest.approx((w.x - 0.1 + sim.cfg["FRONT_CAM_X"] + 0.4, w.y - 0.2), abs=1e-5)
        assert not edge.isHidden() and lost[2].isHidden()
        assert spot.getColor()[3] > 0.8 and lost[1].getColor()[3] < 0.5
        view.base.messenger.send("t")
        view.draw()
        assert shown_labels(view) == [] and view.track_info[0].isHidden()
        view.track_button.commandFunc(None)
        sim._remember("workers", messages.make_workers(people[:1], None))
        sim.shown["state"] = time.monotonic() - 1, sim.shown["state"][1]     # state가 끊기면 대상도 지운다
        assert sim.track_text() == "추적 1명"
        sim._remember("state", messages.make_state("patrol", "forward", None))
        view.draw()
        assert shown_labels(view) == ["3번\nx +0.40  y -0.20\n라인 0.12m\n라인 쪽 60%  멀어짐 10%\n라인 따라 10%  멈춤 20%\n20cm 안 진입 높음"] and view.track_nodes[0][2].isHidden()
        sim._remember("workers", {"t": time.monotonic(), "workers": [{"id": 1}], "target_id": None})     # 틀린 형식
        assert sim.track_text() == "추적 1명"
        sim.shown["tracks"] = time.monotonic() - 1, sim.shown["tracks"][1]
        view.draw()
        assert shown_labels(view) == [] and view.track_info[0].getText() == "추적 끊김"
    finally:
        sim.tracking, sim.shown, view.show_tracks = False, {}, True
        sim.poses.clear()


def test_tracked_cones(view):
    """추적된 라바콘은 렌즈 기준 좌표를 트랙으로 바꾼 자리에 주황 테두리와 이름표로 나오고, 작업자 표시와 함께 꺼진다."""
    sim, w = view.sim, view.sim.world

    def shown():
        return [n[4].node().getText() for n in view.cone_marks if not n[0].isHidden()]
    try:
        sim.tracking = True
        cones = [messages.make_cone(1, 0.62, -0.18, True), messages.make_cone(2, -0.4, -0.3, False)]
        sim._remember("workers", messages.make_workers([], None, cones=cones))
        view.draw()
        assert shown() == ["라바콘 1번\nx +0.62  y -0.18", "라바콘 2번 예측\nx -0.40  y -0.30"]
        (root, _, edge, _, label), lost = view.cone_marks[:2]
        assert (root.getX(), root.getY()) == pytest.approx((w.x + sim.cfg["FRONT_CAM_X"] + 0.62, w.y - 0.18), abs=1e-5)
        assert tuple(edge.getColor())[:3] == pytest.approx(ORANGE[:3])
        assert edge.getColor()[3] > 0.8 and lost[2].getColor()[3] < 0.5 and label.getZ() < 0.25
        view.base.messenger.send("t")
        view.draw()
        assert shown() == []
        view.base.messenger.send("t")
        view.draw()
        assert len(shown()) == 2
        sim.shown["cones"] = time.monotonic() - 1, sim.shown["cones"][1]     # 추적이 끊김
        view.draw()
        assert shown() == []
        sim._remember("workers", messages.make_workers([], None, cones=cones))
        sim._remember("workers", messages.make_workers([], None))       # cones를 안 보내는 추적기
        view.draw()
        assert shown() == []
    finally:
        sim.tracking, sim.shown, view.show_tracks = False, {}, True


def test_overlapping_labels_are_spread(view):
    """두 사람이 앞뒤로 서면 뒤쪽 이름표가 올라가고, 떨어지면 다시 내려온다."""
    sim = view.sim
    try:
        sim.tracking = True

        def heights(x):
            for _ in range(40):
                sim._remember("workers", messages.make_workers(
                    [messages.make_worker(i, a, y, 0, 0, 0.4, "observe", True, "still", 0.5) for i, a, y in ((1, 0, -0.4), (2, x, -0.3))], None))
                view.draw()
            return [n[4].getZ() for n in view.track_nodes[:2]]
        near, far = heights(0.02)
        assert far > near + 0.05
        near, far = heights(0.6)
        assert far == pytest.approx(near, abs=0.01)
    finally:
        sim.tracking, sim.shown = False, {}


@pytest.mark.parametrize("name", ["front", "rear"])
def test_track_labels_not_in_robot_cameras(view, name):
    """로봇 카메라에 찍히면 YOLO 결과가 달라진다."""
    view.draw()
    view.toggle_tracks()
    view.toggle_tracks()
    node = view._track_node()
    mask = view.pips[name].getCamera().node().getCameraMask()
    assert all((n.node().getDrawControlMask() & mask) == mask and (n.node().getDrawShowMask() & mask).isZero()
               for n in (node[0],))
    node[0].removeNode()


@pytest.fixture
def aim(view):
    """카메라를 (좌우, 위아래) 도로 돌리고 끝까지 돈 화면을 그린다."""
    w = view.sim.world

    def to(pan, tilt):
        w.turn_camera(math.radians(pan), math.radians(tilt))
        w.move_camera(10)
        view.draw()
    yield to
    w.home_camera()
    w.move_camera(10)
    view.draw()


@pytest.mark.parametrize("pan, tilt", [(0, 0), (30, 0), (-60, -20), (90, -30), (20, 10)])
def test_turned_camera_picture_matches_fov(view, aim, pan, tilt):
    """어느 각도에서든 영상에 보이는 바닥, 화각 판정, 바닥의 파란 표시가 같다."""
    w = view.sim.world
    aim(pan, tilt)
    cam = view.pips["front"].getCamera()
    corners = w.camera_footprint(20.0)
    count = 0
    for i in range(-20, 21):
        for j in range(-20, 21):
            rx, ry = i * 0.073 + 0.011, j * 0.073 + 0.007
            shot = project(view, *w.to_track(rx, ry), 0.0, cam, cam.node().getLens())
            inside = shot is not None and max(map(abs, shot)) <= 1
            assert w.in_view("front", rx, ry) is inside, (rx, ry, shot)
            sides = [(b[0] - a[0]) * (ry - a[1]) - (b[1] - a[1]) * (rx - a[0]) for a, b in zip(corners, corners[1:] + corners[:1])]
            assert (bool(corners) and min(sides) >= 0) is inside
            count += inside
    assert count > 20


def test_camera_model_follows_lens(view, aim):
    """로봇 모형의 렌즈가 실제 카메라 위치에 붙어 같이 돈다."""
    w, head = view.sim.world, view.robot.getPythonTag("camera-head")
    arm = view.cfg["FRONT_CAM_X"] - view.cfg["SIM"]["CAMERA_MOUNT"]["PIVOT_X"]
    for pan, tilt in ((0, 0), (40, -30), (-90, 20)):
        aim(pan, tilt)
        lens = view.robot.getRelativePoint(head, Point3(arm, 0, 0))
        assert tuple(lens) == pytest.approx(w.camera_pose("front")[:3], abs=1e-5)


def test_turn_camera_with_keys_and_mouse(view, aim):
    w, send = view.sim.world, view.base.messenger.send
    home, wide = (view.cfg["FRONT_CAM_YAW_DEG"], view.cfg["FRONT_CAM_PITCH_DEG"]), view.cfg["FRONT_FOV_DEG"]
    send("a")
    send("a-repeat")
    send("s")
    w.move_camera(10)
    view.draw()
    assert (math.degrees(w.pan), math.degrees(w.tilt)) == pytest.approx((home[0] + 10, home[1] - 5))
    assert f"좌우 {round(home[0] + 10):+d}°  위아래 {round(home[1] - 5):+d}°" in view.aim_text.getText()
    send("c")
    w.move_camera(10)
    assert not w.camera_turned
    left, right, bottom, top = view.pips["front"].getDimensions()
    spot = view.pip_spot(left + right - 1, bottom + top - 1)
    assert spot == pytest.approx((0.5, 0.5))
    view.aim = spot
    view.drag_camera((0.75, 0.4))       # 오른쪽 아래로 끌면 오른쪽 아래를 본다
    w.move_camera(10)
    assert (math.degrees(w.pan), math.degrees(w.tilt)) == pytest.approx((home[0] - wide / 4, home[1] - wide * 0.75 / 10))
    view._release()
    assert view.aim is None


def test_cones_on_screen(view):
    cones, c = view.sim.world.cones, view.cfg["SIM"]["CONE"]
    cones.clear()
    view.button["라바콘 +"].commandFunc(None)
    view.base.messenger.send("o")
    view.draw()
    assert len(cones) == 2 and view.cone_text.getText() == "2개"
    low, high = view.cone_nodes[0].getTightBounds(view.render)
    assert tuple(high - low) == pytest.approx((c["BASE"], c["BASE"], c["HEIGHT"]), abs=1e-4)
    o = cones[0]
    assert ((low.x + high.x) / 2, (low.y + high.y) / 2, low.z) == pytest.approx((o.x, o.y, 0), abs=1e-4)
    o.x, o.y = 0.3, 0.2         # 앞에 아무도 없는 곳
    view.draw()
    view.grab(*project(view, 0.3, 0.2, 0.06))
    assert view.drag and view.drag[0] is o and o.held
    z, dx, dy = view.drag[1:]
    view.drag_to(*project(view, 0.5 - dx, 0.3 - dy, z))
    assert (o.x, o.y) == pytest.approx((0.5, 0.3), abs=1e-3)
    view._release()
    view.base.messenger.send("p")
    view.button["라바콘 -"].commandFunc(None)
    view.draw()
    assert not cones and not o.held and all(n.isHidden() for n in view.cone_nodes)


def test_reset_button_and_key(view):
    """버튼과 H 키: 끌고 있던 것을 놓고 장면을 되돌린다. 로봇의 위치와 시점은 그대로."""
    sim, w = view.sim, view.sim.world
    people, bodies = list(sim.crowd.people), list(w.workers)
    try:
        sim.crowd.remove()      # 시험 화면에는 이미 최대 인원이 서 있다
        for press in (lambda: view.button["초기화"].commandFunc(None), lambda: view.base.messenger.send("h")):
            assert sim.cones.add() and sim.traffic.add() and sim.crowd.add()
            w.place_robot(1.0, -0.3, 0.5)
            view.drag = (w.workers[-1], 0, 0, 0)
            w.workers[-1].held = True
            view.set_view("위")
            view.draw()
            camera = view.base.camera.getPos()
            press()
            view.draw()
            assert (w.x, w.y, w.yaw) == (1.0, -0.3, 0.5) and not w.cones and not w.vehicles and view.drag is None
            assert len(view.workers) == len(w.workers) == view.cfg["SIM"]["CROWD"]["START_COUNT"][0]
            assert view.base.camera.getPos() == camera
    finally:
        sim.crowd.people[:], w.workers[:] = people, bodies


def test_home_button_and_key_move_only_the_robot(view):
    sim, w = view.sim, view.sim.world
    assert sim.cones.add() and sim.traffic.add()
    cones, cars, people = list(w.cones), list(w.vehicles), list(w.workers)
    try:
        for press in (lambda: view.button["로봇 위치 초기화"].commandFunc(None), lambda: view.base.messenger.send("r")):
            w.place_robot(1.0, -0.3, 0.5)
            press()
            assert (w.x, w.yaw) == (view.cfg["START_X"], 0) and w.moved() == (0, 0, 0)
            assert (w.cones, w.vehicles, w.workers) == (cones, cars, people)
        w.place_robot(1.0, -0.3, 0.5)
        sim.movable = sim.can_home = False          # 다시 켤 수 없는 motor가 있을 때
        view.home_robot()
        assert (w.x, w.y, w.yaw) == (1.0, -0.3, 0.5)
    finally:
        sim.movable = sim.can_home = True
        w.home_robot()
        w.cones.clear()
        sim.traffic.reset()


def test_buttons_do_not_overlap(view):
    boxes = [(b.getPos()[0] + b["frameSize"][0], b.getPos()[0] + b["frameSize"][1], round(b.getPos()[2], 3)) for b in view.buttons]
    for z in {b[2] for b in boxes}:
        row = sorted(b for b in boxes if b[2] == z)
        assert all(a[1] < b[0] for a, b in zip(row, row[1:]))
        assert row[-1][1] < 2 * WINDOW_RATIO      # 창의 오른쪽 끝
    assert 0.04 + view.help_text.textNode.getWidth() * view.help_text.getScale()[0] < 2 * WINDOW_RATIO


def test_yolo_button_is_off_without_a_program_that_uses_it(view):
    """시뮬레이터가 탐지를 대신할 때는 모델을 쓰지 않는다."""
    view.next_yolo()
    assert view.sim.board is None and view.yolo_button["text"] == "YOLO 안 씀"
