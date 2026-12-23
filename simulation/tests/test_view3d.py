"""3D 화면의 조작과 표시가 시뮬레이터의 값과 맞는지 (창을 띄우지 않고 확인)."""
import math

import pytest
import yaml
from panda3d.core import Point2, Point3

import messages
from config import load_config
from sim.core import Sim
from sim.teleop import screen_to_robot
from sim.calib import homography
from sim.view3d import GREEN, ORANGE, PHOTOS, VIEWS, View3D, led_name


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


def test_photo_stands_at_worker_position(view):
    """사진은 바닥에 서 있고, 도로 방향으로 정면이며, 사람의 가운데가 작업자의 위치다."""
    photos = yaml.safe_load((PHOTOS / "photos.yaml").read_text(encoding="utf-8"))
    for o, node, p in zip(view.sim.world.workers, view.workers, photos):
        assert 0.22 < p["height"] < 0.30
        lo, hi = node.getPythonTag("cards")[0].getTightBounds(view.render)
        assert (lo.z, hi.z) == (pytest.approx(0, abs=1e-4), pytest.approx(p["height"], abs=1e-4))
        assert (lo.x, hi.x) == (pytest.approx(o.x, abs=1e-4),) * 2
        left, right = hi.y - p["person"][0] * p["width"], hi.y - p["person"][2] * p["width"]
        assert (left + right) / 2 == pytest.approx(o.y, abs=1e-3)


def test_space_and_button_toggle_movement(view):
    on = view.sim.crowd.moving
    view.base.messenger.send("space")
    assert view.sim.crowd.moving is not on
    view.buttons[-1].commandFunc(None)
    assert view.sim.crowd.moving is on


def test_click_on_floor_grabs_nothing(view):
    view.grab(*project(view, 0.5, 0.3, 0))
    assert view.drag is None


@pytest.mark.parametrize("name", ["전체", "위"])
def test_whole_track_and_start_workers_fit(view, name):
    view.set_view(name)
    view.draw()
    for x in (0, 1.8):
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
        a, b = project(view, 0.9, 0, 0), project(view, 0.9 + 0.1 * fx, 0.1 * fy, 0)
        d = (b[0] - a[0], b[1] - a[1])
        assert d[0] * right + d[1] * up > 0.02 and abs(d[0] * up + d[1] * right) < 1e-3


@pytest.mark.parametrize("name, sign", [("front", 1), ("rear", -1)])
def test_robot_camera_view_matches_detections_fov(view, name, sign):
    """작은 화면의 좌우 끝이 detections의 화각과 같은가."""
    w = view.sim.world
    cam = view.pips[name].getCamera()
    cam_x, _, half = w.cameras[name]
    for off, seen in ((-0.02, True), (0.02, False)):
        for side in (1, -1):
            a = half + off
            rx, ry = cam_x + sign * 0.5 * math.cos(a), side * 0.5 * math.sin(a)
            x, y = w.to_track(rx, ry)
            assert w.in_view(name, rx, ry) is seen
            # 카메라가 기울어도 광축 높이에서는 좌우 끝이 같다
            z = cam.getZ(view.render) + math.tan(math.radians(cam.getP())) * 0.5 * math.cos(a)
            p = project(view, x, y, z, cam, cam.node().getLens())
            assert (p is not None) is seen


def test_mark_and_beam_show_sensor_values(view):
    w = view.sim.world
    w.workers[0].x, w.workers[0].y = 1.75, -0.123      # 로봇 앞
    w.workers[1].x, w.workers[1].y = 1.40, -0.40       # 로봇 오른쪽 (사각지대)
    view.draw()
    marks = [n.getPythonTag("mark").getColor() for n in view.workers]
    assert tuple(marks[0]) == pytest.approx(GREEN, abs=0.01) and tuple(marks[1]) != pytest.approx(GREEN, abs=0.01)
    us = w.ultrasonic(0)
    assert view.beams["front"].getSx() == pytest.approx(us["front"])
    assert view.beams["right"].getSx() == pytest.approx(us["right"])


def test_hidden_worker_has_orange_mark(view):
    w = view.sim.world
    w.workers[0].x, w.workers[0].y = 1.62, -0.123
    w.workers[1].x, w.workers[1].y = 1.76, -0.123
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
    assert hi.z == pytest.approx(view.v["ROBOT_HEIGHT"], abs=0.001) and lo.z == pytest.approx(0, abs=0.0015)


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


def test_front_camera_matches_drawing(view):
    """도면: 렌즈가 로봇 맨 앞, 바닥에서 약 102.5 mm, 폭 중앙."""
    cam = view.pips["front"].getCamera()
    assert tuple(cam.getPos(view.robot)) == pytest.approx((0.20874 / 2, 0, 0.1025), abs=1e-4)


def test_boards(view):
    for b in view.boards:
        lo, hi = b.getTightBounds()
        assert (hi.x - lo.x, hi.y - lo.y) == (pytest.approx(0.9, abs=1e-3), pytest.approx(0.6, abs=1e-3))
    assert len(view.boards) == 4


def test_leds_on_screen(view):
    n = len(view.leds)
    assert n == view.cfg["BOARD"]["LED_COUNT"]
    view._show_leds([(255, 255, 0)] * n)
    assert tuple(view.leds[0].getColor()) == (1, 1, 0, 1) and not view.glow.isHidden()
    assert led_name((255, 255, 0)) == "노랑" and led_name((0, 0, 0)) == "꺼짐"
    view._show_leds([(0, 0, 0)] * n)
    assert view.glow.isHidden()


def test_vehicle_button_key_and_drag(view):
    v = view.sim.world.vehicle
    view.draw()
    assert view.car.isHidden()
    view.base.messenger.send("v")
    view.draw()
    assert v.on and v.moving and not view.car.isHidden() and view.buttons[-2]["text"] == "차량 정지"
    v.x = 0.9
    view.draw()
    view.grab(*project(view, 0.6, v.y, 0.2))
    assert view.drag and view.drag[0] is v and v.held
    z, dx, dy = view.drag[1:]
    view.drag_to(*project(view, 1.1 - dx, 0.25 - dy, z))
    assert (v.x, v.y) == (pytest.approx(1.1, abs=1e-3), pytest.approx(0.25, abs=1e-3))
    view._release()
    view.buttons[-2].commandFunc(None)
    assert not v.held and not v.moving
    v.on = False


def test_vehicle_box_has_photo_on_each_side(view):
    """앞면은 앞 범퍼 위치, 오른쪽 면은 로봇이 있는 2차로 쪽. 뒷면에서는 사진이 보이지 않는다."""
    v = view.sim.world.vehicle
    v.on, v.x, v.y = True, 0.8, 0.30
    view.draw()
    x1, x2, y1, y2 = v.box
    faces = {n: view.car.find(f"**/{n}").getTightBounds(view.render) for n in ("front", "right", "left")}
    for name, want in (("front", (x2, x2, y1, y2)), ("right", (x1, x2, y1, y1)), ("left", (x1, x2, y2, y2))):
        lo, hi = faces[name]
        assert (lo.x, hi.x, lo.y, hi.y) == pytest.approx(want, abs=1e-4)
        assert (lo.z, hi.z) == pytest.approx((0, view.car_size[2]), abs=1e-4)
    for name, out in (("front", (1, 0, 0)), ("right", (0, -1, 0)), ("left", (0, 1, 0))):
        normal = view.render.getRelativeVector(view.car.find(f"**/{name}"), (0, -1, 0))     # 카드의 앞면은 -y
        assert tuple(normal) == pytest.approx(out, abs=1e-4)
    v.on = False


def test_change_worker_count_on_screen(view):
    crowd, keep = view.sim.crowd, view.workers[0]
    view.buttons[-4].commandFunc(None)
    view.base.messenger.send("-")
    gone = view.workers[-1]
    view.draw()
    assert len(view.workers) == len(crowd.people) == 5 and view.workers[0] is keep and gone.isEmpty()
    assert "작업자 5명" in view.info[5].getText()
    view.buttons[-3].commandFunc(None)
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
        for node, p in ((view.goal_mark, (0.1, -0.05)), (view.target_mark, (0.4, -0.2))):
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
    assert view.line_color == "red"
    view.base.messenger.send("l")
    assert view.line_color == "yellow" and view.lines[0].getColor()[1] > 0.5
    view.base.messenger.send("l")
    assert view.line_color == "red" and view.lines[0].getColor()[1] < 0.2


@pytest.mark.parametrize("name, side", [("front", 1), ("rear", -1)])
def test_calibration_matches_camera(view, name, side):
    """보정값으로 바꾼 바닥 위치가 가상 카메라의 실제 렌즈와 맞는다."""
    c, w = view.cfg, view.sim.world
    view.draw()
    H, cam = homography(c, name), view.pips[name].getCamera()
    for forward, right in ((0.4, 0.0), (0.7, 0.2), (1.5, -0.4)):
        p = w.to_track(w.cameras[name][0] + side * forward, -side * right)
        x, y = project(view, *p, 0.0, cam, cam.node().getLens())
        width, height = c["CAMERA"]["WIDTH"], c["CAMERA"]["HEIGHT"]
        q = H @ ((x + 1) / 2 * width - 0.5, (1 - y) / 2 * height - 0.5, 1)
        assert q[:2] / q[2] == pytest.approx((right, forward), abs=2e-3)
