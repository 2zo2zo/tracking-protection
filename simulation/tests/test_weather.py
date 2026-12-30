"""기상환경: 상태(sim/weather.py)와 그리기(sim/weather_view.py). 로봇 카메라 영상이 실제로 바뀌고, 맑음으로 돌아오면 처음과 같은지 본다."""
import math

import numpy as np
import pytest

from config import load_config
from sim.core import Sim
from sim.view3d import BUTTON, View3D
from sim.weather import CLEAR
from sim.world import Cone, Worker

CFG = load_config()
NAMES = ["맑음", "비", "야간", "안개", "눈", "눈길", "폭풍우", "토네이도", "운석"]


@pytest.fixture(scope="module")
def view():
    cfg = load_config()
    cfg["PORTS"] = {k: v + 7000 for k, v in cfg["PORTS"].items()}
    cfg["SIM"]["PARTS"]["PORT"] += 7000
    cfg["SIM"]["WEATHER"]["SEED"] = 1
    sim = Sim(cfg, parts_drive=True)
    v = View3D(sim, offscreen=True)
    sim.world.workers[:] = [Worker(2.05, -0.30), Worker(0.95, -0.33, look=1)]
    sim.crowd._enroll()
    sim.crowd.moving = False
    yield v
    v.close()
    sim.close()


@pytest.fixture(autouse=True)
def clear(request):
    yield
    if "view" in request.fixturenames:
        request.getfixturevalue("view").sim.weather.reset()


def shot(view, name="front", draws=4):
    """로봇 코드가 받는 영상."""
    for _ in range(draws):      # 영상은 다음 장면을 그릴 때 넘어온다
        for n in ("front", "rear"):
            view.sim.board.frame(n, 0)
        view.draw()
    _, h, w, data = view.sim.board.frames[name]
    return np.frombuffer(data, np.uint8).reshape(h, w, 3).astype(int)


def weather(name, seconds=0.0, seed=1, dt=0.05):
    cfg = load_config()
    cfg["PORTS"] = {k: v + 7000 for k, v in cfg["PORTS"].items()}
    cfg["SIM"]["WEATHER"]["SEED"] = seed
    from sim.weather import Weather
    from sim.world import World
    w = Weather(World(cfg))
    w.set(name)
    for _ in range(round(seconds / dt)):
        w.step(dt)
    return w


# ---- 상태 ----
def test_order_and_start():
    w = weather(CLEAR)
    assert w.names == NAMES and w.now == {}
    seen = []
    for _ in NAMES:
        w.next()
        seen.append(w.name)
    assert seen == [*NAMES[1:], CLEAR]
    with pytest.raises(ValueError):
        w.set("우박")


def test_lightning_flashes_and_fades():
    w, bright = weather("폭풍우"), []
    for _ in range(600):
        w.step(0.05)
        bright.append(w.flash)
    assert max(bright) == 1.0 and 3 <= bright.count(1.0) <= 16 and bright.count(0.0) > 300


def test_tornado_stays_over_track():
    w = weather("토네이도")
    spots = []
    for _ in range(900):
        w.step(0.05)
        spots.append(w.tornado)
    assert all(0 < x < CFG["TRACK_LENGTH"] and abs(y) < CFG["TRACK_WIDTH"] / 2 for x, y in spots)
    assert max(x for x, _ in spots) - min(x for x, _ in spots) > 2 and max(math.dist(a, b) for a, b in zip(spots, spots[1:])) < 0.05
    assert weather("비").tornado is None


def test_big_meteor_falls_once_and_repeats():
    w, c = weather("운석"), CFG["SIM"]["WEATHER"]["KINDS"]["운석"]["METEOR"]
    assert w.blast == -c["FALL_TIME"] and w.flash == w.shake == 0
    times = []
    for _ in range(round(2 * c["LOOP"] / 0.05)):
        before = w.blast
        w.step(0.05)
        if before < 0 <= w.blast:
            times.append(w.t)
            assert w.flash == 1.0 and w.shake > 0.9     # 부딪히는 순간 새하얗고 흔들린다
        if w.blast < 0:
            assert w.flash == w.shake == 0
    assert times == [pytest.approx(c["FALL_TIME"], abs=0.06), pytest.approx(c["FALL_TIME"] + c["LOOP"], abs=0.06)]
    assert weather("비").blast is None and weather("비").shake == 0


def test_meteor_lands_off_the_track():
    """버섯구름의 기둥과 구덩이가 트랙을 덮지 않는다."""
    c = CFG["SIM"]["WEATHER"]["KINDS"]["운석"]["METEOR"]
    assert abs(c["SPOT"][1]) - 2 * c["CRATER"] > CFG["TRACK_WIDTH"] / 2


# ---- 화면 ----
def test_buttons_key_and_reset(view):
    for name in NAMES:
        view.button[name].commandFunc(None)
        view.draw()
        assert view.sim.weather.name == name
        assert [n for n in NAMES if view.button[n]["frameColor"] == BUTTON] == [name]
    view.base.messenger.send("g")
    assert view.sim.weather.name == CLEAR
    view.base.messenger.send("g")
    assert view.sim.weather.name == "비"
    view.reset_scene()
    assert view.sim.weather.name == CLEAR


@pytest.mark.parametrize("name", NAMES[1:])
def test_robot_cameras_change_and_come_back(view, name):
    view.sim.crowd.moving = False
    first = {n: shot(view, n) for n in ("front", "rear")}
    view.set_weather(name)
    view.sim.weather.step(0.1)
    for n in first:
        now = shot(view, n)
        assert np.abs(now - first[n]).mean() > (0.3 if name == "눈길" else 2)
        black = round(now.shape[0] * (1 - view._shown(n)))
        assert now[:max(0, black - 2)].sum() == 0       # 후방 영상 위쪽은 날씨와 관계없이 검다
    view.set_weather(CLEAR)
    for n in first:
        assert np.array_equal(shot(view, n), first[n])
    assert not view.weather.parts


def test_night_is_dark_and_noisy(view):
    view.set_weather("야간")
    a, b = shot(view), shot(view, draws=1)
    assert a.mean() < 60 and a.max() < 110
    assert a[-40:, :].std() > 2 and not np.array_equal(a, b)      # 잡티는 매번 다르다


def test_fog_hides_far_line_more_than_near(view):
    def red(image):     # 줄마다 가장 붉은 정도
        return (image[..., 2] - image[..., :2].max(axis=2)).max(axis=1)
    clear = red(shot(view))
    view.set_weather("안개")
    left = red(shot(view)) / np.maximum(clear, 1)
    rows = np.flatnonzero(clear > 100)
    assert left[rows[5]] < left[rows[-5]] - 0.2


def test_snow_covers_the_asked_share(view):
    view.set_weather("눈길")
    view.draw()
    want = CFG["SIM"]["WEATHER"]["KINDS"]["눈길"]["SNOW_COVER"]["COVER"]
    assert view.weather.cover.mean() == pytest.approx(want, abs=0.03)
    y = view.weather.cover.shape[0] // 2        # 가운데 라인의 줄
    assert 0.05 < view.weather.cover[y].mean() < 0.9


def test_blast_whites_out_then_cloud_rises_and_goes(view):
    view.sim.crowd.moving = False
    view.set_weather("운석")
    c, sky = CFG["SIM"]["WEATHER"]["KINDS"]["운석"]["METEOR"], view.sim.weather
    before = shot(view)
    assert not view.weather.blast["fly"].isHidden() and view.weather.blast["crater"].isHidden()
    sky.step(c["FALL_TIME"] + 0.05)
    white = shot(view)
    assert white.min() > 200 and before.mean() < 150        # 로봇 카메라도 새하얗다
    boom = view.weather.blast["boom"]
    tops = []
    for _ in range(3):
        sky.step(2.0)
        view.draw()
        tops.append(max(n[0].getZ() for n in view.weather.blast["cap"]))
    assert tops[0] < tops[1] < tops[2] and not boom.isHidden() and shot(view).mean() < 200
    sky.step(c["LOOP"] - sky.t - 0.2)
    view.draw()
    assert boom.isHidden() and not view.weather.blast["crater"].isHidden()      # 구름은 흩어지고 구덩이는 남는다


def test_main_view_goes_low_and_comes_back(view):
    def look():
        view.draw()
        return view.azimuth, view.tilt, view.dist, view.follow, view.lift
    view.set_view("로봇 뒤")
    first = look()
    for name in ("폭풍우", "토네이도", "운석"):
        view.set_weather(name)
        assert look() != first and view.tilt == CFG["SIM"]["WEATHER"]["KINDS"][name]["VIEW"]["TILT"]
    view.set_weather("비")
    assert look() == first
    view.set_weather("운석")
    view.draw()
    view.set_view("전체")       # 그사이 시점을 바꾸면 그대로 둔다
    mine = look()
    view.set_weather(CLEAR)
    assert look() == mine


def test_shaking_does_not_move_robot_cameras(view):
    view.set_weather("운석")
    view.draw()
    eyes = {n: r.getCamera().getMat(view.render) for n, r in view.pips.items()}
    big = view.base.camera.getMat(view.render)
    view.sim.weather.step(CFG["SIM"]["WEATHER"]["KINDS"]["운석"]["METEOR"]["FALL_TIME"] + 0.31)
    view.draw()
    assert view.base.camera.getMat(view.render) != big
    assert {n: r.getCamera().getMat(view.render) for n, r in view.pips.items()} == eyes


def test_storm_lightning_bolt(view):
    view.set_weather("폭풍우")
    seen = 0
    for _ in range(120):
        view.sim.weather.step(0.05)
        view.draw()
        bolt = view.weather.bolt
        seen += bool(bolt and not bolt.isHidden())
        assert not (bolt and not bolt.isHidden() and view.sim.weather.flash <= 0.25)
    assert seen


# ---- 움직임 ----
PWM = 20


@pytest.fixture
def car():
    """바퀴를 직접 돌리는 로봇. run(바퀴, 초)로 움직인다."""
    cfg = load_config()
    cfg["PORTS"] = {k: v + 8000 for k, v in cfg["PORTS"].items()}
    cfg["SIM"]["PARTS"]["PORT"] += 8000
    cfg["SIM"]["WEATHER"]["SEED"] = 1
    s = Sim(cfg, parts_drive=True)
    s.crowd.moving = False
    s.world.workers.clear()
    s.crowd.people.clear()

    def run(pwm, seconds, dt=1 / 60):
        x, y, yaw = s.world.x, s.world.y, s.world.yaw
        s.board.pwm = list(pwm)
        for _ in range(round(seconds / dt)):
            s.step(dt)
        return s.world.x - x, s.world.y - y, s.world.yaw - yaw
    s.run = run
    yield s
    s.close()


@pytest.mark.parametrize("name", ["맑음", "비", "야간", "안개", "눈", "운석"])
def test_most_weather_does_not_move_robot(car, name):
    car.weather.set(name)
    speed = car.board._speed("AHEAD", PWM)
    assert car.run([PWM] * 4, 1) == (pytest.approx(speed, abs=0.005), 0, 0)
    assert car.run([0] * 4, 2) == (0, 0, 0)


def test_snowy_road_starts_late_and_slides(car):
    car.weather.set("눈길")
    speed, tau = car.board._speed("AHEAD", PWM), car.weather.now["SLIP"]["TIME"]
    assert car.run([PWM] * 4, 0.2)[0] < speed * 0.2 * 0.5
    car.run([PWM] * 4, 2)
    slid = car.run([0] * 4, 2)[0]
    assert slid == pytest.approx(speed * tau, rel=0.15)
    assert car.run([0] * 4, 1) == (0, 0, 0)         # 끝에는 완전히 선다


def test_slide_keeps_direction_while_turning(car):
    """미끄러지는 동안 몸이 돌아도 가던 쪽으로 간다."""
    car.weather.set("눈길")
    car.run([PWM] * 4, 2)
    car.world.yaw = math.pi / 2
    dx, dy, _ = car.run([0] * 4, 2)
    assert dx > 0.03 and abs(dy) < 1e-6


@pytest.mark.parametrize("lane", [2, 1])
def test_storm_pushes_only_moving_robot_to_the_line(car, lane):
    car.world.flip = 1 if lane == 2 else -1
    car.weather.set("폭풍우")
    assert car.run([0] * 4, 3) == (0, 0, 0)
    dx, dy, _ = car.run([PWM] * 4, 3)
    push = car.weather.now["GUST"]["PUSH"]
    assert 0.2 * push[1] * 3 < dy * car.world.flip <= push[1] * 3
    assert dx > car.board._speed("AHEAD", PWM) * 3 - 0.01


def test_tornado_pulls_near_robot_and_cones(car):
    car.weather.set("토네이도")
    w = car.weather
    spot = w.tornado
    reach = w.now["TORNADO"]["REACH"]
    assert w.pull(spot[0] - reach - 0.01, spot[1])[2] == 0
    vx, vy, near = w.pull(spot[0] - reach / 2, spot[1])
    assert vx > 0 and vy < 0 and near == pytest.approx(0.5)        # 가운데로, 둘레로
    car.world.place_robot(spot[0] - 0.35, spot[1] - 0.1, 0.0)
    car.world.cones[:] = [Cone(spot[0] - 0.2, spot[1] + 0.3), Cone(0.3, -0.3)]
    far = car.world.cones[1].x, car.world.cones[1].y
    first = car.world.cones[0].x, car.world.cones[0].y
    dx, dy, turned = car.run([0] * 4, 1)            # 멈춰 있어도 끌린다
    assert math.hypot(dx, dy) > 0.02 and turned > 0.05
    near_cone, far_cone = car.world.cones
    assert math.dist(first, (near_cone.x, near_cone.y)) > 0.02 and (far_cone.x, far_cone.y) == far


def test_cones_stay_on_track_and_apart(car):
    car.weather.set("토네이도")
    for _ in range(8):
        assert car.cones.add()
    car.world.place_robot(1.5, -0.123, 0.0)
    for _ in range(45):
        car.run([0] * 4, 1, dt=1 / 30)
        car.world.place_robot(1.5, -0.123, 0.0)
        cones = car.world.cones
        assert all(0 <= o.x <= CFG["TRACK_LENGTH"] and abs(o.y) <= CFG["TRACK_WIDTH"] / 2 for o in cones)
        assert all(math.dist((a.x, a.y), (b.x, b.y)) > CFG["SIM"]["CONE"]["BASE"] for i, a in enumerate(cones) for b in cones[i + 1:])


def test_dragged_robot_is_not_moved_by_weather(car):
    car.weather.set("토네이도")
    car.world.place_robot(*car.weather.tornado, 0.0)
    car.world.held = True
    assert car.run([0] * 4, 1) == (0, 0, 0)
