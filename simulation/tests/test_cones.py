"""라바콘: 놓기와 빼기, 초음파, 작업자가 피해 걷기."""
import math

import pytest

from config import load_config
from sim.cones import Cones
from sim.crowd import Crowd
from sim.world import Cone, World, cone_radius


def make(seed=1, count=7):
    cfg = load_config()
    cfg["SIM"]["CROWD"].update(SEED=seed, MOVE=True, START_COUNT=[count, count])
    cfg["SIM"]["CONE"]["SEED"] = seed
    world = World(cfg)
    crowd = Crowd(world)
    crowd.spawn()
    return world, crowd, Cones(crowd)


@pytest.mark.parametrize("seed", range(8))
def test_each_press_adds_one_in_a_free_place(seed):
    world, crowd, cones = make(seed, 4)
    c = world.cfg["SIM"]["CONE"]
    for n in range(1, c["MAX_COUNT"] + 1):
        assert cones.add() and len(world.cones) == n
    assert cones.full and not cones.add() and len(world.cones) == c["MAX_COUNT"]
    x1, x2 = world.cfg["WORK_ZONE_X"]
    for i, o in enumerate(world.cones):
        assert x1 <= o.x - c["BASE"] / 2 and o.x + c["BASE"] / 2 <= x2
        assert o.y + c["BASE"] / 2 <= -(world.cfg["LINE_MARGIN"] + world.cfg["ROBOT_WIDTH"])    # 로봇이 지나는 길 밖
        assert all(max(abs(o.x - q.x), abs(o.y - q.y)) >= c["BASE"] for q in world.cones[i + 1:])
        assert all(math.dist((o.x, o.y), (w.x, w.y)) >= crowd.cone_gap for w in world.workers)


def test_remove_takes_last_one_but_not_the_held_one():
    world, _, cones = make()
    assert not cones.remove()
    for _ in range(3):
        cones.add()
    first, second, third = world.cones
    third.held = True
    assert cones.remove() and world.cones[0] is first and world.cones[1] is third
    assert cones.remove() and world.cones == [third] and not cones.remove()


def test_size():
    cfg = load_config()
    assert cone_radius(cfg, 0) == pytest.approx(0.04)
    assert cone_radius(cfg, 0.12) == pytest.approx(cfg["SIM"]["CONE"]["TOP_DIAMETER"] / 2)
    assert cone_radius(cfg, 0.121) == 0


def test_ultrasonic_hits_body_at_sensor_height():
    world, _, _ = make()
    cfg = world.cfg
    world.workers.clear()
    assert world.ultrasonic(0)["front"] is None and world.ultrasonic(0)["right"] is None
    world.cones += [Cone(*world.to_track(cfg["FRONT_US_X"] + 0.3, 0)),
                    Cone(*world.to_track(cfg["RIGHT_US_X"], cfg["RIGHT_US_Y"] - 0.2))]
    got = world.ultrasonic(0)
    assert got["front"] == pytest.approx(0.3 - cone_radius(cfg, cfg["FRONT_US_Z"]), abs=1e-6)
    assert got["right"] == pytest.approx(0.2 - cone_radius(cfg, cfg["RIGHT_US_Z"]), abs=1e-6)


def test_cones_are_not_in_detections():
    """설계서의 물체 종류에 라바콘이 없다."""
    world, _, _ = make()
    before = [world.detections(c, 0) for c in ("front", "rear")]
    world.cones += [Cone(world.x + 0.4, world.y), Cone(world.x + 0.6, world.y)]
    assert [world.detections(c, 0) for c in ("front", "rear")] == before


@pytest.mark.parametrize("seed", range(4))
def test_workers_walk_around_cones(seed):
    world, crowd, cones = make(seed, 5)
    for _ in range(5):
        assert cones.add()
    start = [w.walked for w in world.workers]
    nearest = math.inf
    for _ in range(30 * 90):
        crowd.step(1 / 30)
        nearest = min(nearest, min(math.dist((w.x, w.y), (o.x, o.y)) for w in world.workers for o in world.cones))
    # 다른 사람을 떼어 놓느라 살짝 밀리는 것까지만 허용한다
    assert nearest >= crowd.cone_gap - 0.02
    assert all(w.walked - a > 0.5 for w, a in zip(world.workers, start))


def test_worker_leaves_a_cone_dropped_on_them():
    world, crowd, _ = make(3, 1)
    w = world.workers[0]
    world.cones.append(Cone(w.x, w.y))
    for _ in range(30 * 40):
        crowd.step(1 / 30)
    assert math.dist((w.x, w.y), (world.cones[0].x, world.cones[0].y)) >= crowd.cone_gap - 1e-9
