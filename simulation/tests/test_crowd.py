"""작업자들의 랜덤 움직임."""
import math

import pytest

from config import load_config
from sim.crowd import Crowd
from sim.world import World

DT = 1 / 30


def make(seed=1, **change):
    cfg = load_config()
    cfg["SIM"]["CROWD"].update(SEED=seed, MOVE=True, **change)
    return Crowd(World(cfg))


def test_uses_whole_work_zone_but_not_lane_one():
    c = make(3)
    cfg, r = c.world.cfg, c.world.cfg["SIM"]["WORKER_RADIUS"]
    xs = []
    for _ in range(round(300 / DT)):
        c.step(DT)
        xs += [p.body.x for p in c.people]
        assert all(p.body.y <= -cfg["LINE_WIDTH"] - r + 1e-9 for p in c.people)
    x1, x2 = cfg["WORK_ZONE_X"]
    assert x2 - x1 == pytest.approx(2.5 * cfg["BOARD_LENGTH"])
    assert x1 + r - 1e-9 <= min(xs) < x1 + 0.12 and x2 - 0.12 < max(xs) <= x2 - r + 1e-9
    # 세 토막으로 나눠도 어느 한 곳에 몰리지 않는다
    k = (x2 - x1) / 3
    parts = [sum(x1 + i * k <= x < x1 + (i + 1) * k for x in xs) / len(xs) for i in range(3)]
    assert min(parts) > 0.15


def nearest_pair(crowd):
    b = [p.body for p in crowd.people]
    return min(math.dist((a.x, a.y), (c.x, c.y)) for i, a in enumerate(b) for c in b[i + 1:])


def test_start_positions_are_valid():
    c = make()
    assert len(c.people) == 7 and nearest_pair(c) >= c.person_gap
    for p in c.people:
        assert c.outside_zone(p.body.x, p.body.y) == 0
        assert c.robot_distance(p.body.x, p.body.y)[0] >= c.robot_gap


@pytest.mark.parametrize("seed", range(4))
def test_everyone_keeps_moving_without_collision(seed):
    c = make(seed)
    top, most, half = c.c["SPEED"][1], 0, None
    line = c.y_range[1]
    for i in range(round(90 / DT)):
        before = [(p.body.x, p.body.y) for p in c.people]
        c.step(DT)
        for p, b in zip(c.people, before):
            assert math.dist(b, (p.body.x, p.body.y)) <= top * DT + 1e-9
            assert c.outside_zone(p.body.x, p.body.y) < 1e-9
            assert c.robot_distance(p.body.x, p.body.y)[0] >= c.robot_gap - 1e-6
        assert nearest_pair(c) >= c.person_gap - 1e-6
        most = max(most, sum(p.approaching for p in c.people))
        if i == round(45 / DT):
            half = [p.body.walked for p in c.people]
    assert 1 <= most <= c.c["MAX_APPROACH"]
    assert line < 0
    # 전반과 후반 모두 모든 사람이 걸었다 (어딘가에 끼지 않는다)
    assert min(half) > 0.3 and min(p.body.walked - h for p, h in zip(c.people, half)) > 0.3


def approach_only(robot_x):
    """한 사람만 두고 라인으로 다가가게 한다. 가장 가까이 간 y와 끝난 뒤의 y."""
    c = make(APPROACH_CHANCE=1.0)
    c.world.x = robot_x
    p = c.people[1]
    c.people = [p]
    p.wait, ys, went = 0, [], False
    for _ in range(round(30 / DT)):
        c.step(DT)
        ys.append(p.body.y)
        went = went or p.approaching
        if went and not p.approaching and p.goal is None:
            break
    return c, max(ys), ys[-1]


def test_approaches_line_and_returns():
    c, closest, last = approach_only(robot_x=1.45)
    assert closest == pytest.approx(c.y_range[1], abs=2e-3)     # 라인 바로 앞까지, 넘지 않음
    assert last <= -c.c["WORK_DISTANCE"] + 1e-6


def test_robot_blocks_approach():
    c, closest, last = approach_only(robot_x=0.73)
    side = c.world.y - c.half[1] - c.robot_gap
    assert closest == pytest.approx(side, abs=6e-3)
    assert last <= -c.c["WORK_DISTANCE"] + 1e-6


@pytest.mark.parametrize("path", [
    [(0.3, 0, 0, 1.5), (-0.2, 0, 0, 3.0)] * 3,          # 라인을 따라 왕복
    [(0, -0.15, 0, 2.0), (0, 0.15, 0, 2.0)] * 3,        # 사람들 쪽으로 옆걸음
    [(0.1, -0.05, 0.5, 4.0), (-0.1, 0.05, -0.5, 4.0)],  # 돌면서 이동
])
def test_moving_robot_never_runs_through_people(path):
    c = make(2)
    for vx, vy, wz, seconds in path:
        for _ in range(round(seconds / DT)):
            c.world.move_robot(vx, vy, wz, DT)
            c.step(DT)
            for p in c.people:
                assert c.robot_distance(p.body.x, p.body.y)[0] > 0.03


def test_held_worker_waits_and_walks_back_after_release():
    c = make()
    b = c.people[0].body
    b.held, b.x, b.y = True, 0.5, 0.3       # 1차로로 끌어다 놓기
    for _ in range(60):
        c.step(DT)
    assert (b.x, b.y) == (0.5, 0.3)
    b.held = False
    for _ in range(round(20 / DT)):
        c.step(DT)
    assert c.outside_zone(b.x, b.y) == 0


def test_dropped_on_robot_or_person_separates():
    c = make()
    a, b = c.people[0].body, c.people[1].body
    a.x, a.y = c.world.x, c.world.y
    b.x, b.y = c.people[2].body.x, c.people[2].body.y
    for _ in range(60):
        c.step(DT)
    assert c.robot_distance(a.x, a.y)[0] >= c.robot_gap - 1e-6 and nearest_pair(c) >= c.person_gap - 1e-6


def test_seed_and_switch():
    def run(seed):
        c = make(seed)
        for _ in range(600):
            c.step(DT)
        return [(p.body.x, p.body.y) for p in c.people]
    assert run(5) == run(5) != run(6)
    assert make(None).seed != make(None).seed
    c = make()
    c.moving, before = False, [(p.body.x, p.body.y) for p in c.people]
    for _ in range(300):
        c.step(DT)
    assert before == [(p.body.x, p.body.y) for p in c.people]


def test_random_start_and_change_count():
    counts, places = set(), set()
    for seed in range(30):
        c = make(seed, START_COUNT=[3, 4])
        c.spawn()
        counts.add(len(c.people))
        places.add((c.people[0].body.x, c.people[0].body.y))
        assert [p.body for p in c.people] == c.world.workers and len({w.look for w in c.world.workers}) == len(c.people)
        assert nearest_pair(c) >= c.person_gap
        assert all(c.outside_zone(w.x, w.y) == 0 and c.robot_distance(w.x, w.y)[0] >= c.robot_gap for w in c.world.workers)
    assert counts == {3, 4} and len(places) == 30
    while c.add():
        assert nearest_pair(c) >= c.person_gap
    assert len(c.people) == len(c.world.workers) == 7 and {w.look for w in c.world.workers} == set(range(7))
    for _ in range(round(30 / DT)):
        c.step(DT)
    assert min(p.body.walked for p in c.people) > 0.1       # 새로 나온 사람도 움직인다
    c.people[-1].body.held, held = True, c.people[-1].body
    while c.remove():
        c.step(DT)
    assert c.world.workers == [held]
    held.held = False
    assert c.remove() and not c.remove() and c.world.workers == []
    c.step(DT)
    assert c.world.worker_marks() == [] and c.world.detections("front", 1.0)["objects"] == []


def test_fixed_start_is_still_possible():
    c = make(START_COUNT=None)
    c.spawn()
    assert len(c.people) == 7


def test_two_workers_cross():
    c = make(4, START_COUNT=[3, 4])
    c.spawn()
    ends = sorted(c.people, key=lambda p: p.body.x)
    a, b = ends[0].body, ends[-1].body
    was_a, was_b = (a.x, a.y), (b.x, b.y)
    c.moving = False
    assert c.cross() and c.moving           # 멈춰 있었으면 다시 움직인다
    met = False
    for _ in range(round(20 / DT)):
        c.step(DT)
        met = met or a.x > b.x
        assert nearest_pair(c) >= c.person_gap - 1e-6
        if ends[0].goal is None and ends[-1].goal is None:
            break
    assert met
    while c.remove():
        pass
    assert c.cross() and len(c.people) == 2     # 사람이 모자라면 채운다
