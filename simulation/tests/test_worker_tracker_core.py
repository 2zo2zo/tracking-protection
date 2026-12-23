"""worker_tracker/core.py의 추적 (설계서 ③의 1~3번)."""
import math

import pytest

import messages
from fake import events, line, tracker_config
from worker_tracker.core import WorkerTrackerCore

NOISE = 0.02        # 설계서 "현실감 옵션"의 위치 잡음
SEEDS = range(20)


@pytest.fixture(scope="module")
def cfg():
    return tracker_config()


def play(cfg, paths, duration, **options):
    """가짜 메시지를 흘려 넣고 (core, 작업자별로 붙었던 ID 집합)을 돌려준다."""
    core = WorkerTrackerCore(cfg)
    ids = [set() for _ in paths]
    for t, channel, msg in events(paths, duration, cfg, **options):
        getattr(core, "on_" + channel)(msg, t)
        if channel != "detections":
            continue
        for track in core.tracks_at(t):
            d = [math.dist((track["x"], track["y"]), path(t)) for path in paths]
            if min(d) < 0.1:        # 실제 위치에 가장 가까운 작업자의 ID로 본다
                ids[d.index(min(d))].add(track["id"])
    return core, ids


def kept(core, ids):
    """작업자마다 ID가 하나뿐이고 서로 다르며, 남는 ID도 없었는지."""
    return all(len(s) == 1 for s in ids) and len(set.union(*ids)) == len(ids) == core.next_id - 1


@pytest.mark.parametrize("miss", [0.0, 0.2])
def test_one_worker_keeps_one_id(cfg, miss):
    for seed in SEEDS:
        assert kept(*play(cfg, [line((0.6, -0.3), (0.2, 0))], 5, noise=NOISE, miss=miss, seed=seed)), seed


@pytest.mark.parametrize("miss", [0.0, 0.2])
def test_two_workers_crossing(cfg, miss):
    paths = [line((0.7, -0.2), (0.2, 0)), line((1.7, -0.4), (-0.2, 0))]
    for seed in SEEDS:
        core, ids = play(cfg, paths, 5, noise=NOISE, miss=miss, seed=seed)
        assert kept(core, ids), seed
        speed = {k["id"]: k["vx"] for k in core.tracks_at(5)}
        assert speed[min(ids[0])] > 0 > speed[min(ids[1])]      # 끝까지 각자의 방향으로 걷는다


def test_ignores_people_outside_lane(cfg):
    paths = [line((1.0, 0.2), (0, 0)), line((1.0, -0.7), (0, 0))]       # 1차로, 트랙 바깥
    core, _ = play(cfg, paths, 2)
    assert core.next_id == 1


@pytest.mark.parametrize("robot_x, x", [(0.3, 0.9), (1.5, 0.6)])         # 전방, 후방 카메라
def test_ignores_real_person(cfg, robot_x, x):
    options = {"robot": lambda t: (robot_x, -0.123)}
    core, _ = play(cfg, [line((x, -0.3), (0, 0))], 2, heights=[1.7], **options)
    assert core.next_id == 1
    core, _ = play(cfg, [line((x, -0.3), (0, 0))], 2, **options)         # 같은 자리의 축소 작업자
    assert core.next_id == 2


def pass_robot(cfg, seed, speed=0.3):
    """로봇(x=0.9) 옆을 전방에서 후방으로 지나간다. 양쪽 카메라에 모두 잡히는 거리만큼 걷는다."""
    path = line((1.7, -0.323), (-speed, 0))
    return play(cfg, [path], 1.5 / speed, robot=lambda t: (0.9, -0.123), noise=NOISE, miss=0.2, seed=seed)


def test_front_to_rear_keeps_id_without_noise(cfg):
    path = line((1.7, -0.323), (-0.2, 0))
    core, ids = play(cfg, [path], 7.5, robot=lambda t: (0.9, -0.123))
    assert kept(core, ids)
    assert 7.5 - core.tracks_at(7.5)[0]["last_seen"] < 0.2      # 후방 카메라에 다시 잡혔다


def test_front_to_rear_mostly_keeps_id_with_noise(cfg):
    """2초 넘게 안 보이는 동안 예측만 하므로 잡음이 있으면 100%는 될 수 없다."""
    good = sum(kept(*pass_robot(cfg, seed)) for seed in range(50))
    assert good >= 45, good


def test_robot_passing_standing_worker(cfg):
    """로봇이 움직이고 탐지가 0.1초 늦어도 서 있는 사람은 서 있는 것으로 본다."""
    core, ids = play(cfg, [line((1.0, -0.4), (0, 0))], 5, robot=lambda t: (0.2 + 0.3 * t, -0.123), latency=0.1)
    assert kept(core, ids)
    track = core.tracks_at(5)[0]
    assert track["x"] == pytest.approx(1.0, abs=0.01)
    assert track["vx"] == pytest.approx(0.0, abs=0.01)


def test_line_state_corrects_odom(cfg):
    """odom의 y와 yaw가 점점 틀어져도 라인까지의 거리로 바로잡는다."""
    def drift(t):
        return 0.0, 0.03 * t, 0.02 * t
    path = line((1.0, -0.35), (0, 0))
    core, ids = play(cfg, [path], 5, odom_error=drift)
    assert kept(core, ids)
    track = core.tracks_at(5)[0]
    assert (track["x"], track["y"]) == pytest.approx((1.0, -0.35), abs=0.01)

    core = WorkerTrackerCore(cfg)       # 라인을 못 보면 보정하지 못한다 (위 시험이 의미 있는지 확인)
    for t, channel, msg in events([path], 5, cfg, odom_error=drift):
        if channel != "line_state":
            getattr(core, "on_" + channel)(msg, t)
    assert abs(core.tracks_at(5)[0]["y"] + 0.35) > 0.1


def test_worker_crossing_line_is_not_lost(cfg):
    core, ids = play(cfg, [line((1.0, -0.3), (0, 0.1))], 4)
    assert kept(core, ids)
    assert core.tracks_at(4)[0]["y"] == pytest.approx(0.1, abs=0.02)


def test_disappeared_worker_is_removed(cfg):
    core, _ = play(cfg, [line((1.0, -0.3), (0, 0))], 1)
    core.on_odom(messages.make_odom(0.3, -0.123, 0.0, t=1.6), 1.6)
    assert core.tracks_at(1.3) and not core.tracks_at(1.6)


def test_needs_odom_and_fresh_message(cfg):
    core = WorkerTrackerCore(cfg)
    person = messages.make_object("person", 0.8, [0, 0, 0, 0], [0.7, -0.2])
    msg = messages.make_detections("front", [person], t=10.0)
    core.on_detections(msg, 10.0)               # odom이 아직 없다
    core.on_odom(messages.make_odom(0.3, -0.123, 0.0, t=10.0), 10.0)
    core.on_detections(msg, 10.6)               # 0.5초보다 오래됐다
    assert core.next_id == 1
    core.on_detections(msg, 10.1)
    assert core.next_id == 2
