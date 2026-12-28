"""1차로 작업(WORK_LANE 1): 라인이 로봇 오른쪽에 있을 때의 worker_tracker."""
import math
import random

import pytest

import messages
from fake import detection, events, line, mirror, mirrored, tracker_config
from sim.world import Worker, World
from worker_tracker import team
from communication.topics import WORKER_POSITION       # team이 찾는 곳을 더한 뒤에 부른다
from worker_tracker.core import WorkerTrackerCore


def flipped(msg):
    """왼쪽 방향 값의 부호를 바꾼 workers 메시지."""
    return {**msg, "workers": [{**w, "y": -w["y"], "vy": -w["vy"]} for w in msg["workers"]],
            "cones": [{**c, "y": -c["y"]} for c in msg["cones"]]}


@pytest.mark.parametrize("real_camera", [False, True])
def test_same_result_as_lane_2_mirrored(real_camera):
    """좌우를 뒤집은 장면이면 번호, 거리, 구간, 도달 시간은 2차로와 같고 y와 vy의 부호만 반대다."""
    two = tracker_config(real_camera)
    one, count, zones = mirrored(two), 0, set()
    for seed in range(5):
        cores = WorkerTrackerCore(two), WorkerTrackerCore(one)
        paths = [line((1.3, -0.5), (0, 0.12)), line((1.9, -0.35), (-0.25, 0))]
        for t, channel, msg in events(paths, 5, two, noise=0.02, miss=0.1, seed=seed, robot=lambda t: (0.5, -0.123),
                                      odom_error=lambda t: (0, 0.01 * t, 0.01 * t)):
            if channel == "detections" and msg["camera"] == "front":
                msg["objects"] += [detection("front", (0.6, -0.2), 0.12, two, cls="cone")]
            for core, m in zip(cores, (msg, mirror(channel, msg, two))):
                getattr(core, "on_" + channel)(m, t)
            a, b = (core.update(t) for core in cores)
            assert (a is None) == (b is None)
            if a is None:
                continue
            assert messages.validate("workers", b) == []
            b = flipped(b)
            assert len(a["workers"]) == len(b["workers"]) and len(a["cones"]) == len(b["cones"])
            for p, q in zip(a["workers"] + a["cones"], b["workers"] + b["cones"]):
                assert p == pytest.approx(q, abs=1e-6) if "zone" not in p else all(
                    p[k] == (pytest.approx(q[k], abs=1e-6) if k != "move" else q[k]) for k in p)
                zones.add(p.get("zone", "cone"))
                count += 1
    assert count > 500 and zones == {"observe", "approach", "block", "cone"}


def see(world, core, t, rng):
    """시뮬레이터가 보내는 메시지를 넣고 workers를 받는다."""
    core.on_odom(world.odom(t), t)
    core.on_line_state(world.line_state("forward", t), t)
    core.on_ultrasonic(world.ultrasonic(t), t)
    for camera in messages.CAMERAS:
        msg = world.detections(camera, t)
        for obj in msg["objects"]:
            obj["ground"] = [v + rng.gauss(0, 0.02) for v in obj["ground"]]
        core.on_detections(msg, t)
    return core.update(t)


@pytest.mark.parametrize("yaw", [-0.14, 0.0, 0.14])
def test_walking_to_the_line_on_the_right(yaw):
    """시뮬레이터의 1차로에서 라인(오른쪽)으로 걸어가면 observe, approach, block 순서이고 남은 시간이 맞는다."""
    cfg, speed = tracker_config(real_camera=True), 0.12
    cfg["WORK_LANE"] = 1
    for seed in range(5):
        world, rng, zones, times = World(cfg), random.Random(seed), [], []
        world.x, world.yaw = 0.3, yaw
        world.workers, core = [Worker(1.3, 0.55)], WorkerTrackerCore(cfg)
        for i in range(round(0.42 / speed * 15)):
            t, body = 100 + i / 15, world.workers[0]
            body.y = 0.55 - speed * i / 15
            out = see(world, core, t, rng)
            if not out["workers"]:
                continue
            w, = out["workers"]
            assert w["id"] == 1 and w["dist_to_line"] == pytest.approx(body.y, abs=0.07)
            x = w["x"] + cfg["FRONT_CAM_X"]     # 로봇 좌표를 트랙 좌표로 되돌리면 실제 위치다
            assert world.y + math.sin(yaw) * x + math.cos(yaw) * w["y"] == pytest.approx(body.y, abs=0.07)
            zones.append(w["zone"])
            if w["time_to_line"] is not None and i > 25:
                times.append(abs(w["time_to_line"] - body.y / speed))
        assert list(dict.fromkeys(zones)) == ["observe", "approach", "block"]
        assert times and sorted(times)[len(times) // 2] < 0.8
        assert math.sin(yaw) * w["vx"] + math.cos(yaw) * w["vy"] < -0.05       # 트랙 기준 오른쪽으로 걷는다


def test_only_the_work_lane_is_tracked():
    """1차로 사람만 추적한다. 라인 너머 2차로와 트랙 바깥의 사람은 아니다."""
    cfg = tracker_config()
    cfg["WORK_LANE"], world = 1, None
    for y, found in ((0.3, 1), (-0.2, 0), (0.7, 0)):
        world = World(cfg)
        world.x, world.workers, core = 0.3, [Worker(1.0, y)], WorkerTrackerCore(cfg)
        for i in range(30):
            out = see(world, core, 100 + i / 15, random.Random(i))
        assert len(out["workers"]) == found, y


def test_right_ultrasonic_is_not_used():
    """1차로에서 우측 초음파는 차가 오는 쪽을 본다. 값이 있어도 결과가 같다."""
    two = tracker_config()
    results = []
    for right in (None, lambda t: 0.10):
        core, out = WorkerTrackerCore(mirrored(two)), []
        for t, channel, msg in events([line((1.5, -0.3), (-0.3, 0))], 4, two, robot=lambda t: (0.9, -0.123), right=right):
            getattr(core, "on_" + channel)(mirror(channel, msg, two), t)
            if channel == "detections":
                out.append(core.update(t))
        results.append(out)
    assert results[0] == results[1] and any(m and m["workers"] for m in results[0])


@pytest.mark.parametrize("lane, y, sent", [(2, -0.2, 0.10), (1, 0.2, -0.10)])
def test_team_y_is_from_the_center_of_the_work_lane(lane, y, sent):
    """팀 통신의 y는 작업 차로 가운데가 0이고 왼쪽이 +. 라인에서 0.2 m면 가운데보다 0.1 m 라인 쪽이다."""
    cfg = tracker_config()
    cfg["WORK_LANE"] = lane
    world = World(cfg)
    world.x, world.workers, core = 0.3, [Worker(1.0, y)], WorkerTrackerCore(cfg)
    rng = random.Random(0)
    for i in range(30):
        t = 100 + i / 15
        out = see(world, core, t, rng)
    row, = team.worker_topics(out, core.tracks_at(t), team.lane_center(cfg))[WORKER_POSITION]
    assert row["y"] == pytest.approx(sent, abs=0.03)


def test_wrong_work_lane_is_rejected():
    with pytest.raises(RuntimeError, match="WORK_LANE"):
        WorkerTrackerCore({**tracker_config(), "WORK_LANE": 3})
