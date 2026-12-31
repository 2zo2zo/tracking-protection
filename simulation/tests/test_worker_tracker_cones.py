"""worker_tracker의 라바콘 추적: 번호, 위치, 기억과 삭제."""
import math
import random

import pytest

import messages
from fake import detection, tracker_config
from worker_tracker.core import WorkerTrackerCore

ROBOT = (0.3, -0.123)


@pytest.fixture(scope="module")
def cfg():
    return tracker_config(real_camera=True)


def play(cfg, cones, duration, robot=lambda t: ROBOT, workers=(), noise=0.0, miss=0.0, seed=0, extra=None):
    """[(t, workers 메시지)]. cones(t) = 그때 서 있는 라바콘의 트랙 좌표 목록.

    detector처럼 판의 앞쪽 끝을 재고, CONE_RANGE보다 먼 것은 찾지 못한다.
    """
    rng, core, out = random.Random(seed), WorkerTrackerCore(cfg), []
    for i in range(round(duration * 30)):
        t, name = i / 30, ("front", "rear")[i % 2]
        x, y = robot(t)
        core.on_odom(messages.make_odom(x, y, 0, t=t), t)
        cam_x, objects = cfg[name.upper() + "_CAM_X"], []
        for cx, cy in cones(t):
            gx, gy = cx - x, cy - y
            far = math.hypot(gx - cam_x, gy)
            k = 1 - 0.04 / far
            seen = detection(name, (gx, gy), 0.12, cfg, cls="cone")
            if seen and seen["bbox"][3] < 477 and far < cfg["WORKER_TRACKER"]["CONE_RANGE"][name] and rng.random() >= miss:
                seen["ground"] = [cam_x + k * (gx - cam_x) + rng.gauss(0, noise), k * gy + rng.gauss(0, noise)]
                objects.append(seen)
        objects += [o for w in workers if (o := detection(name, (w[0] - x, w[1] - y), 0.294, cfg))]
        objects += extra(t, name) if extra else []
        core.on_detections(messages.make_detections(name, objects, t=t), t)
        if (msg := core.update(t)) is not None:
            assert messages.validate("workers", msg) == []
            out.append((t, msg))
    return out


def ids(out):
    return {c["id"] for _, m in out for c in m["cones"]}


def test_id_and_position_from_the_lens(cfg):
    """번호는 1부터이고, 위치는 렌즈 아래에서 잰 라바콘 가운데다."""
    cone, = play(cfg, lambda t: [(1.1, -0.2)], 2)[-1][1]["cones"]
    assert cone["id"] == 1 and cone["visible"]
    assert (cone["x"], cone["y"]) == pytest.approx((1.1 - ROBOT[0] - cfg["FRONT_CAM_X"], -0.2 - ROBOT[1]), abs=0.005)


def test_noise_and_misses_keep_one_id_each(cfg):
    spots = [(0.9, -0.15), (1.05, -0.05), (1.15, -0.25)]
    for seed in range(10):
        out = play(cfg, lambda t: spots, 6, noise=0.04, miss=0.4, seed=seed)
        assert ids(out) == {1, 2, 3}
        found = [(c["x"] + ROBOT[0] + cfg["FRONT_CAM_X"], c["y"] + ROBOT[1]) for c in out[-1][1]["cones"]]
        assert all(min(math.dist(f, s) for f in found) < 0.06 for s in spots)


def test_workers_and_cones_do_not_mix(cfg):
    m = play(cfg, lambda t: [(1.0, -0.15)], 2, workers=[(1.15, -0.3)])[-1][1]
    assert [w["id"] for w in m["workers"]] == [1] and [c["id"] for c in m["cones"]] == [1]


def test_same_id_after_the_robot_passes(cfg):
    """앞에서 보고 지나친 뒤 후방 카메라로 다시 봐도 같은 번호다. 그 사이에는 위치를 기억한다."""
    out = play(cfg, lambda t: [(1.0, -0.25)], 14, robot=lambda t: (0.3 + 0.12 * t, -0.123))
    assert ids(out) == {1}
    flags = [m["cones"][0]["visible"] for _, m in out if m["cones"]]
    gap = len(flags) - 1 - flags[::-1].index(False)
    assert not flags[gap] and flags[-1] and flags[0]
    x = [c["x"] + 0.3 + 0.12 * t + cfg["FRONT_CAM_X"] for t, m in out for c in m["cones"]]
    assert max(x) - min(x) < 0.03


def test_same_id_after_going_away_and_back(cfg):
    """후방에서 멀어져 못 찾게 된 라바콘을 치운 것으로 보지 않는다. 돌아오면 같은 번호다. 못 찾는 거리는 영상으로 잰 값이다."""
    reach = 1.0         # m, detector가 후방 라바콘을 찾는 거리 (docs/interface_notes.md)
    assert cfg["WORKER_TRACKER"]["CONE_RANGE"]["rear"] <= reach
    out = play(cfg, lambda t: [(0.45, -0.25)], 36,
               robot=lambda t: (1.0 + 0.05 * (min(t, 14) - min(max(0, t - 20), 14)), -0.123))
    assert ids(out) == {1} and not out[len(out) // 2][1]["cones"][0]["visible"] and out[-1][1]["cones"][0]["visible"]


def test_removed_cone_disappears(cfg):
    """보여야 하는데 CONE_LOST_MAX 동안 안 보이면 지운다."""
    out = play(cfg, lambda t: [(1.0, -0.2)] if t < 2 else [], 7)
    last = max(t for t, m in out if m["cones"])
    assert last == pytest.approx(2 + cfg["WORKER_TRACKER"]["CONE_LOST_MAX"], abs=0.2)


@pytest.mark.parametrize("workers, kept", [([(0.8, -0.16)], True), ([(0.8, -0.45)], False)])
def test_cone_behind_a_worker_is_remembered(cfg, workers, kept):
    """사람에 가려 안 보이는 라바콘은 치운 것으로 보지 않는다."""
    out = play(cfg, lambda t: [(1.0, -0.18)] if t < 2 else [], 8, workers=workers)
    assert bool(out[-1][1]["cones"]) == kept


def test_brief_false_detection_gets_no_id(cfg):
    def extra(t, name):
        return [detection("front", (0.8, -0.1), 0.12, cfg, cls="cone")] if name == "front" and 1 < t < 1.25 else []
    assert ids(play(cfg, lambda t: [], 3, extra=extra)) == set()


@pytest.mark.parametrize("camera", ["front", "rear"])
def test_orange_vest_is_not_a_cone(cfg, camera):
    """작업자의 조끼를 라바콘으로 찾은 박스는 라바콘보다 커서 버린다. 오래 보여도 번호가 없다."""
    ground = (0.8, -0.1) if camera == "front" else (-0.8, -0.1)
    def extra(t, name):
        return [detection(name, ground, 0.27, cfg, cls="cone")] if name == camera else []
    assert ids(play(cfg, lambda t: [], 3, extra=extra)) == set()


def test_cone_far_across_the_line_is_ignored(cfg):
    assert ids(play(cfg, lambda t: [(1.1, 0.15)], 3)) == set()


def test_cut_box_keeps_a_cone_but_does_not_make_one(cfg):
    """화면 옆에 잘린 박스는 번호가 있는 라바콘을 유지할 뿐, 새 번호를 만들거나 위치를 바꾸지 않는다."""
    whole = detection("front", (0.7, -0.1), 0.12, cfg, cls="cone")
    cut = dict(whole, bbox=[600, whole["bbox"][1], 640, whole["bbox"][3]], ground=[0.68, -0.05])
    out = play(cfg, lambda t: [], 8, extra=lambda t, name: [whole if t < 2 else cut] if name == "front" else [])
    before, after = ([m["cones"] for t, m in out if a < t < b][-1] for a, b in ((0, 2), (7, 8)))
    assert after == before and after[0]["visible"]
    assert ids(play(cfg, lambda t: [], 3, extra=lambda t, name: [cut] if name == "front" else [])) == set()
