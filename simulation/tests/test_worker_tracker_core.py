"""worker_tracker/core.py의 추적 (설계서 ③의 1~3번)."""
import math

import pytest

import messages
from detector.ground import Ground
from fake import detection, events, line, tracker_config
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


@pytest.mark.parametrize("robot_x, x", [(0.3, 0.9), (1.7, 0.25)])        # 전방, 후방 카메라
def test_ignores_real_person(cfg, robot_x, x):
    """머리가 잘려도 보이는 부분만으로 PERSON_MAX_HEIGHT를 넘는 거리. 더 가까우면 축소 작업자와 구별하지 못한다."""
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


@pytest.mark.parametrize("watched, limit", [(0.3, "LOST_MAX"), (1.0, "LOST_KEEP")])
def test_disappeared_worker_is_removed(cfg, watched, limit):
    """보여야 하는 곳에서 사라지면 지운다. 몇 번 못 본 것은 잘못 찾은 것일 수 있어 더 빨리 지운다."""
    core, _ = play(cfg, [line((1.0, -0.3), (0, 0))], watched)
    last, keep = core.tracks_at(watched)[0]["last_seen"], cfg["WORKER_TRACKER"][limit]
    for t in (last + keep - 0.05, last + keep + 0.05):
        core.on_odom(messages.make_odom(0.3, -0.123, 0.0, t=t), t)
        for camera in messages.CAMERAS:     # 두 카메라가 찍었는데 없다
            core.on_detections(messages.make_detections(camera, [], t=t), t)
        assert bool(core.tracks_at(t)) == (t < last + keep)


CLOSE, FAR = (0.854, -0.203), (1.204, -0.265)       # 전방 카메라에서 한 줄로 겹쳐 보이는 두 곳


def hide_far(cfg, hidden, cone=False, side=0.0):
    """FAR에 선 사람이 2초부터 hidden초 동안 탐지되지 않는다. CLOSE에는 다른 사람이나 라바콘이 있다.

    side = CLOSE에 있는 것을 옆으로 옮긴 거리. (가려지기 전 ID, 다시 보인 뒤 ID, 가려진 끝의 workers 항목)을 돌려준다.
    """
    core, first, last, then = WorkerTrackerCore(cfg), None, None, None
    blocker = CLOSE[0], CLOSE[1] + side
    paths = [line(FAR, (0, 0))] + ([] if cone else [line(blocker, (0, 0))])
    for t, channel, msg in events(paths, 2.6 + hidden, cfg):
        if channel == "detections" and msg["camera"] == "front":
            objects = msg["objects"]
            if 2 < msg["t"] < 2 + hidden:
                objects = [o for o in objects if o["ground"][0] < 0.8]
            if cone:
                objects = objects + [detection("front", (blocker[0] - 0.3, blocker[1] + 0.123), 0.12, cfg, cls="cone")]
            msg = {**msg, "objects": objects}
        getattr(core, "on_" + channel)(msg, t)
        out = core.update(t) if channel == "detections" else None
        if out is None:
            continue
        lens = 0.3 + cfg["FRONT_CAM_X"]
        found = [w for w in out["workers"] if math.dist((w["x"] + lens, w["y"] - 0.123), FAR) < 0.1]
        if t < 2 and found:
            first = found[0]["id"]
        elif t < 2 + hidden:
            then = found[0] if found else None
        elif found:
            last = found[0]["id"]
    return first, last, then


@pytest.mark.parametrize("cone", [False, True])
def test_worker_behind_something_is_kept(cfg, cone):
    """다른 작업자나 라바콘 뒤에 가려지면 사각지대처럼 PREDICT_MAX까지 번호와 좌표를 유지한다."""
    first, last, then = hide_far(cfg, 4.0, cone)
    assert first == last is not None and then["visible"] is False
    first, last, then = hide_far(cfg, cfg["WORKER_TRACKER"]["PREDICT_MAX"] + 0.5, cone)
    assert then is None and last not in (None, first)


@pytest.mark.parametrize("gap", [0.2, 0.47])
def test_slow_detection_keeps_ids(cfg, gap):
    """카메라당 초당 2번만 탐지돼도 서 있는 사람의 번호가 그대로다. 떠난 사람은 사진 몇 장 안에 지운다."""
    core, spots, delay = WorkerTrackerCore(cfg), [(1.0, -0.2), (1.1, -0.45)], 0.28
    shots = sorted((i * gap + shift, camera) for i in range(round(10 / gap)) for camera, shift in (("front", 0), ("rear", gap / 2)))
    seen = {}       # 시각: 번호 목록
    for step in range(round(10 * 30)):
        t = step / 30
        core.on_odom(messages.make_odom(0.3, -0.123, 0.0, t=t), t)
        while shots and shots[0][0] + delay <= t:
            shot, camera = shots.pop(0)
            objects = [detection(camera, (x - 0.3, y + 0.123), 0.294, cfg) for x, y in spots] if shot < 7 else []
            core.on_detections(messages.make_detections(camera, [o for o in objects if o], t=shot), t)
        seen[t] = [k["id"] for k in core.tracks_at(t)]
    assert core.next_id == 3
    assert all(ids == [1, 2] for t, ids in seen.items() if 1 <= t <= 7)
    assert not any(ids for t, ids in seen.items() if t > 7 + 1.0 + delay + 2 * gap)        # LOST_KEEP과 사진 두 장


def test_worker_beside_someone_is_not_hidden(cfg):
    """앞사람이 옆으로 비켜 있으면 가려진 것이 아니므로, 안 보이면 지운다."""
    first, last, then = hide_far(cfg, 4.0, side=0.15)
    assert then is None and last not in (None, first)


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


# ---------- 실물 카메라 (coordinate.py의 값) ----------
def standing(cfg, seed):
    """0.3m 떨어져 서 있는 두 명을 6초 본다. (평균 추적 인원, 나온 ID 수)"""
    core, count = WorkerTrackerCore(cfg), []
    for t, channel, msg in events([line((1.2, -0.4), (0, 0)), line((1.5, -0.4), (0, 0))], 6, cfg,
                                  robot=lambda t: (0.4, -0.123), noise="distance", seed=seed):
        getattr(core, "on_" + channel)(msg, t)
        if channel == "detections" and t > 1:
            count.append(len(core.tracks_at(t)))
    return sum(count) / len(count), core.next_id - 1


def test_distance_noise_does_not_multiply_people(cfg):
    """위치 오차가 실물만큼 커도 두 명을 두 명 가까이로 센다."""
    fixed = tracker_config(POS_NOISE_FORWARD=[0.02, 0], POS_NOISE_SIDE=[0.02, 0], MATCH_MAX=0.15)
    noisy = [standing(cfg, seed) for seed in range(10)]
    assert sum(n for n, _ in noisy) / 10 < 2.5
    # 오차를 어디서나 2cm로 보면 크게 틀린다 (위 시험이 의미 있는지 확인). 잡음은 같게 둔다
    core, worst = WorkerTrackerCore(fixed), 0
    for t, channel, msg in events([line((1.2, -0.4), (0, 0)), line((1.5, -0.4), (0, 0))], 6, cfg,
                                  robot=lambda t: (0.4, -0.123), noise="distance"):
        getattr(core, "on_" + channel)(msg, t)
        worst = max(worst, len(core.tracks))
    assert worst > 4


def hidden_length(core, side):
    """로봇에서 오른쪽으로 side만큼 떨어져 뒤로 걷는 사람이 전방에서 사라져 후방에 나타날 때까지 걷는 거리."""
    def seen(camera, x):
        depth, across = camera.view(x, -side)
        return depth > camera.near and abs(across) < depth * camera.tan
    xs = [i / 200 for i in range(-400, 401)]
    return min(x for x in xs if seen(core.cameras["front"], x)) - max(x for x in xs if seen(core.cameras["rear"], x))


@pytest.mark.parametrize("hidden, same", [(0.7, True), (1.5, False)])
def test_passing_robot_with_real_camera_and_noise(hidden, same):
    """실물 카메라와 오차로 로봇 옆을 지나간 사람: 안 보인 시간이 PREDICT_MAX보다 짧으면 대부분 같은 ID, 길면 새 ID."""
    cfg, side, start, good = tracker_config(real_camera=True), 0.18, 0.9, 0
    length = hidden_length(WorkerTrackerCore(cfg), side)
    speed = length / (hidden * cfg["WORKER_TRACKER"]["PREDICT_MAX"])
    for seed in range(20):
        core, ids = play(cfg, [line((1.0 + start, -0.123 - side), (-speed, 0))], (2 * start + 0.2) / speed,
                         robot=lambda t: (1.0, -0.123), noise="distance", seed=seed)
        good += len(ids[0]) == 1 if same else len(ids[0]) > 1
    assert good >= 16, good


def test_far_detection_is_trusted_less(cfg):
    core = WorkerTrackerCore(cfg)
    near, far = (core._measure({"bbox": [0, 0, 9, 300], "ground": [x, 0.0]}, core.cameras["front"], 0.0)[1]
                 for x in (0.5, 1.5))
    assert far[0, 0] > near[0, 0] and far[1, 1] > near[1, 1]
    assert far[0, 0] ** 0.5 == pytest.approx(0.05 + 0.06 * (1.5 - cfg["FRONT_CAM_X"]) ** 2)


@pytest.mark.parametrize("yaw", [None, 10, -10])
def test_blind_spot_follows_camera_direction(yaw):
    """안 보이는 곳은 카메라가 틀어져 달린 각도를 따라간다. None = 실물 값."""
    cfg = tracker_config(real_camera=True)
    if yaw is not None:
        cfg["FRONT_CAM_YAW_DEG"] = yaw
    core, yaw, half = WorkerTrackerCore(cfg), cfg["FRONT_CAM_YAW_DEG"], cfg["FRONT_FOV_DEG"] / 2

    def blind(distance, degrees):
        angle = math.radians(degrees)
        return core._in_blind_spot(cfg["FRONT_CAM_X"] + distance * math.cos(angle), distance * math.sin(angle))

    for side in (1, -1):
        assert not blind(1.2, yaw + side * (half - 10)) and blind(1.2, yaw + side * (half + 5))
    assert blind(core.cameras["front"].near * 0.9, yaw)     # 카메라 정면이라도 너무 가까우면 발이 안 보인다


def test_cut_feet_are_between_camera_and_image_edge():
    """발이 화면 아래로 잘린 사람은 화면 끝의 바닥이 아니라 그보다 가까이 있는 것으로 본다."""
    cfg = tracker_config(real_camera=True)
    core = WorkerTrackerCore(cfg)
    near = core.cameras["front"].near       # 렌즈에서 화면 끝의 바닥까지
    true_x = cfg["FRONT_CAM_X"] + 0.55 * near
    for t, channel, msg in events([line((0.3 + true_x, -0.123), (0, 0))], 2, cfg):
        if channel == "detections" and msg["camera"] == "front":
            assert msg["objects"][0]["ground"][0] - true_x > 0.35 * near
        getattr(core, "on_" + channel)(msg, t)
    assert core.next_id == 2
    assert core.tracks_at(2)[0]["x"] - 0.3 == pytest.approx(true_x, abs=0.05)


@pytest.mark.parametrize("spot", [(0.8, 0.1), (1.0, -0.2), (1.5, -0.3), (1.5, 0.4)])
def test_fake_camera_matches_detector(spot):
    """시험용 탐지의 발 위치를 detector의 계산으로 되돌리면 같은 곳이다 (기울기까지 같은 카메라)."""
    cfg = tracker_config(real_camera=True)
    x1, _, x2, feet = detection("front", spot, 0.294, cfg)["bbox"]
    ground = Ground(cfg, "front", 640, 480)
    pixel = math.dist(ground.locate((x1 + x2) / 2, feet), ground.locate((x1 + x2) / 2, feet + 1))
    assert math.dist(ground.locate((x1 + x2) / 2, feet), spot) < pixel + 0.002      # 박스는 픽셀의 소수점을 버린다
