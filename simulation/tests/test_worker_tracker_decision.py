"""worker_tracker/core.py의 판단 (설계서 ③의 4~5번, 다음 움직임)."""
import math
import random

import numpy as np
import pytest

import messages
from fake import events, line, tracker_config, walk_then_stop
from worker_tracker.core import WorkerTrackerCore
from worker_tracker.kalman import ConstantVelocityKalman

ROBOT = (0.9, -0.123)
LENS = tracker_config()["FRONT_CAM_X"]      # 메시지의 x = 로봇 중심에서 잰 x - LENS


@pytest.fixture(scope="module")
def cfg():
    return tracker_config()


def run(cfg, paths, duration, **options):
    """[(t, workers 메시지)]. 탐지를 받을 때마다 update를 부른다. 형식도 매번 검사한다."""
    options.setdefault("robot", lambda t: ROBOT)
    core, out = WorkerTrackerCore(cfg), []
    for t, channel, msg in events(paths, duration, cfg, **options):
        getattr(core, "on_" + channel)(msg, t)
        if channel == "detections" and (result := core.update(t)) is not None:
            assert messages.validate("workers", result) == []
            out.append((t, result))
    return out


def changes(values):
    """이어지는 같은 값을 하나로 줄인다."""
    return [v for i, v in enumerate(values) if i == 0 or v != values[i - 1]]


def at(out, t):
    return next(m for time, m in out if time >= t)


# ---------- 구간 ----------
@pytest.mark.parametrize("noise, miss", [(0, 0), (0.02, 0.2)])
def test_zone_order_when_walking_to_line(cfg, noise, miss):
    for seed in range(10):
        out = run(cfg, [line((1.4, -0.55), (0, 0.12))], 4, noise=noise, miss=miss, seed=seed)
        # 첫 프레임의 탐지가 빠지면 그때는 목록이 비어 있다
        assert changes([w["zone"] for _, m in out for w in m["workers"]]) == ["observe", "approach", "block"], seed
        if not noise:
            for t, m in out:
                assert m["workers"][0]["dist_to_line"] == pytest.approx(0.55 - 0.12 * t, abs=0.02)


@pytest.mark.parametrize("border, start, zones", [
    (0.45, 0.55, ["observe", "approach"]),
    (0.20, 0.40, ["observe", "approach", "block"]),
])
def test_zone_does_not_flicker_at_border(cfg, border, start, zones):
    """경계까지 걸어온 뒤 경계 앞뒤 1.5cm를 계속 오간다."""
    walk = (start - border) / 0.12

    def path(t):
        if t < walk:
            return 1.4, -start + 0.12 * t
        return 1.4, -border + 0.015 * math.sin(2 * (t - walk))
    out = run(cfg, [path], 15)
    assert changes([m["workers"][0]["zone"] for _, m in out]) == zones


def test_returns_to_observe_when_leaving(cfg):
    path = walk_then_stop((1.4, -0.3), (1.4, -0.55), 0.12)
    out = run(cfg, [lambda t: (1.4, -0.5 + 0.12 * t) if t < 5 / 3 else path(t - 5 / 3)], 5)
    assert changes([m["workers"][0]["zone"] for _, m in out]) == ["observe", "approach", "observe"]


def test_standing_or_leaving_worker_is_not_approaching(cfg):
    out = run(cfg, [line((1.4, -0.35), (0, 0)), line((1.8, -0.35), (0, -0.05))], 3)
    assert {w["zone"] for _, m in out for w in m["workers"]} == {"observe"}


def test_worker_over_the_line_is_block(cfg):
    out = run(cfg, [line((1.4, -0.3), (0, 0.12))], 5)
    assert out[-1][1]["workers"][0]["zone"] == "block"
    assert out[-1][1]["workers"][0]["dist_to_line"] == pytest.approx(0.3, abs=0.02)


# ---------- 사각지대 ----------
def test_blind_spot_1_5s_keeps_id(cfg):
    """로봇 옆을 전방에서 후방으로 지나간다. 안 보이는 시간이 약 1.5초."""
    out = run(cfg, [line((1.7, -0.323), (-0.42, 0))], 3.5)
    assert {w["id"] for _, m in out for w in m["workers"]} == {1}
    assert changes([m["workers"][0]["visible"] for _, m in out]) == [True, False, True]


def test_blind_spot_is_removed_after_predict_max(cfg):
    """사각지대로 들어가 나오지 않으면 PREDICT_MAX(5초) 뒤에 지운다."""
    out = run(cfg, [walk_then_stop((1.3, -0.323), (0.95, -0.323), 0.1)], 9)
    lost = 0.18 / 0.1       # 화각(x=0.9+0.104+0.115)을 벗어나는 시각
    for after in (1.5, 4.5):
        worker = at(out, lost + after)["workers"][0]
        assert worker["id"] == 1 and worker["visible"] is False
    assert at(out, lost + 5.5)["workers"] == []


# ---------- 다음 움직임 ----------
@pytest.mark.parametrize("velocity, move", [
    ((0, 0.12), "to_line"), ((0, -0.12), "away"), ((0.15, 0), "along"), ((-0.15, 0), "along"), ((0, 0), "still"),
    ((0.15, 0.1), "to_line")])       # 비스듬히 걸어도 라인 쪽이 먼저
def test_move_direction(cfg, velocity, move):
    out = run(cfg, [line((1.4, -0.45), velocity)], 2)
    moves = [m["workers"][0]["move"] for t, m in out if t > 1.4]
    assert moves.count(move) >= 0.8 * len(moves)        # 느린 걸음은 잠깐 멈춤으로 보일 수 있다


def test_move_probs_cover_every_case(cfg):
    """네 가지를 모두 보내고 합은 1이다. move는 그중 가장 큰 것이다."""
    out = run(cfg, [walk_then_stop((1.2, -0.55), (1.2, -0.3), 0.12), line((1.5, -0.5), (0.1, 0.0))], 5)
    workers = [w for _, m in out for w in m["workers"]]
    assert workers
    for w in workers:
        probs = w["move_probs"]
        assert set(probs) == set(messages.MOVES) and sum(probs.values()) == pytest.approx(1)
        assert min(probs.values()) >= 0 and probs[w["move"]] == max(probs.values())


def test_move_probs_survive_rounding(cfg):
    """한쪽으로 확실해도 계산 오차로 1을 넘지 않는다. 넘으면 메시지를 만들 때 오류가 난다."""
    core = WorkerTrackerCore(cfg)
    core._add(1.0, -0.3, np.eye(2) * 0.001, 0)
    track = core.tracks[0]
    track.quick.P[2, 2] = track.quick.P[3, 3] = 0.02 ** 2
    for i in range(400):
        track.quick.x[2:] = math.cos(i) * i / 400, math.sin(i) * i / 400
        assert max(core._move_probs(track).values()) <= 1


def test_move_probs_follow_the_walk(cfg):
    """걸어올 때는 라인 쪽이, 멈춘 뒤에는 멈춤이 커진다."""
    out = run(cfg, [walk_then_stop((1.4, -0.55), (1.4, -0.3), 0.12)], 5)       # 약 2.1초에 멈춘다
    walking, stopped = (at(out, t)["workers"][0]["move_probs"] for t in (1.9, 4.5))
    assert walking["to_line"] > 0.5 > walking["still"] and walking["to_line"] > 4 * walking["away"]
    assert stopped["still"] > 0.5 and stopped["to_line"] < 0.3


def test_move_probs_fade_while_hidden(cfg):
    """안 보이는 동안에는 점점 덜 확신한다."""
    out = run(cfg, [walk_then_stop((1.5, -0.54), BESIDE, 0.3)], 6)
    hidden = [max(m["workers"][0]["move_probs"].values()) for _, m in out if m["workers"] and not m["workers"][0]["visible"]]
    assert len(hidden) > 20 and hidden[-1] < hidden[0]


def test_enter_prob_orders_workers(cfg):
    """곧 들어올 사람 > 가까이 서 있는 사람 > 멀리 서 있거나 멀어지는 사람. 차단 구간 안이면 1이다."""
    paths = [line((1.2, -0.57), (0, 0.155)), line((1.4, -0.28), (0, 0)), line((1.6, -0.5), (0, 0)),
             line((1.75, -0.3), (0, -0.1)), line((1.95, -0.1), (0, 0))]
    m = at(run(cfg, paths, 2.2), 2)
    walking, near, far, leaving, inside = (worker_at(m, x)["enter_prob"] for x in (0.3, 0.5, 0.7, 0.65, 1.05))
    assert inside == 1.0 and walking > 0.7 and walking > near > far and leaving < 0.3 and far < 0.05


def test_new_worker_is_uncertain(cfg):
    """막 발견한 사람은 속도를 모르므로 어느 가능성도 크다고 하지 않는다."""
    worker = run(cfg, [line((1.4, -0.35), (0, 0))], 0.2)[0][1]["workers"][0]
    assert max(worker["move_probs"].values()) < 0.4 and 0.1 < worker["enter_prob"] < 0.9


def late_walker(t):
    """4초부터 라인 앞 0.15m까지 걸어간다."""
    return 1.7, -0.55 + 0.2 * min(max(0, t - 4), 2)


def worker_at(m, x):
    """로봇 중심에서 앞으로 x인 곳에 가장 가까운 작업자."""
    return min(m["workers"], key=lambda w: abs(w["x"] + LENS - x))


def test_never_picks_a_target(cfg):
    """가장 위험한 작업자는 다른 프로그램이 고른다. 구간은 사람마다 따로 정한다."""
    out = run(cfg, [line((1.3, -0.15), (0, 0)), late_walker], 7, right=lambda t: 0.10)
    assert {m["target_id"] for _, m in out} == {None}
    assert (worker_at(at(out, 3), 0.4)["zone"], worker_at(at(out, 3), 0.8)["zone"]) == ("block", "observe")
    assert [w["zone"] for w in out[-1][1]["workers"]] == ["block", "block"]


# ---------- 우측 초음파 ----------
BESIDE = (0.9, -0.32)       # 로봇 옆. 라인까지 0.32m라 거리만으로는 block이 아니다


def test_ultrasonic_keeps_worker_beside_robot(cfg):
    """로봇 옆까지 다가와 선 사람은 초음파가 재는 동안 PREDICT_MAX가 지나도 남는다. 구간은 거리로만 정한다."""
    path = walk_then_stop((1.5, -0.54), BESIDE, 0.3)        # 약 2.1초에 도착
    out = run(cfg, [path], 18, right=lambda t: 0.10 if 2 < t < 11 else None)
    for t in (2.4, 6, 10.5):
        worker, = at(out, t)["workers"]
        assert worker["id"] == 1 and not worker["visible"] and worker["zone"] != "block"
    assert at(out, 10.5)["workers"][0]["move"] == "still"
    assert at(out, 17)["workers"] == []         # 초음파에서 사라지고 5초 뒤


@pytest.mark.parametrize("right", [0.20, None])
def test_ultrasonic_far_or_missing_does_not_keep(cfg, right):
    out = run(cfg, [walk_then_stop((1.5, -0.54), BESIDE, 0.3)], 9, right=lambda t: right)
    assert out[-1][1]["workers"] == []


def test_ultrasonic_corrects_only_the_nearest(cfg):
    """초음파는 한 명만 잰다. 로봇 옆에 없는 사람의 위치는 건드리지 않는다."""
    out = run(cfg, [walk_then_stop((1.5, -0.54), BESIDE, 0.3), line((1.7, -0.5), (0, 0))], 8,
              right=lambda t: 0.10 if t > 2 else None)
    beside, other = (worker_at(out[-1][1], x) for x in (0, 0.8))
    assert beside["y"] == pytest.approx(cfg["RIGHT_US_Y"] - 0.10, abs=0.03)
    assert (other["x"], other["y"]) == pytest.approx((0.8 - LENS, -0.377), abs=0.03) and other["visible"]


# ---------- 출력 ----------
def test_all_workers_are_sent_in_either_mode(cfg):
    paths = [line((x, -0.5), (0, 0)) for x in (0.1, 1.3, 1.7)]
    for mode in ("guard_line", "follow_worker"):
        out = run({**cfg, "mode": mode}, paths, 1)
        assert len(out[-1][1]["workers"]) == 3


@pytest.mark.parametrize("yaw", [0.0, 0.3])
def test_x_starts_under_the_front_lens(cfg, yaw):
    """렌즈 바로 아래 바닥이 x = 0이다. 축은 카메라가 틀어진 방향이 아니라 로봇 정면이다."""
    core, person = WorkerTrackerCore({**cfg, "FRONT_CAM_YAW_DEG": 8.35}), [0.7, -0.2]     # 렌즈 아래에서 잰 위치
    detected = messages.make_object("person", 0.8, [0, 0, 0, 0], [person[0] + LENS, person[1]])
    core.on_odom(messages.make_odom(0.4, -0.123, yaw, t=0), 0)
    core.on_detections(messages.make_detections("front", [detected], t=0), 0)
    core.on_detections(messages.make_detections("rear", [], t=0), 0)
    worker, = core.update(0)["workers"]
    assert [worker["x"], worker["y"]] == pytest.approx(person, abs=1e-6)


def test_output_uses_robot_coordinates(cfg):
    """로봇이 움직이고 돌아가 있어도 위치는 로봇 좌표, 속도는 바닥 기준이다."""
    core, yaw = WorkerTrackerCore(cfg), 0.1
    for i in range(30):
        t = i / 15
        rx = 0.3 + 0.2 * t
        dx, dy = 1.5 - rx, -0.4 + 0.123
        ground = [math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy]
        core.on_odom(messages.make_odom(rx, -0.123, yaw, t=t), t)
        person = messages.make_object("person", 0.8, [0, 0, 0, 0], ground)
        core.on_detections(messages.make_detections("front", [person], t=t), t)
        core.on_detections(messages.make_detections("rear", [], t=t), t)
    worker = core.update(t)["workers"][0]
    assert [worker["x"] + LENS, worker["y"]] == pytest.approx(ground, abs=0.005)
    assert [worker["vx"], worker["vy"]] == pytest.approx([0, 0], abs=0.01)
    assert worker["dist_to_line"] == pytest.approx(0.4, abs=0.005)


@pytest.mark.parametrize("silent", ["odom", "front", "rear"])
def test_no_output_when_input_stops(cfg, silent):
    core = WorkerTrackerCore(cfg)
    for t, channel, msg in events([line((1.4, -0.4), (0, 0))], 2, cfg, robot=lambda t: ROBOT):
        if t < 1 or silent not in (channel, msg.get("camera")):
            getattr(core, "on_" + channel)(msg, t)
        if t == 1:
            assert core.update(t)["workers"]
    assert core.update(1.95) is None


# ---------- 안 보이는 동안의 예측 ----------
def test_prediction_alone_does_not_block(cfg):
    """라인으로 걷다가 사각지대에서 0.34m 앞에 멈춘 사람: 볼 수 없으니 approach로 둔다."""
    out = run(cfg, [walk_then_stop((1.35, -0.52), (1.05, -0.34), 0.15)], 6)
    assert "block" not in [w["zone"] for _, m in out for w in m["workers"]]
    last = at(out, 5)["workers"][0]
    assert last["zone"] == "approach" and not last["visible"] and last["enter_prob"] < 1
    assert last["dist_to_line"] >= cfg["ZONE_BLOCK"]


def test_block_seen_by_camera_stays_block_when_hidden(cfg):
    """카메라로 차단 구간을 확인한 사람은 사각지대에 들어가도 block이다."""
    out = run(cfg, [walk_then_stop((1.4, -0.17), (0.95, -0.17), 0.2)], 4)
    hidden = [w for _, m in out for w in m["workers"] if not w["visible"]]
    assert hidden and {w["zone"] for w in hidden} == {"block"}


def test_hidden_worker_blocks_when_seen_again(cfg):
    """사각지대에서 라인 쪽으로 가다가 후방 카메라에 다시 보이면 바로 block이 된다."""
    out = run(cfg, [line((1.5, -0.42), (-0.3, 0.09))], 4)
    seen_again = next(t for t, m in out if t > 2 and m["workers"] and m["workers"][0]["visible"]
                      and m["workers"][0]["x"] + LENS < 0)
    assert "block" not in [w["zone"] for t, m in out if t < seen_again for w in m["workers"]]
    assert at(out, seen_again + 0.2)["workers"][0]["zone"] == "block"


def test_held_position_follows_ultrasonic(cfg):
    """초음파로 붙잡은 동안 위치를 초음파 값으로 고친다. 로봇이 움직여도 옆에 있는 것으로 나온다."""
    out = run(cfg, [walk_then_stop((1.5, -0.54), BESIDE, 0.3)], 9,
              right=lambda t: None if t < 2 else 0.12 - 0.02 * min(1.0, max(0.0, (t - 4) / 2)),
              robot=lambda t: (0.9 - 0.03 * max(0.0, t - 4), -0.123))
    for t, right in ((3.8, 0.12), (8.5, 0.10)):
        w = at(out, t)["workers"][0]
        assert (w["x"], w["y"]) == pytest.approx((cfg["RIGHT_US_X"] - LENS, cfg["RIGHT_US_Y"] - right), abs=0.03)


# ---------- 라인 도달 시간 ----------
@pytest.mark.parametrize("speed", [0.1, 0.2])
def test_time_to_line(cfg, speed):
    """곧장 걸어오는 사람은 실제로 닿을 때까지 남은 시간이 나오고, 라인을 넘으면 0이다."""
    arrive = 0.45 / speed
    out = run(cfg, [line((1.4, -0.45), (0, speed))], arrive + 0.5, noise=0.01)
    for t, m in out:
        if 1 < t < arrive - 0.1:
            assert m["workers"][0]["time_to_line"] == pytest.approx(arrive - t, abs=0.25 * (arrive - t) + 0.15), t
    assert out[-1][1]["workers"][0]["time_to_line"] == 0


@pytest.mark.parametrize("velocity", [(0, 0), (0.1, 0), (0, -0.05)])
def test_no_time_to_line_unless_approaching(cfg, velocity):
    """서 있거나, 라인을 따라 걷거나, 멀어지는 사람은 닿는 시간이 없다."""
    out = run(cfg, [line((1.4, -0.3), velocity)], 4)
    assert out and all(m["workers"][0]["time_to_line"] is None for _, m in out)


# ---------- 작은 움직임 ----------
def approach_share(cfg, path, hz, seconds, runs=200):
    """필터에 흔들리는 측정값을 넣어, seconds초 안에 라인으로 다가온다고 본 비율. path = 움직이기 시작한 뒤의 y 이동."""
    p, core = cfg["WORKER_TRACKER"], WorkerTrackerCore(cfg)
    rng, noise, count = random.Random(1), 0.042, 0       # 카메라 앞 0.6 m의 좌우 오차 설정값
    R = np.diag([0.072 ** 2, noise ** 2])
    for _ in range(runs):
        kf = ConstantVelocityKalman(0.6, -0.5, 0, p["POS_NOISE"], p["ACCEL_NOISE"], p["INIT_SPEED_STD"], R)
        seen = False
        for i in range(1, round((4 + seconds) * hz)):
            t = i / hz
            kf.predict(t)
            kf.update(0.6, -0.5 + path(max(0.0, t - 4)) + rng.gauss(0, noise), R)
            seen = seen or t > 4 and core._closing(kf.x[3], kf.vy_std())
        count += seen
    return count / runs


@pytest.mark.parametrize("hz", [7.5, 15])
def test_small_movement_is_not_an_approach(cfg, hz):
    """5 cm 옮기고 서거나 제자리에서 2 cm씩 흔들리는 것은 라인으로 다가오는 것이 아니다."""
    assert approach_share(cfg, lambda t: min(0.05, 0.14 * t), hz, 6) <= 0.05
    assert approach_share(cfg, lambda t: 0.02 * math.sin(math.pi * t), hz, 6) <= 0.05


@pytest.mark.parametrize("hz", [7.5, 15])
def test_real_walk_is_still_an_approach(cfg, hz):
    """실제로 걸어오면 늦지 않게 알아챈다."""
    assert approach_share(cfg, lambda t: 0.14 * t, hz, 1.8) >= 0.95
    assert approach_share(cfg, lambda t: 0.20 * t, hz, 1.4) >= 0.95
