"""worker_tracker/core.py의 판단 (설계서 ③의 4~7번)."""
import math

import pytest

import messages
from fake import events, line, tracker_config, walk_then_stop
from worker_tracker.core import WorkerTrackerCore

ROBOT = (0.9, -0.123)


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
    (0.25, 0.40, ["observe", "approach", "block"]),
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
    assert changes([m["target_id"] for _, m in out]) == [None, 1, None]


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


# ---------- 대상 ----------
def test_target_is_the_one_reaching_line_first(cfg):
    """라인에 더 가까운 사람이 아니라 먼저 도달할 사람을 고른다."""
    core = WorkerTrackerCore(cfg)
    paths = [line((1.3, -0.38), (0, 0.08)), line((1.7, -0.55), (0, 0.2))]
    for t, channel, msg in events(paths, 1, cfg, robot=lambda t: ROBOT):
        getattr(core, "on_" + channel)(msg, t)
    m = core.update(1.0)        # 두 사람이 같은 순간에 처음으로 접근 구간이 된다
    slow, fast = sorted(m["workers"], key=lambda w: w["x"])
    assert slow["zone"] == fast["zone"] == "approach"
    assert slow["dist_to_line"] < fast["dist_to_line"]
    assert m["target_id"] == fast["id"]


def test_target_stays_until_observe(cfg):
    """대상이 정해진 뒤 더 빨리 도달할 사람이 나타나도, 둘 다 approach면 바꾸지 않는다."""
    slow = line((1.3, -0.46), (0, 0.08))
    out = run(cfg, [slow, lambda t: (1.7, -0.55 + 0.2 * max(0, t - 1))], 2.3)
    assert changes([m["target_id"] for _, m in out]) == [None, at(out, 2)["target_id"]]
    target = next(w for w in out[-1][1]["workers"] if w["id"] == out[-1][1]["target_id"])
    assert target["x"] == pytest.approx(0.4, abs=0.05)
    assert all(w["zone"] != "observe" for w in out[-1][1]["workers"])


def late_walker(t):
    """4초부터 라인 앞 0.2m까지 갔다가, 7초부터 0.33m로 물러난다."""
    y = -0.55 + 0.2 * min(max(0, t - 4), 1.75)
    return 1.7, y - 0.1 * min(max(0, t - 7), 1.3)


def worker_at(m, x):
    """로봇 좌표 x에 가장 가까운 작업자."""
    return min(m["workers"], key=lambda w: abs(w["x"] - x))


def test_target_changes_to_worker_in_block(cfg):
    """A가 접근 구간에 멈춰 있는 동안 B가 차단 구간에 들어가면 대상이 B로 바뀐다."""
    out = run(cfg, [walk_then_stop((1.3, -0.5), (1.3, -0.35), 0.12), late_walker], 10)
    a, b = worker_at(at(out, 3), 0.4)["id"], worker_at(at(out, 3), 0.8)["id"]
    assert changes([m["target_id"] for _, m in out]) == [None, a, b]        # 한 번만 바뀐다
    first = next(m for _, m in out if m["target_id"] == b)
    assert worker_at(first, 0.4)["zone"] == "approach" and worker_at(first, 0.8)["zone"] == "block"
    assert worker_at(out[-1][1], 0.8)["zone"] == "approach"                 # B가 물러나도 A로 되돌아가지 않는다


def test_target_prefers_block_over_faster_approach(cfg):
    """처음 고를 때도 이미 차단 구간에 서 있는 사람이 먼저다."""
    core = WorkerTrackerCore(cfg)
    paths = [line((1.3, -0.22), (0, 0)), line((1.7, -0.55), (0, 0.25))]
    for t, channel, msg in events(paths, 0.9, cfg, robot=lambda t: ROBOT):
        getattr(core, "on_" + channel)(msg, t)
    m = core.update(0.9)
    assert (worker_at(m, 0.4)["zone"], worker_at(m, 0.8)["zone"]) == ("block", "approach")
    assert m["target_id"] == worker_at(m, 0.4)["id"]


# ---------- 우측 초음파 ----------
BESIDE = (0.9, -0.32)       # 로봇 옆. 라인까지 0.32m라 거리만으로는 block이 아니다


def test_target_held_by_robot_is_not_abandoned(cfg):
    """초음파로 확인하며 막고 있는 사람은 다른 사람이 차단 구간에 와도 놓지 않는다."""
    path = walk_then_stop((1.5, -0.54), BESIDE, 0.3)
    out = run(cfg, [path, late_walker], 7, right=lambda t: 0.10 if t > 2 else None)
    held = at(out, 3)["target_id"]
    assert worker_at(at(out, 6.5), 0.8)["zone"] == "block"
    assert {m["target_id"] for t, m in out if t > 3} == {held}
    assert worker_at(at(out, 6.5), 0)["id"] == held


def test_ultrasonic_blocks_and_holds_target(cfg):
    """로봇 옆까지 다가와 막혀 선 사람은 PREDICT_MAX가 지나도 대상으로 남는다."""
    path = walk_then_stop((1.5, -0.54), BESIDE, 0.3)        # 약 2.1초에 도착
    out = run(cfg, [path], 18, right=lambda t: 0.10 if 2 < t < 11 else None)
    assert at(out, 1.6)["workers"][0]["zone"] == "approach"
    for t in (2.4, 6, 10.5):
        m = at(out, t)
        assert m["target_id"] == 1
        assert (m["workers"][0]["zone"], m["workers"][0]["visible"]) == ("block", False)
    assert at(out, 17)["workers"] == []         # 초음파에서 사라지고 5초 뒤


@pytest.mark.parametrize("right", [0.20, None])
def test_ultrasonic_far_or_missing_does_not_block(cfg, right):
    out = run(cfg, [walk_then_stop((1.5, -0.54), BESIDE, 0.3)], 2.3, right=lambda t: right)
    assert out[-1][1]["target_id"] == 1
    assert "block" not in [w["zone"] for _, m in out for w in m["workers"]]


def test_ultrasonic_ignores_target_away_from_robot(cfg):
    out = run(cfg, [walk_then_stop((1.4, -0.52), (1.4, -0.35), 0.12)], 3, right=lambda t: 0.10)
    assert out[-1][1]["target_id"] == 1
    assert out[-1][1]["workers"][0]["zone"] == "approach"


# ---------- 출력 ----------
def test_all_workers_are_sent_in_either_mode(cfg):
    paths = [line((x, -0.5), (0, 0)) for x in (0.1, 1.3, 1.7)]
    for mode in ("guard_line", "follow_worker"):
        out = run({**cfg, "mode": mode}, paths, 1)
        assert len(out[-1][1]["workers"]) == 3
        assert out[-1][1]["target_id"] is None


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
    assert [worker["x"], worker["y"]] == pytest.approx(ground, abs=0.005)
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
    assert last["zone"] == "approach" and not last["visible"] and at(out, 5)["target_id"] == last["id"]
    assert last["dist_to_line"] >= cfg["ZONE_BLOCK"]


def test_block_seen_by_camera_stays_block_when_hidden(cfg):
    """카메라로 차단 구간을 확인한 사람은 사각지대에 들어가도 block이다."""
    out = run(cfg, [walk_then_stop((1.4, -0.22), (0.95, -0.22), 0.2)], 4)
    hidden = [w for _, m in out for w in m["workers"] if not w["visible"]]
    assert hidden and {w["zone"] for w in hidden} == {"block"}


def test_hidden_worker_blocks_when_seen_again(cfg):
    """사각지대에서 라인 쪽으로 가다가 후방 카메라에 다시 보이면 바로 block이 된다."""
    out = run(cfg, [line((1.5, -0.42), (-0.3, 0.06))], 4)
    seen_again = next(t for t, m in out if t > 2 and m["workers"] and m["workers"][0]["visible"]
                      and m["workers"][0]["x"] < 0)
    assert "block" not in [w["zone"] for t, m in out if t < seen_again for w in m["workers"]]
    assert at(out, seen_again + 0.2)["workers"][0]["zone"] == "block"


def test_held_position_follows_ultrasonic(cfg):
    """초음파로 붙잡은 동안 위치를 초음파 값으로 고친다. 로봇이 움직여도 옆에 있는 것으로 나온다."""
    out = run(cfg, [walk_then_stop((1.5, -0.54), BESIDE, 0.3)], 9,
              right=lambda t: None if t < 2 else 0.12 - 0.02 * min(1.0, max(0.0, (t - 4) / 2)),
              robot=lambda t: (0.9 - 0.03 * max(0.0, t - 4), -0.123))
    for t, right in ((3.8, 0.12), (8.5, 0.10)):
        w = at(out, t)["workers"][0]
        assert w["zone"] == "block"
        assert (w["x"], w["y"]) == pytest.approx((cfg["RIGHT_US_X"], cfg["RIGHT_US_Y"] - right), abs=0.03)
