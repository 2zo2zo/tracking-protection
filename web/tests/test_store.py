"""토픽 저장과 끊김 판단."""
import pytest

from communication import topics as T
from web.settings import load_config
from web.store import Store


@pytest.fixture
def s():
    return Store(load_config(), T.FIELDS)


def box(x):
    return dict(label="person", score=0.9, bbox=[x, 0, x + 10, 10])


def test_cameras_are_kept_apart(s):
    s.put(T.DETECTIONS, 10.0, dict(t=9.9, camera="front", boxes=[box(1)]), 10.0)
    s.put(T.DETECTIONS, 10.0, dict(t=9.9, camera="rear", boxes=[]), 10.0)
    s.put(T.LANE_POSE, 10.0, dict(t=9.9, camera="rear", ok=False, y=None, psi_deg=None), 10.0)
    out = s.snapshot(10.1)
    assert out["boxes"] == dict(front=dict(t=9.9, boxes=[box(1)]), rear=dict(t=9.9, boxes=[])) and out["pose"]["front"] is None and out["pose"]["rear"]["ok"] is False


@pytest.mark.parametrize("topic, data, limit", [
    (T.WHEELS, dict(t=1, fl=1, rl=1, fr=1, rr=1), 0.3), (T.ULTRASONICS, dict(side_f=None, side_d=0.2), 0.3),
    (T.MODE, dict(mode="AUTO"), 0.3), (T.VEHICLE_RISK, dict(t=1, level=0, ttc=None, distance=None, track_id=None), 1.0),
    (T.DETECTIONS, dict(t=1, camera="front", boxes=[]), 1.0)])
def test_old_values_disappear(s, topic, data, limit):
    s.put(topic, 10.0, data, 10.0)
    cam = data.get("camera")
    assert s.get(topic, 10.0 + limit - 0.05, cam) is not None and s.get(topic, 10.0 + limit + 0.05, cam) is None
    row = next(r for r in s.snapshot(10 + limit + 0.05)["topics"] if r["topic"] == topic)
    assert not row["ok"]


def test_lost_risk_is_not_level_zero(s):
    assert s.snapshot(10.0)["risk"] is None
    s.put(T.VEHICLE_RISK, 10.0, dict(t=1, level=0, ttc=None, distance=None, track_id=None), 10.0)
    assert s.snapshot(10.5)["risk"]["level"] == 0 and s.snapshot(11.1)["risk"] is None


@pytest.mark.parametrize("sent", [1.8e9, None, "1", True, float("nan")])
def test_wrong_clock_is_dropped(s, sent):
    assert not s.put(T.MODE, sent, dict(mode="AUTO"), 10.0)
    assert s.snapshot(10.0)["mode"] is None


def tracks(s, t, ids=(3,), only=4):
    full = ((T.WORKER_POSITION, dict(x=1.0, y=0.1)), (T.WORKER_VISIBLE, dict(visible=False)),
            (T.WORKER_LINE_DISTANCE, dict(dist_to_line=0.2)), (T.WORKER_LINE_TIME, dict(time_to_line=None)))
    for topic, value in full[:only]:
        s.put(topic, t, dict(t=t, workers=[dict(id=i, **value) for i in ids]), t)


def test_tracks_join_only_the_same_moment(s):
    tracks(s, 10.0)
    tracks(s, 10.1, (4,), only=2)       # 아직 다 안 온 순간의 값은 섞지 않는다
    assert s.snapshot(10.15)["tracks"] == [dict(id=3, x=1.0, y=0.1, visible=False, dist_to_line=0.2, time_to_line=None)]
    tracks(s, 10.2, ())
    assert s.snapshot(10.25)["tracks"] == [] and s.snapshot(10.6)["tracks"] is None


def test_tracker_lost_only_while_main_is_alive(s):
    assert s.snapshot(9.0)["tracker"] is None           # 아무것도 안 옴
    s.put(T.MODE, 10.0, dict(mode="AUTO"), 10.0)
    assert s.snapshot(10.0)["tracker"] is False         # main만 켜짐
    tracks(s, 10.0)
    assert s.snapshot(10.0)["tracker"] is True
    s.put(T.MODE, 10.4, dict(mode="AUTO"), 10.4)
    assert s.snapshot(10.4)["tracker"] is False         # 추적만 끊김
    tracks(s, 10.4, (), only=3)
    assert s.snapshot(10.4)["tracker"] is False         # 하나라도 안 오면 main은 카메라 값을 쓴다
    tracks(s, 10.4, ())
    assert s.snapshot(10.4)["tracker"] is True          # 작업자가 없는 것은 끊김이 아니다


def test_both_lost_is_never_shown_as_tracker_lost(s):
    s.put(T.MODE, 10.0, dict(mode="AUTO"), 10.0)
    tracks(s, 9.9)
    assert not [now for now in range(1000, 1300) if s.snapshot(now / 100)["tracker"] is False]
