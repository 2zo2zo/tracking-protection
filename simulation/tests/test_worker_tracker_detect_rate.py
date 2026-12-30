"""detect_rate의 계산과 기록."""
import types

import pytest

from worker_tracker.detect_rate import WAIT, WARMUP, Found, Timer, summary


def test_rate_delay_and_gap():
    """0.1초마다 찍고 0.2초 뒤에 결과가 나오면 빈 시간은 0.3초다. 한 번 빠지면 0.4초가 된다."""
    s = summary([(t, t + 0.2) for t in (0, 0.1, 0.2, 0.4)], 0.25, 0.65, 0.35)
    assert s["rate"] == pytest.approx(7.5) and s["delay"] == pytest.approx(0.2)
    assert s["longest"] == pytest.approx(0.4) and (s["over"], s["count"]) == (1, 4)


def test_stalled_camera_shows():
    """재는 도중에 멈춘 카메라는 횟수가 줄고 빈 시간이 길게 나온다."""
    s = summary([(t / 10, t / 10 + 0.05) for t in range(20)], 0, 10, 0.3)
    assert s["rate"] == pytest.approx(2.0) and s["longest"] == pytest.approx(8.1) and s["over"] == 1


def test_no_result():
    assert summary([], 0, 1, 0.3) is None and summary([(0, 0.1)], 1, 2, 0.3) is None


def test_found_keeps_shot_and_result_time():
    found = Found({"front": (0, 0.0, [], 0.0)})
    found["front"] = (1, 5.2, [], 5.0)
    assert found.events == {"front": [(5.0, 5.2)]} and found["front"][0] == 1


def fake_control():
    c = types.SimpleNamespace(mode="STOP", steps=0)
    c.set_mode = lambda mode: setattr(c, "mode", mode)
    c.step = lambda: setattr(c, "steps", c.steps + 1)
    return c


def test_timer_changes_mode_after_first_results():
    """두 카메라에서 결과가 나온 뒤 AUTO로 바꾸고, 준비 시간과 재는 시간이 지나면 끝낸다."""
    now, c, events = [0.0], fake_control(), {"front": [(0, 0)], "rear": []}
    timer = Timer(c, events, "AUTO", 10, lambda: now[0])
    timer()
    assert c.mode == "STOP"
    events["rear"].append((0, 0))
    now[0] = 1.0
    timer()
    assert c.mode == "AUTO" and timer.start == 1.0 + WARMUP
    now[0] = timer.start + 10
    timer()
    now[0] += 0.1
    with pytest.raises(KeyboardInterrupt):
        timer()
    assert c.steps == 3 and not timer.changed


def test_timer_does_not_wait_forever():
    now, c = [0.0], fake_control()
    timer = Timer(c, {"front": [], "rear": []}, "AUTO", 10, lambda: now[0])
    now[0] = WAIT + 0.1
    timer()
    assert c.mode == "AUTO"


def test_timer_stops_when_mode_is_changed():
    now, c = [0.0], fake_control()
    timer = Timer(c, {"front": [1]}, "AUTO", 10, lambda: now[0])
    timer()
    c.mode = "STOP"
    with pytest.raises(KeyboardInterrupt):
        timer()
    assert timer.changed
