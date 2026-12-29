"""detect_rate의 계산과 기록."""
import time
import types

import pytest

from worker_tracker.detect_rate import summary, watch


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


def test_watch_pairs_shot_with_result():
    """결과가 나오기 전에 새 화면이 찍혀도, 그 결과를 낸 화면의 시각과 짝짓는다."""
    now = time.monotonic()
    cam = types.SimpleNamespace(latest=(1, now, "a"))
    control = types.SimpleNamespace(cams={"front": cam}, person=types.SimpleNamespace(found={"front": (0, 0.0, [])}))
    events = watch(control)
    assert cam.read() == (1, "a")
    cam.latest = (2, now + 0.05, "b")
    control.person.found["front"] = (1, now + 0.2, [])
    assert events["front"] == [(now, now + 0.2)] and control.person.found["front"][0] == 1
