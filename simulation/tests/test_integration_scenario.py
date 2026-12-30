"""통합 자동 검증의 시나리오 진행: 모드를 켜기 전에 기다린 시간을 로봇이 멈춘 것으로 세지 않는다. (sim/scenario.py)"""
import pytest

from config import load_config
from sim.scenario import Stage, begin, come_near, drop_tracker, patrol

DT, READY = 0.1, 8.0        # READY = 각도 보정이 끝나는 때. 5초 넘게 STOP으로 서 있는다


class Clock(Stage):
    """창과 가상 보드 없이 시나리오만 진행한다. moves(모드를 켠 뒤 지난 시간) = 로봇이 움직이는가"""

    def __init__(self, moves):
        self.c, self.moves = load_config()["FEATURES"]["INTEGRATION"]["CHECK"], moves
        self.now = self.mode_t = 0.0
        self.still_since, self.keys, self.main, self.log = 0.0, [], {}, {"main": [], "marks": []}
        self.mode, self.on, self.direction = "STOP", None, 1

    def mark(self, text):
        self.log["marks"].append((self.now, text))

    def run(self, play, limit=200):
        for _ in range(int(limit / DT)):
            self.now += DT
            key = self._handle("check", mode=self.mode, ready=self.now > READY, direction=self.direction)
            if key == "3":
                self.mode, self.on = "AUTO", self.now
            moving = self.on is not None and self.moves(self.now - self.on)
            self.still_since = None if moving else self.still_since or self.now
            if self.on is not None:
                self.direction = 1 if (self.now - self.on) % 20 < 10 else -1
            try:
                next(play)
            except StopIteration:
                return [text for _, text in self.log["marks"]]
        raise AssertionError("끝나지 않음")

    def when(self, text):
        return next(t for t, name in self.log["marks"] if name == text)


def test_waiting_before_the_mode_is_not_stuck():
    """보정에 8초가 걸리고 모드를 켠 뒤 1초에 출발해도 네 번 돌아설 때까지 이어 간다."""
    s = Clock(lambda t: t > 1.0)
    marks = s.run(patrol(s))
    assert marks.count("turn") == 4 and "stuck" not in marks


def test_robot_that_never_starts_is_stuck():
    """모드를 켠 뒤에도 5초 동안 안 움직이면 멈춘 것이다. 5초가 되기 전에는 아니다."""
    s = Clock(lambda t: False)
    assert "stuck" in s.run(patrol(s))
    assert s.when("stuck") - s.on == pytest.approx(5.0, abs=0.5)


@pytest.mark.parametrize("starts, early", [(1.0, False), (999, True)])
def test_robot_stopped_early(starts, early):
    """6번: 다가오는 중이면 가까워질 때까지 기다리고, 정말 서 있을 때만 일찍 멈췄다고 적는다."""
    class Person:
        def go(self, *_, **__):
            pass

    def play(s):
        yield from begin(s, "3")
        yield from come_near(s, Person(), 0.1, False)
    s = Clock(lambda t: t > starts)
    s.ahead = lambda _: 1.5 - 0.2 * max(0.0, s.now - s.on - starts)
    assert ("robot stopped early" in s.run(play(s))) == early


@pytest.mark.parametrize("blocks", [True, False])
def test_tracker_is_killed_only_while_blocking(blocks):
    """13c, 13d: main이 막기 시작하고 잠깐 뒤에 끈다. 시작하지 않으면 끄지 않고, 판정은 시험되지 않음이 된다."""
    def play(s):
        yield from begin(s, "3")
        s.start = s.now
        s.wanted = yield from drop_tracker(s, "guard", "CUT_IN")
    s = Clock(lambda t: True)
    handle = s._handle
    s._handle = lambda op, **a: handle(op, guard="CUT_IN" if blocks and s.on and s.now - s.on > 4 else "NORMAL", **a)
    marks = s.run(play(s))
    assert s.wanted == blocks and ("kill worker_tracker" in marks) == blocks and ("not blocking" in marks) != blocks
    if blocks:
        assert s.when("kill worker_tracker") - s.when("blocking") == pytest.approx(s.c["DROP_AFTER"], abs=0.15)
