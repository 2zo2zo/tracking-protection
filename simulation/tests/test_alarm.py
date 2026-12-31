"""vehicle_risk/node.py와 alarm을 실제 ZeroMQ로 이어 본다. 보드 출력은 test_parts.py에서 시험한다."""
import threading
import time

import pytest

import messages
from alarm.__main__ import STATUS, kind, pattern
from alarm.__main__ import run as run_alarm
from alarm.backend import RED, YELLOW, ConsoleBackend
from bus import Publisher, Subscriber
from fake import vehicle_config
from tools.fake_publisher import make_items, publish
from vehicle_risk.core import VehicleRiskCore
from vehicle_risk.node import dispatch
from vehicle_risk.node import run as run_vehicle_risk


@pytest.fixture
def cfg():
    c = vehicle_config()
    c["PORTS"] = {k: v + 9000 for k, v in c["PORTS"].items()}      # 켜져 있는 프로그램과 겹치지 않게
    return c


@pytest.fixture
def program(cfg):
    """프로그램의 run을 켜고, 시험이 끝나면 끈다."""
    stop, threads = threading.Event(), []

    def start(run, **options):
        threads.append(threading.Thread(target=run, args=(cfg, lambda: not stop.is_set()), kwargs=options))
        threads[-1].start()
    yield start
    stop.set()
    for t in threads:
        t.join(5)
    assert not any(t.is_alive() for t in threads)


class Recorder:
    """받은 출력을 [(시각, 색, 부저, 설명)]으로 모은다."""

    def __init__(self):
        self.log, self.closed = [], False

    def apply(self, color, beep, status):
        self.log.append((time.monotonic(), color, beep, status))

    def close(self):
        self.closed = True


def statuses(log):
    names = {v: k for k, v in STATUS.items()}
    out = [names[status] for *_, status in log]
    return [v for i, v in enumerate(out) if i == 0 or v != out[i - 1]]


def test_vehicle_approach_reaches_alarm(cfg, program):
    """가짜 차량 -> vehicle_risk -> alarm: 노랑 점등, 노랑 깜빡임, 빨강과 부저가 차례로 나온다."""
    rec, sub = Recorder(), Subscriber(cfg, ("vehicle_risk",))
    program(run_alarm, backend=rec)
    program(run_vehicle_risk)
    sender = threading.Thread(target=publish, args=(cfg, make_items(cfg, "vehicle_approach")))
    sender.start()
    got = []
    while sender.is_alive():
        got += [m for _, m in sub.poll(0.05)]
    sub.close()

    assert statuses(rec.log) == ["fault", "off", "caution", "warn", "danger", "off"]
    seen = {name: {(c, b) for _, c, b, s in rec.log if s == STATUS[name]} for name in STATUS}
    assert seen["caution"] == {(YELLOW, False)}                             # 점등
    assert {c for c, _ in seen["warn"]} == {YELLOW, None}                   # 깜빡임
    assert {b for _, b in seen["warn"]} == {True, False}                    # 짧게 반복
    assert seen["danger"] == {(RED, True), (None, True)}                    # 빨강 깜빡임, 부저 연속
    assert (len(got) - 1) / (got[-1]["t"] - got[0]["t"]) == pytest.approx(15, rel=0.1)


def test_fault_when_messages_stop(cfg, program):
    """1초 동안 메시지가 없으면 빨강 점등."""
    rec = Recorder()
    pubs = [Publisher(cfg, p, watch=True) for p in ("vehicle_risk", "behavior_manager")]
    try:
        program(run_alarm, backend=rec)
        assert pubs[0].wait_subscriber("vehicle_risk", 5) and pubs[1].wait_subscriber("state", 5)
        for _ in range(10):
            pubs[0].send("vehicle_risk", messages.make_vehicle_risk(0))
            pubs[1].send("state", messages.make_state("patrol", "forward"))
            last = time.monotonic()
            time.sleep(0.05)
        time.sleep(1.3)
        assert statuses(rec.log)[-2:] == ["off", "fault"]
        t, color, beep, _ = next(e for e in rec.log if e[0] > last and e[3] == STATUS["fault"])
        assert (color, beep) == (RED, False) and t - last == pytest.approx(cfg["ALARM"]["TIMEOUT"], abs=0.1)
    finally:
        for p in pubs:
            p.close()


@pytest.mark.parametrize("name, after", [("vehicle_risk", "fault"), ("state", "fault"), (None, "off")])
def test_state_is_optional_until_received(cfg, program, name, after):
    """state가 처음부터 없으면 정상이고 차량 경고도 나온다. 받던 state나 vehicle_risk가 끊기면 이상 상태다."""
    rec = Recorder()
    pubs = {c: Publisher(cfg, p, watch=True) for c, p in (("vehicle_risk", "vehicle_risk"), ("state", "behavior_manager"))}

    def play(seconds, channels, level=0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if "vehicle_risk" in channels:
                pubs["vehicle_risk"].send("vehicle_risk", messages.make_vehicle_risk(
                    level, *((1.5, 0.45, 1) if level else ())))
            if "state" in channels:
                pubs["state"].send("state", messages.make_state("patrol", "forward"))
            time.sleep(0.05)
    try:
        program(run_alarm, backend=rec)
        assert all(p.wait_subscriber(c, 5) for c, p in pubs.items())
        if name is None:
            play(1.3, ["vehicle_risk"])
            assert statuses(rec.log)[-1] == "off"
            play(0.3, ["vehicle_risk"], level=2)
            assert statuses(rec.log)[-1] == "warn"
            play(0.3, ["vehicle_risk"])
        else:
            play(0.3, pubs)
            assert statuses(rec.log)[-1] == "off"
            play(1.3, set(pubs) - {name})
        assert statuses(rec.log)[-1] == after
    finally:
        for p in pubs.values():
            p.close()


@pytest.mark.parametrize("on", [False, True])
def test_block_buzzer_is_optional(cfg, on):
    a = dict(cfg["ALARM"], BEEP_ON_BLOCK=on)
    beeps = {pattern(0, "block", False, i / 100, a) for i in range(100)}
    assert beeps == ({(None, True), (None, False)} if on else {(None, False)})
    assert kind(1, "block", False, a) == "caution"      # 차량 경고가 먼저


def test_console_prints_each_change_once(capsys):
    out = ConsoleBackend()
    for color, beep, name in ((YELLOW, False, "caution"), (YELLOW, True, "warn"), (None, False, "warn"),
                              (RED, True, "danger")):
        out.apply(color, beep, STATUS[name])
    out.close()
    text = capsys.readouterr().out
    assert [text.count(STATUS[n]) for n in ("caution", "warn", "danger")] == [1, 1, 1]


def test_malformed_message_is_not_passed(cfg):
    core = VehicleRiskCore(cfg)
    good = messages.make_line_state(True, "front", 0.04, 0.0, t=1.0)
    assert dispatch(core, "line_state", {**good, "offset": "0.04"}, 1.0) and core.line is None
    assert dispatch(core, "line_state", good, 1.0) == [] and core.line == (0.04, 0.0)
