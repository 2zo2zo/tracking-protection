"""모드 요청과 조종자 규칙. 시각을 직접 넣으므로 기다리지 않는다."""
import pytest

from web.control import Control, Refused
from web.settings import load_config

PW = "test-only"
LOCKED = {**load_config(), "PASSWORD_REQUIRED": True}
OPEN = {**LOCKED, "PASSWORD_REQUIRED": False}


def status(c, t, **k):
    r = c.request or {}
    c.on_status({**dict(mode="STOP", ready=True, web_on=False, web_seq=r.get("seq")), **k}, t)


def wheels(c, t, v=0.0):
    c.on_wheels(dict(fl=v, rl=v, fr=v, rr=v), t)


@pytest.fixture
def c():
    c = Control(LOCKED, PW)
    c.login(1, PW, "a", 100.0)
    status(c, 100.0)
    return c


def result(c, now):
    return c.view(now)["request"]["result"]


def test_nothing_is_sent_before_the_first_press(c):
    assert c.tick(100.0) is None


def test_same_request_repeats_at_10hz(c):
    seq = c.stop(100.0)
    sent = [m for i in range(1000) if (m := c.tick(100 + i / 1000))]
    assert 9 <= len(sent) <= 11 and all(m == dict(seq=seq, mode="STOP", t=100.0) for m in sent)


def test_seq_always_grows(c):
    assert c.stop(100.0) < c.stop(100.0) < c.stop(100.0001) < c.stop(101.0)


def test_stop_needs_no_password_but_start_does(c):
    c.stop(100.0)
    with pytest.raises(Refused, match="로그인"):
        c.start("AUTO", 2, 100.1, 100.1)
    assert c.request["mode"] == "STOP"


def test_without_password_only_stop_works():
    c = Control(LOCKED, None)
    status(c, 100.0)
    c.stop(100.0)
    with pytest.raises(Refused):
        c.login(1, "", "a", 100.0)
    with pytest.raises(Refused):
        c.start("AUTO", 1, 100.0, 100.0)


def test_open_mode_needs_no_password_but_keeps_one_driver():
    c = Control(OPEN, None)
    status(c, 100.0)
    with pytest.raises(Refused, match="조종 시작"):
        c.start("AUTO", 1, 100.0, 100.0)
    c.login(1, None, "a", 100.0)
    c.start("AUTO", 1, 100.1, 100.1)
    with pytest.raises(Refused, match="다른 사람"):
        c.login(2, None, "b", 100.2)
    with pytest.raises(Refused):
        c.start("MANUAL", 2, 100.2, 100.2)
    c.tick(100.1 + OPEN["BEAT_LOST"] + 0.1)              # 조종자가 끊기면 STOP
    assert c.request["mode"] == "STOP" and c.request["by"] == "lost"
    c.login(2, None, "b", 103.0)


def test_unlinked_sends_nothing():
    c = Control(LOCKED, PW, linked=False)
    with pytest.raises(Refused, match="미연결"):
        c.stop(100.0)
    assert c.tick(100.0) is None


def test_stop_confirmed_only_by_wheels_after_matching_status(c):
    c.stop(100.0)
    wheels(c, 100.05)
    status(c, 100.1, web_seq=1)                         # 다른 요청의 답
    wheels(c, 100.1)
    assert result(c, 100.1) == "pending"
    status(c, 100.2)
    assert result(c, 100.2) == "pending"                # 바퀴를 아직 못 봄
    wheels(c, 100.3, 20.0)
    assert result(c, 100.3) == "pending"
    c.on_wheels(dict(fl=None, rl=0, fr=0, rr=0), 100.35)
    assert result(c, 100.35) == "pending"
    wheels(c, 100.4)
    assert result(c, 100.4) == "ok"
    assert result(c, 102.0) == "unknown"                # main이 끊기면 지금도 멈춰 있는지 모른다
    status(c, 102.0, mode="AUTO")
    assert result(c, 102.0) == "over"


def test_stop_not_confirmed_in_a_second_warns(c):
    c.stop(100.0)
    assert result(c, 100.9) == "pending" and result(c, 101.1) == "timeout"


def test_mode_accepted_or_rejected(c):
    c.start("AUTO", 1, 100.1, 100.0)
    status(c, 100.2, mode="STOP")
    assert result(c, 100.2) == "rejected"
    c.start("MANUAL", 1, 100.3, 100.2)
    status(c, 100.4, mode="MANUAL", web_on=True)
    assert result(c, 100.4) == "ok"


@pytest.mark.parametrize("change", [dict(ready=False), dict(ready=None)])
def test_start_refused_when_not_ready(c, change):
    status(c, 100.1, **change)
    with pytest.raises(Refused, match="보정"):
        c.start("AUTO", 1, 100.1, 100.1)


def test_start_refused_when_main_is_silent(c):
    c.beat(1, 101.5)
    with pytest.raises(Refused, match="main"):
        c.start("AUTO", 1, 101.5, 101.5)


def test_late_start_does_not_undo_a_stop(c):
    c.stop(100.3)                                       # 다른 사람이 STOP
    with pytest.raises(Refused, match="늦게"):
        c.start("AUTO", 1, 100.4, 100.2)                # STOP 전의 화면을 보고 누른 것이 늦게 도착
    status(c, 101.4)
    c.beat(1, 101.4)
    for seen in (100.35, None):                         # 너무 오래된 화면
        with pytest.raises(Refused, match="늦게"):
            c.start("AUTO", 1, 101.4, seen)


def running(c, web_on=True):
    c.start("AUTO", 1, 100.1, 100.0)
    c.tick(100.1)
    status(c, 100.2, mode="AUTO", web_on=web_on)


def test_lost_controller_stops_once_after_two_seconds(c):
    running(c)
    assert c.tick(102.05)["mode"] == "AUTO"
    first = c.tick(102.15)
    assert first["mode"] == "STOP" and c.request["by"] == "lost"
    assert c.tick(102.3)["seq"] == first["seq"]
    assert not c.view(102.3, 1)["mine"]


def test_beats_keep_the_mode(c):
    running(c)
    for i in range(20):
        c.beat(1, 100.5 + i)
        assert (c.tick(100.6 + i) or c.request)["mode"] == "AUTO"


def test_lost_controller_leaves_robot_screen_mode_alone(c):
    running(c)
    status(c, 100.5, mode="MANUAL", web_on=False)       # 로봇 화면에서 바꿈
    assert c.tick(103.0)["mode"] == "AUTO"              # 이미 처리된 옛 요청이 반복될 뿐, 새 STOP은 없다
    assert c.request["by"] == "web"


def test_lost_before_main_answers_also_stops(c):
    c.start("AUTO", 1, 100.1, 100.0)
    assert c.tick(102.2)["mode"] == "STOP"


def test_late_beat_does_not_bring_control_back(c):
    running(c)
    c.beat(1, 102.5)
    assert c.request["mode"] == "STOP" and c.holder is None


def test_logout_stops_web_mode(c):
    running(c)
    c.logout(1, 100.5)
    assert c.request["mode"] == "STOP"


def test_only_one_controller_and_resume_does_not_start(c):
    with pytest.raises(Refused, match="다른 사람"):
        c.login(2, PW, "b", 100.5)
    token = c.token
    c.tick(103.0)
    with pytest.raises(Refused):
        c.resume(3, "wrong", 103.0)
    c.resume(3, token, 103.0)
    assert c.view(103.0, 3)["mine"] and c.request is None
    c.tick(106.0)
    c.login(2, PW, "b", 106.0)
    with pytest.raises(Refused):                        # 새 조종자가 생기면 옛 표는 못 쓴다
        c.resume(3, token, 106.0)


def test_login_tries_are_limited(c):
    c.logout(1, 100.0)
    for i in range(5):
        with pytest.raises(Refused, match="틀렸"):
            c.login(2, f"x{i}", "b", 101.0)
    with pytest.raises(Refused, match="잠겼"):
        c.login(2, PW, "b", 102.0)
    c.login(3, PW, "c", 102.0)                          # 다른 기기는 된다
    c.logout(3, 102.0)
    c.login(2, PW, "b", 162.0)
    with pytest.raises(Refused):
        c.login(2, 123, "b", 162.0)
