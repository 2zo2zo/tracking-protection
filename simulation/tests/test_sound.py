"""부저 소리: 리눅스에서는 재생 프로그램을 켜고 끈다."""
import os
import sys
from types import SimpleNamespace

import pytest

import sim.sound
from sim.sound import Buzzer


@pytest.fixture
def linux(monkeypatch):
    """재생 프로그램 대신 파일을 읽고 seconds초 뒤 끝나는 파이썬을 쓴다."""
    def use(seconds):
        code = f"import sys, time; assert open(sys.argv[1], 'rb').read(4) == b'RIFF'; time.sleep({seconds})"
        monkeypatch.setattr(sim.sound, "sys", SimpleNamespace(platform="linux"))
        monkeypatch.setattr(sim.sound, "PLAYERS", (("no-such-player",), (sys.executable, "-c", code)))
        return Buzzer(True)
    return use


def test_linux_buzzer_starts_and_stops(linux):
    b = linux(30)
    assert b.playing is None and os.path.exists(b.path)
    b.set(True)
    first = b.playing
    b.set(True)         # 매 화면마다 불러도 한 번만 켠다
    assert b.playing is first and first.poll() is None
    b.set(False)
    assert b.playing is None and first.poll() is not None
    b.set(True)
    last, path = b.playing, b.path
    b.close()
    assert last.poll() is not None and not os.path.exists(path)


def test_linux_buzzer_goes_on_when_sound_ends(linux):
    b = linux(0)
    b.set(True)
    first = b.playing
    first.wait(10)
    b.set(True)
    assert b.playing is not first
    b.close()


def test_linux_without_player_is_silent(monkeypatch):
    monkeypatch.setattr(sim.sound, "sys", SimpleNamespace(platform="linux"))
    monkeypatch.setattr(sim.sound, "PLAYERS", (("no-such-player",),))
    b = Buzzer(True)
    b.set(True)
    b.close()
    assert b.path is None and b.playing is None
