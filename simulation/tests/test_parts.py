"""가상 부품과 motor, sensors, alarm: 실물 라이브러리 이름으로 부른 것이 시뮬레이터에 그대로 나타나는지."""
import math
import subprocess
import sys
import threading
import time

import pytest

import messages as m
import sim.board
from alarm.__main__ import RED, YELLOW, pattern
from alarm.__main__ import run as run_alarm
from bus import Publisher, Subscriber
from config import load_config
from motor.__main__ import run as run_motor
from motor.drive import Drive
from sensors.__main__ import read_front, valid
from sensors.__main__ import run as run_sensors
from sim.core import Sim
from tools.launch import role_of

DT = 1 / 30


@pytest.fixture
def cfg(monkeypatch):
    c = load_config()
    c["PORTS"] = {k: v + 6000 for k, v in c["PORTS"].items()}
    c["SIM"]["PARTS"]["PORT"] += 6000
    c["SIM"]["CROWD"]["MOVE"] = False
    monkeypatch.syspath_prepend(str(sim.board.PARTS))
    monkeypatch.setattr(sim.board, "_address", None)
    sim.board.connect_to(c)
    vars(sim.board._local).clear()      # 앞 시험의 연결을 이어 쓰지 않는다
    return c


@pytest.fixture
def make_sim(cfg):
    made = []

    def make(*real, **kw):
        made.append(Sim(cfg, real, **kw))
        return made[-1]
    yield make
    for s in made:
        s.close()


@pytest.fixture
def program(cfg):
    """프로그램의 run을 켠다. 시험이 끝나면 끈다."""
    stop, threads, errors = threading.Event(), [], []

    def start(run):
        def body():
            try:
                run(cfg, lambda: not stop.is_set())
            except Exception as e:
                errors.append(e)
        threads.append(threading.Thread(target=body))
        threads[-1].start()

    def end():
        stop.set()
        for t in threads:
            t.join(5)
    start.end = end
    yield start
    end()
    assert not errors


def spin(s, seconds, each=lambda: None):
    """실제 시간에 맞춰 시뮬레이터를 돌린다."""
    end = last = time.perf_counter()
    end += seconds
    while last < end:
        each()
        time.sleep(DT)
        now = time.perf_counter()
        s.step(now - last)
        last = now


# ---- 바퀴 ----
@pytest.mark.parametrize("v", [(0.3, 0, 0), (-0.2, 0, 0), (0, 0.15, 0), (0, 0, 0.5), (0.2, -0.1, -0.4)])
def test_wheels_give_commanded_velocity(cfg, make_sim, v):
    """motor가 계산한 PWM을 가상 바퀴에 넣으면 명령한 속도가 나온다."""
    s = make_sim("motor")
    s.board.pwm = Drive(cfg).set(*v)
    assert s.board.velocity() == pytest.approx(v, abs=0.012)


@pytest.mark.parametrize("way, sign", [((1, 1, 1, 1), (1, 0, 0)), ((-1, 1, 1, -1), (0, 1, 0)),
                                       ((1, -1, -1, 1), (0, -1, 0)), ((-1, -1, 1, 1), (0, 0, 1))])
def test_wheel_directions_match_document(make_sim, way, sign):
    s = make_sim(parts_drive=True)
    s.board.pwm = [100 * w for w in way]
    assert [round(math.copysign(1, a)) if abs(a) > 1e-9 else 0 for a in s.board.velocity()] == list(sign)


def test_too_fast_keeps_direction(cfg):
    d = Drive(cfg)
    pwm = d.set(1.0, 0.5, 0)
    assert max(map(abs, pwm)) == 255 and d.v[1] / d.v[0] == pytest.approx(0.5)


# ---- 라이브러리 함수 ----
def test_raspbot_functions(cfg, make_sim):
    s = make_sim(parts_drive=True)
    from Raspbot_Lib import Raspbot
    bot, b = Raspbot(), s.board
    bot.Ctrl_Car(0, 1, 80)
    bot.Ctrl_Muto(3, 300)
    assert b.pwm == [-80, 0, 0, 255]
    bot.Ctrl_WQ2812_ALL(1, 3)
    assert set(b.leds) == {(255, 255, 0)}
    bot.Ctrl_WQ2812_brightness_Alone(2, 10, 20, 30)
    assert b.leds[1] == (10, 20, 30) and b.leds[0] == (255, 255, 0)
    bot.Ctrl_WQ2812_ALL(0, 3)
    assert not any(map(any, b.leds))
    bot.Ctrl_BEEP_Switch(cfg["BOARD"]["BUZZER_ON"])
    assert b.beep
    bot.Ctrl_BEEP_Switch(1 - cfg["BOARD"]["BUZZER_ON"])
    assert not b.beep
    with pytest.raises(ValueError):
        bot.Ctrl_Muto(4, 10)


def test_front_ultrasonic_registers(cfg, make_sim):
    s = make_sim(parts_drive=True)
    from Raspbot_Lib import Raspbot
    bot = Raspbot()
    s.board.ranges = {"front": 1.234, "right": 0.5}
    assert read_front(bot) == 0             # 켜기 전
    bot.Ctrl_Ulatist_Switch(1)
    assert read_front(bot) == 1.234
    from gpiozero import DistanceSensor
    assert DistanceSensor(24, 23, max_distance=4).distance == 0.5
    s.board.ranges = {"front": None, "right": None}
    assert valid(read_front(bot), cfg["SENSORS"]) is None
    assert valid(DistanceSensor(24, 23, max_distance=4).distance, cfg["SENSORS"]) is None


def test_no_simulator_is_an_oserror(cfg):
    from Raspbot_Lib import Raspbot
    with pytest.raises(OSError):
        Raspbot().Ctrl_Muto(0, 10)


def test_reconnects_and_drops_old_commands(make_sim):
    """시뮬레이터가 꺼진 동안 보낸 명령은 버리고, 다시 켜지면 바로 연결된다."""
    from Raspbot_Lib import Raspbot
    bot, s = Raspbot(), make_sim(parts_drive=True)
    bot.Ctrl_Muto(0, 10)
    s.board.close()
    for _ in range(2):
        with pytest.raises(OSError):
            bot.Ctrl_Muto(0, 200)
    s.board = sim.board.Board(s.cfg)
    bot.Ctrl_Muto(1, 50)
    time.sleep(0.3)
    assert s.board.pwm == [0, 50, 0, 0]


def test_parts_answer_fast(make_sim):
    """화면 주기(33 ms)를 기다리지 않는다."""
    make_sim(parts_drive=True)
    sim.board.ask("hello")
    t = time.perf_counter()
    for _ in range(100):
        sim.board.ask("motor", id=0, speed=0)
    assert (time.perf_counter() - t) / 100 < 0.005


# ---- 프로그램 ----
def test_motor_program_drives_and_stops_without_cmd(cfg, make_sim, program):
    s = make_sim("motor")
    program(run_motor)
    boss, sub = Publisher(cfg, "behavior_manager"), Subscriber(cfg, ("odom",))
    try:
        spin(s, 0.8, lambda: boss.send("cmd", m.make_cmd(0, 0, 0)))     # 연결될 시간
        sub.poll()
        x0, odom = s.world.x, []
        spin(s, 1.0, lambda: (boss.send("cmd", m.make_cmd(0.2, 0, 0)), odom.extend(sub.poll())))
        assert s.world.x - x0 == pytest.approx(0.2, abs=0.03)
        assert 25 <= len(odom) <= 34
        spin(s, 0.5)
        x1 = s.world.x
        spin(s, 0.3)
        assert s.world.x == x1 and s.board.pwm == [0, 0, 0, 0]
        assert sub.poll()[-1][1]["x"] == pytest.approx(s.world.x, abs=0.02)
        boss.send("cmd", m.make_cmd(0.2, 0, 0))
        spin(s, 0.1)
        assert any(s.board.pwm)
        program.end()
        assert s.board.pwm == [0, 0, 0, 0]      # 끝낼 때 바퀴를 멈춘다
    finally:
        boss.close()
        sub.close()


def test_sensors_program(cfg, make_sim, program):
    s = make_sim("sensors")
    w = s.world
    w.workers[0].x, w.workers[0].y = w.x + 0.5, w.y
    w.workers[1].x, w.workers[1].y = w.x, w.y - 0.3
    sub = Subscriber(cfg, ("ultrasonic",))
    program(run_sensors)
    got = []
    spin(s, 0.7)
    sub.poll()
    spin(s, 1.0, lambda: got.extend(sub.poll()))
    sub.close()
    assert 17 <= len(got) <= 23
    want = w.ultrasonic(0)
    for side in ("front", "right"):
        assert got[-1][1][side] == pytest.approx(want[side], abs=0.002)


def test_alarm_program(cfg, make_sim, program):
    s = make_sim("alarm")
    boss = Publisher(cfg, "behavior_manager")
    program(run_alarm)

    def look(level, seconds=1.2):
        s.risk_level, seen = level, []
        spin(s, 0.3, lambda: boss.send("state", m.make_state("patrol", "forward")))
        spin(s, seconds, lambda: (boss.send("state", m.make_state("patrol", "forward")),
                                  seen.append((s.board.leds[0], s.board.beep))))
        return {c for c, _ in seen}, {b for _, b in seen}
    yellow, red, off = (255, 255, 0), (255, 0, 0), (0, 0, 0)
    try:
        spin(s, 0.5)
        assert s.board.leds[0] == red                   # state가 아직 없음 = 이상 상태
        assert look(0) == ({off}, {False})
        assert look(1) == ({yellow}, {False})
        assert look(2) == ({yellow, off}, {True, False})
        assert look(3) == ({red, off}, {True})
        s.risk_level = 0
        spin(s, 1.5)                                    # state가 끊김
        assert s.board.leds[0] == red and not s.board.beep
        program.end()
        assert s.board.leds[0] == off and not s.board.beep
    finally:
        boss.close()


def test_alarm_priority(cfg):
    a = cfg["ALARM"]
    assert pattern(1, None, True, 0.0, a) == (YELLOW, False)     # 끊긴 채널이 있어도 차량 경고가 먼저
    assert pattern(0, "block", True, 0.0, a) == (RED, False)
    assert pattern(0, "block", False, 0.0, dict(a, BEEP_ON_BLOCK=False)) == (None, False)
    assert pattern(0, "block", False, 0.0, dict(a, BEEP_ON_BLOCK=True)) == (None, True)
    assert pattern(3, "block", False, 0.0, dict(a, BEEP_ON_BLOCK=True)) == (RED, True)


# ---- 실행 도구 ----
def test_role_of(cfg, tmp_path):
    for name, text, role in (("motor.py", "", "motor"), ("alarm.py", "", "alarm"),
                             ("my_test.py", "from Raspbot_Lib import Raspbot", "parts"), ("other.py", "print(1)", None)):
        (tmp_path / name).write_text(text, encoding="utf-8")
        assert role_of(tmp_path / name, cfg) == role
    assert role_of(sim.board.ROOT / "motor" / "__main__.py", cfg) == "motor"


def test_run_code_prefers_virtual_parts(tmp_path):
    """같은 폴더에 제조사 파일이 있어도 가상 부품을 쓰고, 옆의 다른 파일은 불러올 수 있다."""
    (tmp_path / "Raspbot_Lib.py").write_text("raise ImportError('smbus')", encoding="utf-8")
    (tmp_path / "helper.py").write_text("x = 7", encoding="utf-8")
    code = tmp_path / "내 코드.py"
    code.write_text("import sys, helper, Raspbot_Lib, gpiozero\nassert __name__ == '__main__'\n"
                    "print(helper.x, Raspbot_Lib.__file__, gpiozero.__file__, sys.argv[1:])", encoding="utf-8")
    r = subprocess.run([sys.executable, "-X", "utf8", "-m", "sim.run_code", str(code), "a"], cwd=sim.board.ROOT,
                       capture_output=True, text=True, encoding="utf-8", env=sim.board.parts_env())
    assert r.returncode == 0, r.stderr
    assert r.stdout.startswith("7 ") and r.stdout.count("parts") == 2 and "['a']" in r.stdout
