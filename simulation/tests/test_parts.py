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
from sim.world import World
from tools.launch import ask_options, opens_camera, role_of, seeing_programs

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


def run_wheels(s, pwm, seconds, dt=0.01):
    s.board.pwm = list(pwm)
    for _ in range(round(seconds / dt)):
        s.step(dt)


@pytest.mark.parametrize("value, ahead, side", [(0, 0, 0), (10, 0.19, None), (12, None, 0.15), (20, 0.21, None),
                                                (30, 0.26, None), (50, 0.37, 0.26)])
def test_moves_like_measured_robot(make_sim, value, ahead, side):
    """코드가 바퀴를 직접 돌리면 팀이 잰 속도로 간다. 뒤와 오른쪽도 같다. 옆으로는 출발할 때 잠깐 헛돈다."""
    s = make_sim(parts_drive=True)
    delay = s.cfg["SIM"]["PARTS"]["MOTOR_SIDE_DELAY"]
    for way, axis, v in (((1, 1, 1, 1), 0, ahead), ((-1, -1, -1, -1), 0, ahead and -ahead),
                         ((-1, 1, 1, -1), 1, side), ((1, -1, -1, 1), 1, side and -side)):
        if v is None:
            continue
        s.world.home_robot()
        run_wheels(s, [0] * 4, 0.01)
        run_wheels(s, [value * w for w in way], 1)
        want = [0, 0]
        want[axis] = v * (1 - delay * axis)
        assert s.world.moved()[:2] == pytest.approx(want, abs=0.001)


@pytest.mark.parametrize("dt", [0.005, 0.01, 0.055])
def test_short_side_steps_match_measured_distance(make_sim, dt):
    """실차 시험: 모터값 12로 0.11초씩 16번 옆으로 = 14.7 cm (0.083 m/s). 시뮬레이터의 주기와 상관없다."""
    s = make_sim(parts_drive=True)
    for _ in range(16):
        run_wheels(s, [-12, 12, 12, -12], 0.11, dt)
        run_wheels(s, [0] * 4, 0.11, dt)
    assert s.world.moved()[1] == pytest.approx(0.147, abs=0.002)


def test_side_correction_while_driving_is_immediate(make_sim):
    b = make_sim(parts_drive=True).board
    b.pwm = [20] * 4
    b.measured_velocity(0.01)
    b.pwm = [16, 24, 24, 16]
    assert b.measured_velocity(0.01) == pytest.approx(b.measured_velocity())


def test_diagonal_and_turn_match_table(make_sim):
    b = make_sim(parts_drive=True).board
    b.pwm = [0, 30, 30, 0]          # 바퀴 2개만: 왼쪽 앞 대각선
    assert b.measured_velocity() == pytest.approx((0.16, 0.115, 0))
    b.pwm = [-30, 0, 0, -30]        # 왼쪽 뒤 대각선
    assert b.measured_velocity() == pytest.approx((-0.16, 0.115, 0))
    b.pwm = [-7, -7, 7, 7]
    assert b.measured_velocity() == pytest.approx((0, 0, 1.34))


def test_measured_motor_between_and_beyond_table(make_sim):
    b = make_sim(parts_drive=True).board
    for value, v in ((5, 0.095), (40, 0.315), (100, 0.645)):
        b.pwm = [value] * 4
        assert b.measured_velocity() == pytest.approx((v, 0, 0))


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
        assert s.board.leds[0] == off                   # state를 아직 받지 않음 = 정상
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


def run_code(path, *options, **kw):
    return subprocess.run([sys.executable, "-X", "utf8", "-m", "sim.run_code", str(path), *options], cwd=sim.board.ROOT,
                          capture_output=True, text=True, encoding="utf-8", env=sim.board.parts_env(), timeout=60, **kw)


@pytest.fixture
def project(tmp_path):
    """팀 저장소처럼 폴더가 나뉘고, 시뮬레이터와 이름이 같은 config.py가 있는 프로젝트."""
    for name, text in {"README.md": "", "config.py": "SPEED = 5", "drive/wheels.py": "from Raspbot_Lib import Raspbot",
                       "eye/look.py": "import cv2\ndef see():\n    return cv2.VideoCapture(0)",
                       "eye/__init__.py": "", "main/plain.py": "from math import *\nimport json",
                       "main/bad.py": "def (", "main/go.py": "from drive.wheels import *\nprint(1)",
                       "main/watch.py": "from eye import look"}.items():
        (tmp_path / name).parent.mkdir(exist_ok=True)
        (tmp_path / name).write_text(text, encoding="utf-8")
    return tmp_path


def test_run_code_like_project_root(project):
    """맨 위 폴더에서 실행한 것처럼: 옆 폴더의 모듈, 그 프로젝트의 config.py, 옵션, 키보드 입력."""
    code = project / "main" / "main.py"
    code.write_text("import sys, os, config, Raspbot_Lib\nfrom drive.wheels import Raspbot\nRaspbot()\n"
                    "print(config.SPEED, sys.argv[1:], os.getcwd())\nprint(input('Enter '), input())", encoding="utf-8")
    r = run_code(code, "run", "--source", "0", "a b", input="y\n한글\n")
    assert r.returncode == 0, r.stderr
    assert "5 ['run', '--source', '0', 'a b']" in r.stdout and str(project) in r.stdout and "y 한글" in r.stdout


def test_launch_looks_into_imported_files(cfg, project):
    main = project / "main"
    assert role_of(main / "go.py", cfg) == "parts"          # 바퀴는 drive/wheels.py가 돌린다
    assert role_of(main / "plain.py", cfg) is None and role_of(main / "bad.py", cfg) is None
    assert opens_camera(main / "watch.py") and not opens_camera(main / "go.py")
    for name in ("worker_tracker", "vehicle_risk", "motor", "sensors", "alarm"):    # 설계서 프로그램은 그대로
        files = list((sim.board.ROOT / name).glob("*.py"))
        assert files and not any(opens_camera(f) for f in files)


def test_programs_that_need_camera():
    """camera를 켤 수 없으면 line_follow도 빼서 시뮬레이터가 line_state를 대신 보낸다."""
    every = dict.fromkeys(("camera", "detector", "line_follow", "motor"))
    assert seeing_programs(every, "3d") == every
    assert list(seeing_programs(every, "2d")) == ["motor"]
    assert list(seeing_programs(every, "3d", None, True)) == ["motor"]
    assert seeing_programs(every, "3d", "line_follow", False) == every      # camera의 영상을 받는 line_follow
    assert list(seeing_programs(every, "3d", "line_follow", True)) == ["motor"]     # 카메라를 직접 여는 line_follow
    assert seeing_programs(every, "3d", "camera", True) == every


def test_ask_options(project, monkeypatch):
    code = project / "main" / "opt.py"
    code.write_text("import argparse", encoding="utf-8")
    monkeypatch.setattr("builtins.input", lambda _: r'run --out "C:\my dir\a.npz" --show')
    assert ask_options(code) == ["run", "--out", r"C:\my dir\a.npz", "--show"]
    assert ask_options(project / "main" / "plain.py") == []


# ---- 가상 mecanum ----
def test_mecanum(cfg, make_sim, project, monkeypatch):
    monkeypatch.syspath_prepend(str(sim.board.ROOT / "sim" / "parts_extra"))
    monkeypatch.delitem(sys.modules, "mecanum", raising=False)
    s = make_sim(parts_drive=True)
    import mecanum
    for command, sign in (((100,), (1, 0, 0)), ((0, 100), (0, 1, 0)), ((0, 0, -100), (0, 0, -1))):
        mecanum.drive(*command)
        assert [(v > 1e-6) - (v < -1e-6) for v in s.board.velocity()] == list(sign)
    mecanum.drive(300, 0, 10.9)                         # 잘라서 정수로
    assert s.board.pwm == [255, 255, 255, 255]
    mecanum.stop()
    assert s.board.pwm == [0] * 4
    assert mecanum.read_line() == [0, 0, 0, 0]
    mecanum.ultrasonic(True)
    s.board.ranges = {"front": 0.321, "right": None}
    assert mecanum.read_dist_mm() == 321
    code = project / "main" / "wheel.py"
    code.write_text("from mecanum import drive", encoding="utf-8")
    assert role_of(code, cfg) == "parts"
    code.write_text("# from mecanum import drive", encoding="utf-8")    # 설명글에만 있으면 아니다
    assert role_of(code, cfg) is None


def test_mecanum_of_the_project_first(project):
    """실행하는 코드 쪽에 mecanum.py가 있으면 그것을, 없으면 가상 mecanum을 쓴다."""
    code = project / "main" / "wheel.py"
    code.write_text("import importlib.util as u\nprint(u.find_spec('mecanum').origin)", encoding="utf-8")
    assert "parts_extra" in run_code(code).stdout
    (project / "mecanum.py").write_text("", encoding="utf-8")
    assert str(project) in run_code(code).stdout


def test_code_waits_until_robot_can_move(make_sim):
    """3D 화면을 만드는 동안 코드가 먼저 달리지 않게, 몇 주기 돈 뒤에야 준비됐다고 답한다."""
    s = make_sim(parts_drive=True)
    assert sim.board.ask("hello") is False
    spin(s, 0.5)
    assert sim.board.ask("hello") is True


def test_moved_and_home(cfg):
    w = World(cfg)
    start = w.x, w.y, w.yaw
    for _ in range(100):
        w.move_robot(0, 0, 0.1 * 7, 1)
    assert w.moved()[2] == pytest.approx(70) and abs(w.yaw) <= math.pi      # 한 바퀴를 넘겨도 센다
    w.home_robot()
    w.move_robot(0.2, 0.1, 0, 1)
    assert w.moved() == pytest.approx((0.2, 0.1, 0))
    w.home_robot()
    assert (w.x, w.y, w.yaw) == start and w.moved() == (0, 0, 0)


def test_calibration_files(project):
    """calib.npz가 없어도, 로봇용 파일이 있어도 가상 카메라의 값을 주고, 로봇용 파일은 덮어쓰지 않는다."""
    code = project / "main" / "eye.py"
    code.write_text("import numpy as np\nd = np.load('eye/calib.npz')\nprint(d['H'].shape, int(d['img_w']), d['H'][0, 0] == 9)\n"
                    "np.savez('eye/calib.npz', H=1)\nnp.savez('other.npz', H=2)\nprint(np.load('other.npz')['H'])",
                    encoding="utf-8")
    for robot_file in (None, b"robot"):
        if robot_file:
            (project / "eye" / "calib.npz").write_bytes(robot_file)
        r = run_code(code)
        assert r.returncode == 0 and "(3, 3) 640 False" in r.stdout and "\n2\n" in r.stdout, r.stderr
        file = project / "eye" / "calib.npz"
        assert (file.read_bytes() if file.exists() else None) == robot_file


def test_rear_calibration_and_hailo_without_robot_modules(project):
    """후방 보정값은 1280x720 기준이고, detector와 config라는 이름이 겹치는 프로젝트에서도 hailo_yolo가 열린다."""
    (project / "detector.py").write_text("x = 1", encoding="utf-8")
    code = project / "main" / "see.py"
    code.write_text("import sys\nsys.path.append('/home/pi/raspbot_examples')\nimport numpy as np, detector, config\n"
                    "from hailo_yolo import HailoYolo, COCO, draw, put, nearest\n"
                    "d = np.load('calib_rear.npz')\nprint(int(d['img_w']), int(d['img_h']), len(COCO), detector.x, config.SPEED)\n"
                    "print(HailoYolo('best_cone.hef', 0.5, ['cone']).detect(np.zeros((640, 640, 3), np.uint8)))", encoding="utf-8")
    r = run_code(code)
    assert r.returncode == 0 and "1280 720 80 1 5" in r.stdout and "\n[]" in r.stdout, r.stdout + r.stderr


def test_shared_rear_calibration_has_worker_plane(project):
    """calib_rear_share.npz를 H와 H_worker로 읽는 코드(ground_h.py)도 가상 후방 카메라의 값을 받는다."""
    code = project / "main" / "rear.py"
    code.write_text("import numpy as np\nz = np.load('calib_rear_share.npz')\n"
                    "print(z['H'].shape, (z['H'] == z['H_worker']).all(), int(z['img_w']), int(z['img_h']))", encoding="utf-8")
    r = run_code(code)
    assert r.returncode == 0 and "(3, 3) True 1280 720" in r.stdout, r.stdout + r.stderr


def test_servo_turns_front_camera(make_sim):
    """Ctrl_Servo와 mecanum.servo로 전방 카메라가 돈다. 좌우 90, 위아래 10이 처음 각도다."""
    from Raspbot_Lib import Raspbot
    s = make_sim(parts_drive=True)
    home = s.cfg["FRONT_CAM_YAW_DEG"], s.cfg["FRONT_CAM_PITCH_DEG"]
    bot = Raspbot()
    bot.Ctrl_Servo(1, 120)
    bot.Ctrl_Servo(2, 0)
    bot.Ctrl_Servo(3, 0)        # 카메라 받침이 아닌 번호
    for _ in range(10):
        s.step(DT)
    assert (math.degrees(s.world.pan), math.degrees(s.world.tilt)) == pytest.approx((home[0] + 30, home[1] - 10))
    bot.Ctrl_Servo(1, 90)
    bot.Ctrl_Servo(2, 10)
    for _ in range(10):
        s.step(DT)
    assert not s.world.camera_turned
    bot.Ctrl_Servo(2, 180)
    for _ in range(20):
        s.step(DT)
    assert (math.degrees(s.world.pan), math.degrees(s.world.tilt)) == pytest.approx((home[0], 20))
