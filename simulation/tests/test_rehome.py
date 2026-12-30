"""로봇 위치 초기화: motor가 켜져 있을 때 tools/launch.py가 motor를 껐다 켜고, 그 사이에 로봇을 옮긴다."""
import sys

import pytest

import sim.board
import tools.launch as launch
from config import load_config
from sim.core import Sim


class Process:
    """켜진 프로그램 흉내."""

    def __init__(self):
        self.code = None

    def poll(self):
        return self.code

    def terminate(self):
        self.code = 0

    def wait(self):
        return self.code


@pytest.fixture
def make(monkeypatch):
    cfg, made = load_config(), []
    cfg["PORTS"] = {k: v + 26000 for k, v in cfg["PORTS"].items()}
    cfg["SIM"]["PARTS"]["PORT"] += 26000
    before = sim.board._address
    sim.board.connect_to(cfg)

    def new(restarts=True):
        monkeypatch.setenv("MOTOR_RESTARTS", "1" if restarts else "")
        made.append(Sim(cfg, ("motor",)))
        return made[-1]
    yield new
    for s in made:
        s.close()
    monkeypatch.setattr(sim.board, "_address", before)


def test_motor_restarts_and_robot_goes_home(make, monkeypatch):
    s, old, started = make(), Process(), []
    running = {"motor": old}
    monkeypatch.setattr(launch, "start", lambda args, log=None: started.append(args) or Process())
    assert not launch.rehome_motor(s.cfg, running, ["-m", "motor"], None) and not started       # 누르기 전
    s.world.move_robot(0.5, 0, 0.3, 1)
    s.board.pwm = [90] * 4
    s.home_robot()
    s.step(0)
    assert s.world.x > 0.5          # motor가 꺼지기 전에는 옮기지 않는다
    assert launch.rehome_motor(s.cfg, running, ["-m", "motor"], None)
    assert old.code == 0 and started == [["-m", "motor"]] and running["motor"] is not old
    s.step(0.05)
    assert (s.world.x, s.world.yaw) == (s.cfg["START_X"], 0) and s.board.pwm == [0] * 4       # 꺼진 motor의 명령이 남지 않는다
    assert not launch.rehome_motor(s.cfg, running, ["-m", "motor"], None)       # 한 번 누르면 한 번만


def test_other_ways_cannot_go_home(make):
    s = make(restarts=False)
    s.world.move_robot(0.5, 0, 0, 1)
    s.home_robot()
    s.step(0)
    assert not s.can_home and s.world.x > 0.5


@pytest.mark.parametrize("options, can", [([], True), (["--pi"], False)])
def test_launch_tells_simulator(monkeypatch, options, can):
    """평소 실행에서만 motor를 다시 켤 수 있다고 알린다."""
    if options and sys.platform != "win32":
        pytest.skip("--pi는 윈도우에서만 된다")
    calls = []
    monkeypatch.setattr(launch, "start", lambda args, pos=None, log=None, **extra: calls.append((args, extra)) or Process())
    monkeypatch.setattr(launch, "busy_ports", lambda *a: [])
    monkeypatch.setattr(launch, "wait_for_sim", lambda *a: False)
    monkeypatch.setattr(sys, "argv", ["launch.py", *options])
    with pytest.raises(SystemExit):
        launch.main()
    args, extra = calls[0]
    assert "motor" in args[args.index("--real") + 1].split(",") and (extra.get("MOTOR_RESTARTS") == "1") == can
