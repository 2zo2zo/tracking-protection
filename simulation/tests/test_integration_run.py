"""통합 검증 실행 파일: tools/integration.py, features/run_main.py, "통합 검증.bat"와 .sh"""
import subprocess
import sys
import time

import pytest

from config import DEFAULT_PATH, feature_config, load_config
from tools import integration
from tools.integration import MAIN, SIM, Program, commands, watch

ROOT = DEFAULT_PATH.parent
TEAM = ROOT.parent / "auto" / "avoidance_side" / "config.py"

RUN_MAIN = """
import runpy, sys
import features.run_main as r
if {real}:
    r.on_virtual_robot = lambda: False
runpy.run_module = lambda name, **_: print("켬", name, sys.argv[1])
sys.argv = ["run_main", *{args}]
r.main()
from auto.avoidance_side import guard
print("확인", guard.SideGuard._physical_guard_verified(), guard.SideGuard._rear_coordinate_verified(), guard.cfg.REAR_CAMERA_OFFSET_X)
"""


def run_main(tmp_path, *args, real=False):
    """main을 켜기 직전까지 실행한다. sim.run_code처럼 가상 부품이 먼저 불리게 한다."""
    from sim.board import parts_env
    code = RUN_MAIN.format(real=real, args=list(args)).replace("from auto", f"sys.path.append({str(ROOT.parent)!r})\nfrom auto")
    return subprocess.run([sys.executable, "-X", "utf8", "-c", code], cwd=ROOT, env=parts_env(), capture_output=True, text=True,
                          encoding="utf-8", timeout=60, stdin=subprocess.DEVNULL)


def test_temp_values_unlock_the_guard(tmp_path):
    """팀 설정의 빈 칸만 임시값으로 채워 방호가 풀리고, 팀이 정한 칸은 그대로 쓴다. 팀이 칸을 더 채워도 맞아야 한다."""
    before, cfg, team = TEAM.read_bytes(), load_config(), {}
    exec(before.decode("utf-8"), team)
    values = {**cfg["FEATURES"]["GUARD"]["TEAM_CONFIG"], **cfg["FEATURES"]["INTEGRATION"]["TEAM_CONFIG_REAR"], "REAR_CAMERA_OFFSET_X": cfg["REAR_CAM_X"]}
    blank = {n for n in values if team[n] is None or team[n] is False}
    r = run_main(tmp_path)
    lines = [line.strip() for line in r.stdout.splitlines()]
    offset = values["REAR_CAMERA_OFFSET_X"] if "REAR_CAMERA_OFFSET_X" in blank else team["REAR_CAMERA_OFFSET_X"]
    assert f"확인 True True {offset}" in lines, r.stdout + r.stderr
    assert f"임시값 {len(blank)}개" in r.stdout
    for name, value in values.items():          # 켤 때마다 목록을 보여 준다
        assert (f"{name} = {value}" if name in blank else f"{name}은(는) 팀이 정한 {team[name]}을(를) 씁니다") in lines, r.stdout
    assert "켬 sim.run_code " + str(ROOT.parent / "main" / "main.py") in r.stdout
    assert TEAM.read_bytes() == before


def test_no_temp_keeps_team_config(tmp_path):
    r = run_main(tmp_path, "--no-temp")
    assert "임시값 없음" in r.stdout and "시험용 임시값" not in r.stdout, r.stdout + r.stderr
    team = {}
    exec(TEAM.read_text(encoding="utf-8"), team)
    assert f"확인 {team['HARDWARE_CONTROL_ENABLED'] is True}" in r.stdout and str(team["REAR_CAMERA_OFFSET_X"]) in r.stdout


@pytest.mark.parametrize("args", [(), ("--no-temp",)])
def test_refuses_on_real_robot(tmp_path, args):
    r = run_main(tmp_path, *args, real=True)
    assert r.returncode and "실물 로봇에서는 실행하지 않습니다" in r.stderr and "켬" not in r.stdout


ONE_COPY = """
import subprocess, sys
import features.run_main as r
folder = r.DEFAULT_PATH.parent.parent / "main"
names = r.CFG["FEATURES"]["INTEGRATION"]["PROGRAMS"]
def no(*a, **k):
    raise AssertionError("main이 프로그램을 켬")
subprocess.Popen = no
r.keep_one_copy(folder, {names})
import programs
assert programs.__file__ == str(folder / "programs.py")
programs.start(virtual=True)
programs.stop()
print("켠 것", programs._running)
"""


def one_copy(names):
    from sim.board import parts_env
    return subprocess.run([sys.executable, "-X", "utf8", "-c", ONE_COPY.replace("{names}", names)], cwd=ROOT, env=parts_env(), capture_output=True,
                          text=True, encoding="utf-8", timeout=60, stdin=subprocess.DEVNULL)


def test_main_starts_no_second_copy():
    r = one_copy("names")
    assert r.returncode == 0 and "통합 검증이 켠 것을 씁니다" in r.stdout and "켠 것 []" in r.stdout, r.stdout + r.stderr


@pytest.mark.parametrize("names", ["names[1:]", "[*names, 'alarm']"])
def test_stops_when_program_lists_differ(names):
    """config.yaml의 PROGRAMS가 main/programs.py의 MODULES보다 적거나 많으면 알리고 켜지 않는다."""
    r = one_copy(names)
    assert r.returncode and "INTEGRATION: PROGRAMS" in r.stderr and "맞춘 뒤 다시 실행하세요" in r.stderr and "켠 것" not in r.stdout, r.stdout + r.stderr


def test_fills_only_blanks():
    code = """
from features.run_main import fill_blanks
from types import SimpleNamespace as N
team = N(a=None, b=False, c=0.0, d=0.5, e=True)
print(fill_blanks(team, dict(a=1, b=True, c=9, d=9, e=False)), team)
fill_blanks(team, dict(z=1))
"""
    from sim.board import parts_env
    r = subprocess.run([sys.executable, "-X", "utf8", "-c", code], cwd=ROOT, env=parts_env(), capture_output=True, text=True,
                       encoding="utf-8", timeout=60)
    assert "({'a': 1, 'b': True}, {'c': 0.0, 'd': 0.5, 'e': True}) namespace(a=1, b=True, c=0.0, d=0.5, e=True)" in r.stdout, r.stderr
    assert "없는 이름입니다: z" in r.stderr


def test_what_is_started():
    """시뮬레이터는 여섯 채널을 보내지 않고, alarm은 켜지 않는다."""
    cfg = load_config()
    plan = commands(cfg)
    assert list(plan) == [SIM, "team_input", "vehicle_risk", "worker_tracker", MAIN]
    sim = plan[SIM]
    assert set(sim[sim.index("--real") + 1].split(",")) == {"detector", "line_follow", "sensors", "motor", "vehicle_risk", "worker_tracker"}
    assert "--parts-drive" in sim
    assert "--no-temp" not in plan[MAIN] and "--no-temp" in commands(cfg, True)[MAIN]


def test_only_start_positions_change():
    before, cfg = load_config(), feature_config(load_config(), "INTEGRATION")
    assert cfg["START_X"] == before["FEATURES"]["INTEGRATION"]["CONFIG"]["START_X"]
    assert cfg["SIM"]["VEHICLE"]["START_X"] == 0        # 자동 검증의 차량은 트랙 끝에서 나온다
    cfg["START_X"], cfg["SIM"]["VEHICLE"]["START_X"] = before["START_X"], before["SIM"]["VEHICLE"]["START_X"]
    assert cfg == before


def test_run_files():
    bat, sh = (ROOT / "통합 검증.bat").read_bytes(), (ROOT / "통합 검증.sh").read_bytes()
    assert bat.count(b"\n") == bat.count(b"\r\n") and b"tools\\integration.py %*" in bat
    assert b"\r" not in sh and b'tools/integration.py "$@"' in sh


@pytest.fixture
def start(tmp_path, monkeypatch):
    monkeypatch.setattr(integration, "ROOT", tmp_path)
    running = []

    def go(name, code):
        running.append(Program(name, ["-c", code], tmp_path / f"{name}.txt"))
        return running[-1]
    yield go
    for p in running:
        p.stop()


FOREVER = "import time; print('켜짐'); time.sleep(60)"


def test_tells_who_died_and_keeps_the_rest(start):
    programs = {SIM: start("sim", FOREVER), "team_input": start("team_input", "raise ValueError('까닭')"),
                "vehicle_risk": start("vehicle_risk", FOREVER)}
    end = time.monotonic() + 3
    problems = watch(programs, lambda: time.monotonic() < end)
    assert len(problems) == 1 and "team_input이(가) 도중에 꺼졌습니다. 종료 코드 1" in problems[0] and "ValueError: 까닭" in problems[0]
    assert "team_input.txt" in problems[0] and "까닭" in programs["team_input"].log.read_text(encoding="utf-8")
    assert all(programs[n].process.poll() is None for n in (SIM, "vehicle_risk"))


@pytest.mark.parametrize("name", [SIM, MAIN])
def test_closing_a_window_ends_all(start, name):
    programs = {n: start(n, "pass" if n == name else FOREVER) for n in (SIM, "team_input", MAIN)}
    end = time.monotonic() + 10
    assert watch(programs, lambda: time.monotonic() < end) == [] and time.monotonic() < end


def test_busy_team_ports():
    import zmq
    s = zmq.Context.instance().socket(zmq.XSUB)
    port = s.bind_to_random_port("tcp://127.0.0.1")
    old = integration.PUB_ADDR
    integration.PUB_ADDR = f"tcp://127.0.0.1:{port}"
    try:
        assert f"브로커 받기({port})" in integration.busy_team_ports()
    finally:
        integration.PUB_ADDR = old
        s.close()
