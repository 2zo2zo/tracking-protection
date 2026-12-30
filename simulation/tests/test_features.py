"""기능 하나만 켜기: config.yaml의 FEATURES, tools/launch.py --feature, "기능별 실행" 폴더"""
import re
import subprocess
import sys

import pytest

from config import DEFAULT_PATH, feature_config, load_config
from tools.launch import role_of
from tools.pi_run import find_programs

ROOT = DEFAULT_PATH.parent
RUN = load_config()["FEATURES"]["RUN"]


def run_code(*args):
    return subprocess.run([sys.executable, "-X", "utf8", "-m", "sim.run_code", *map(str, args)], cwd=ROOT,
                          capture_output=True, text=True, encoding="utf-8", timeout=60, stdin=subprocess.DEVNULL)


@pytest.mark.parametrize("name", RUN)
def test_feature_is_ready(name):
    f = RUN[name]
    assert f["TITLE"] and f["HELP"] and ("CODE" in f) != ("PROGRAMS" in f)
    if "CODE" in f:
        assert role_of((ROOT / f["CODE"]).resolve(), load_config()) == "parts"      # motor와 바퀴를 다투지 않게
    else:
        assert not find_programs(f["PROGRAMS"])[1]


@pytest.mark.parametrize("name", RUN)
def test_run_files(name):
    bats = [b for b in (ROOT / "기능별 실행").glob("*.bat") if f"--feature {name}\r\n".encode() in b.read_bytes()]
    assert len(bats) == 1
    data = bats[0].read_bytes()
    assert data.count(b"\n") == data.count(b"\r\n")     # LF가 섞이면 한글이 든 .bat이 오류가 난다
    sh = (ROOT / "기능별 실행" / "기능 실행.sh").read_bytes()
    assert b"\r" not in sh and f". {RUN[name]['TITLE']}".encode() in sh


def test_feature_config_changes_only_its_values():
    before, cfg = load_config(), feature_config(load_config(), "follow")
    assert cfg["START_X"] == 0.3 and cfg["LINE_MARGIN"] != before["LINE_MARGIN"]
    assert cfg["SIM"]["PARTS"]["PORT"] == before["SIM"]["PARTS"]["PORT"]
    assert cfg["SIM"]["CROWD"]["MAX_COUNT"] == before["SIM"]["CROWD"]["MAX_COUNT"]
    assert load_config() == before and feature_config(load_config(), "vehicle_risk") == before


def test_run_code_as_module(tmp_path):
    (tmp_path / "README.md").write_text("", encoding="utf-8")
    (tmp_path / "a").mkdir()
    (tmp_path / "a" / "helper.py").write_text("x = 7", encoding="utf-8")
    (tmp_path / "a" / "main.py").write_text("import os, sys\nfrom .helper import x\nprint(__name__, x, sys.argv[1:], os.getcwd())",
                                            encoding="utf-8")
    r = run_code("-m", tmp_path / "a" / "main.py", "--go")
    assert r.stdout.split(" ", 3)[:3] == ["__main__", "7", "['--go']"] and str(tmp_path) in r.stdout, r.stderr


TEAM = """
import sys, time
sys.path.insert(0, {root!r})
import config
from features.team import CFG, load
"""

GUARD = TEAM + """
import features.mode2_guard as g
if {real}:
    g.on_virtual_robot = lambda: False
module = load(".", "auto.avoidance_side.guard")[0]
assert sys.modules["config"] is config and module.cfg.__file__ != config.__file__     # 이름이 같은 두 파일이 섞이지 않는다
guard, t = g.make_guard(module), time.monotonic() - 0.4
def see(y, vy):
    global t
    t += 0.1
    worker = dict(id=1, x=0.45, y=y, vy=vy, src="meas", in_lane=True)
    return guard.step(dict(t=t, robot=dict(ok=True, y=0.202), workers=[worker]), None, 1, None)
print(see(-0.15, 0.0), guard.mode)
out = see(0.02, 0.15)
print(out[0], guard.mode, guard.why)
"""


def test_guard_connects_to_team_code(tmp_path):
    """로봇과 같은 SideGuard를 부른다: 위험하지 않으면 가만히, 라인 쪽으로 오면 앞으로만 간다."""
    code = tmp_path / "guard.py"
    code.write_text(GUARD.format(root=str(ROOT), real=False), encoding="utf-8")
    out = run_code(code)
    move = re.search(r"None NORMAL\n\[(.+)\] CUT_IN guard_move", out.stdout)
    assert move, out.stdout + out.stderr
    wheels = [float(v) for v in move[1].split(",")]
    assert len(wheels) == 4 and min(wheels) > 0, wheels      # 빠르기는 팀이 정한다. 옆이나 뒤로 가면 음수가 섞인다


def test_guard_uses_only_the_chosen_team_files(tmp_path):
    """방호 담당이 정한 5개만 연결한다. 나머지 둘은 그 파일들이 스스로 부르는 것이다."""
    code = tmp_path / "files.py"
    code.write_text(TEAM.format(root=str(ROOT)) + """
from pathlib import Path
import features.mode2_guard as g
from features.team import FrontCamera, ROOT
class Stop(Exception): pass
def stop(*_): raise Stop
FrontCamera.__init__, FrontCamera.close = lambda self: None, lambda self: None
FrontCamera.read = stop
g.HailoYolo = g.Robot = lambda *a, **k: type("Fake", (), dict(led=print, buzzer=print, close=lambda self: None))()
try:
    g.main()
except Stop:
    pass
files = {Path(m.__file__).resolve() for m in list(sys.modules.values()) if getattr(m, "__file__", None)}
files.add(Path(sys.modules["cutin_side"].cfg.__file__).resolve())
print("파일", *sorted(f.relative_to(ROOT).as_posix() for f in files if ROOT in f.parents and ROOT / "simulation" not in f.parents))
""", encoding="utf-8")
    out = run_code(code)
    side = ["config", "coordinate_transform", "cutin_side", "guard", "prediction_side", "target_position"]
    want = " ".join(["파일", *(f"auto/avoidance_side/{n}.py" for n in side), "coordinate/coordinate.py"])
    assert want in out.stdout.splitlines(), out.stdout + out.stderr


def test_guard_keeps_team_lock_on_real_robot(tmp_path):
    """실물 로봇에서는 팀 설정의 확인 칸을 채우지 않아, 팀의 잠금이 그대로 걸린다."""
    code = tmp_path / "guard.py"
    code.write_text(GUARD.format(root=str(ROOT), real=True), encoding="utf-8")
    out = run_code(code)
    assert "[0, 0, 0, 0] STOP physical_guard_not_verified" in out.stdout, out.stdout + out.stderr


def test_line_connects_to_team_code(tmp_path):
    code = tmp_path / "line.py"
    code.write_text(TEAM.format(root=str(ROOT)) + """
import features.mode2_line, features.team
assert features.team.on_virtual_robot()
auto, cone = load(".", "auto.driving.auto_drive", "auto.driving.cone")
drive, values = auto.AutoDrive(), None
for _ in range(15):
    time.sleep(0.03)
    front = dict(ok=True, y=0.145, psi_deg=0.0, lane_width=0.59, x_far=1.7, cone=None, t=time.monotonic())
    values = drive.step(front, {**front, "y": -0.145})
print(drive.tracker.state, min(values) >= 10, callable(cone.find_cone), callable(cone.hide_cones))
""", encoding="utf-8")
    out = run_code(code)
    assert "DRIVE True True True" in out.stdout, out.stdout + out.stderr


def test_calibration_files_exist_and_are_virtual():
    """팀이 보정 파일의 이름을 바꾸면 여기서 알 수 있다. 시뮬레이터에서는 이 이름이 가상 카메라의 값으로 바뀐다."""
    cfg, team = load_config(), ROOT.parent
    names = cfg["FEATURES"]["CALIB"]
    assert all((team / "coordinate" / n).is_file() and cfg["SIM"]["PARTS"]["CALIB_FILES"][n] == camera for camera, n in names.items())
    options = RUN["follow"]["OPTIONS"]
    assert options[options.index("--floor") + 1] == "coordinate/" + names["front"]


def test_start_key_is_pressed_once():
    """스페이스바로 출발하는 코드를 켜면 한 번만 대신 눌러 준다. 사람이 누른 키는 그대로 간다."""
    code = ("import sys, os; sys.path.insert(0, 'sim/parts'); os.environ['START_KEY'] = ' '; import cv2, time\n"
            "press = cv2.waitKey.__globals__['_press_once']; got = []\n"
            "cv2.waitKey = lambda *a: got.pop(0) if got else -1\n"
            "k = press(' ', 0.1); print(k(1)); time.sleep(0.15); got.append(ord('q')); print(k(1), k(1), k(1))")
    r = subprocess.run([sys.executable, "-X", "utf8", "-c", code], cwd=ROOT, capture_output=True, text=True, encoding="utf-8")
    assert r.stdout.split() == ["-1", str(ord("q")), "32", "-1"], r.stderr


@pytest.mark.parametrize("name", [None, *RUN])
def test_starts_with_robot_only(name):
    """어떤 실행 파일로 켜도 처음에는 작업자, 차량, 라바콘이 없다."""
    from sim.crowd import Crowd
    from sim.world import World
    cfg = load_config() if name is None else feature_config(load_config(), name)
    w = World(cfg)
    crowd = Crowd(w)
    crowd.spawn()
    assert not w.workers and not w.vehicles and not w.cones
    assert crowd.add() and len(w.workers) == 1      # "작업자 +" 버튼


def test_vehicle_warning_lights_the_robot():
    """경고 단계만 화면에 나오고 LED와 부저가 꺼져 있지 않게 alarm도 켠다."""
    assert {"camera", "detector", "vehicle_risk", "alarm"} <= set(RUN["vehicle_risk"]["PROGRAMS"])
