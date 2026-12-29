"""기능 하나만 켜기: config.yaml의 FEATURES, tools/launch.py --feature, "기능별 실행" 폴더"""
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


GUARD = """
import sys, time
sys.path.insert(0, {root!r})
from features.mode2_guard import make_bridge, move_time
from features.team import load
import config
mods = load("avoidance_side", "config", "coordinate_transform", "prediction_side", "cutin_side")
assert sys.modules["config"] is config and mods[0].__file__ != config.__file__     # 이름이 같은 두 파일이 섞이지 않는다
bridge, t = make_bridge(*mods), time.monotonic()
robot = dict(t=t, ok=True, y=0.17, psi_deg=0.0, lane_width=0.59, lane_mode="both")
def see(distance, enter):
    global t
    t = robot["t"] = t + 0.1
    w = dict(t=t, id=1, x=0.6, y=0.30 - distance, distance=distance, will_enter_20cm=enter, valid=True, src="meas")
    return bridge.update([w], robot, now_ts=t, area_clear=True)
print(see(0.45, False).control.mode)
out = see(0.35, True)
print(out.control.mode, out.control.cmd[1] > 0, 0.1 <= move_time(out, 0.1) <= 0.4)
"""


def test_guard_connects_to_team_code(tmp_path):
    code = tmp_path / "guard.py"
    code.write_text(GUARD.format(root=str(ROOT)), encoding="utf-8")
    r = run_code(code)
    assert r.stdout.split() == ["NORMAL", "CUT_IN", "True", "True"], r.stdout + r.stderr


def test_line_reads_the_right_side():
    """후방 카메라에서는 따라가는 왼쪽 라인이 오른쪽에 보인다."""
    code = ("import sys; sys.path[:0] = [r'%s', 'sim/parts']; from types import SimpleNamespace as N; import numpy as np\n"
            "from features.mode2_line import lane_robot\n"
            "lane = N(pts_left=np.array([[0, 1.5]]), pts_right=np.array([[0, 0.7]]))\n"
            "print(*(lane_robot(N(robot={'y': 0.1}, lane=lane), rear, None)['x_far'] for rear in (False, True)))" % ROOT)
    r = subprocess.run([sys.executable, "-X", "utf8", "-c", code], cwd=ROOT, capture_output=True, text=True, encoding="utf-8")
    assert r.stdout.split() == ["1.5", "0.7"], r.stderr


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
