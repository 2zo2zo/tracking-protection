# simulation의 vehicle_risk, worker_tracker와 둘에 main 값을 넘겨주는 team_input을 main과 함께 켜고 끔
# main.py가 부름. 각자 따로 도는 프로그램이고, 값은 ZeroMQ로 주고받음. 켜지 못해도 main은 계속 돌고 이유는 터미널에 나옴
import os
import subprocess
import sys
from pathlib import Path

FOLDER = Path(__file__).resolve().parent.parent / "simulation"
MODULES = ("team_input", "vehicle_risk.node", "worker_tracker")
_running = []


def _python():
    """세 프로그램을 실행할 python 파일의 경로 (켜는 조건이 아님. 켜는 것은 언제나 main). 패키지가 설치된 simulation/.venv가 있으면 그것, 없으면 main과 같은 python."""
    venv = FOLDER / ".venv" / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    return str(venv) if venv.exists() else sys.executable


def start(virtual=False):
    """세 프로그램을 켬. virtual = 시뮬레이터인지 (가상 카메라의 보정값을 씀)."""
    env = {k: v for k, v in os.environ.items() if k != "VIRTUAL_CAMERA"}
    if virtual:
        env["VIRTUAL_CAMERA"] = "1"
    for module in MODULES:
        try:
            _running.append(subprocess.Popen([_python(), "-u", "-m", module], cwd=FOLDER, env=env))
        except OSError as e:
            print(f"[main] {module}을(를) 켜지 못함: {e}", flush=True)


def stop():
    """모두 끄고 끝날 때까지 기다림."""
    for p in _running:
        p.terminate()
    for p in _running:
        try:
            p.wait(3)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
    _running.clear()
