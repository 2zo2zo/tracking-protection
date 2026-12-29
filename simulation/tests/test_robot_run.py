"""로봇 실행.sh: 프로그램 3개만 켜고, 하나가 꺼지면 알리고, 끌 때 모두 끈다. 켜 보는 시험은 리눅스에서만 돈다."""
import os
import re
import signal
import subprocess
import sys
import time

import pytest
import yaml

from config import DEFAULT_PATH, load_config

RUN = DEFAULT_PATH.parent / "로봇 실행.sh"
MODULES = {"team_input": "team_input", "vehicle_risk": "vehicle_risk.node", "worker_tracker": "worker_tracker"}
linux = pytest.mark.skipif(not sys.platform.startswith("linux"), reason="리눅스에서만 켤 수 있다")


def test_file_starts_only_three_programs():
    data = RUN.read_bytes()
    assert b"\r" not in data
    assert re.findall(r"for module in (.+); do", data.decode("utf-8")) == [" ".join(MODULES.values())]


def children(pid):
    """{프로그램 이름: 프로세스 번호}"""
    out = {}
    for child in subprocess.run(["pgrep", "-P", str(pid)], capture_output=True, text=True).stdout.split():
        try:
            with open(f"/proc/{child}/cmdline", encoding="utf-8") as f:
                words = f.read().split("\0")
        except OSError:
            continue
        out |= {name: int(child) for name, module in MODULES.items() if "-m" in words and module in words}
    return out


def alive(pid):
    return os.path.exists(f"/proc/{pid}")


def wait_for(check, seconds=20):
    end = time.monotonic() + seconds
    while not check():
        assert time.monotonic() < end, "기다리던 일이 일어나지 않았습니다"
        time.sleep(0.05)


@pytest.fixture
def start(tmp_path):
    cfg, made = load_config(), []
    cfg["PORTS"] = {k: v + 23000 for k, v in cfg["PORTS"].items()}      # 켜져 있는 프로그램과 겹치지 않게
    (tmp_path / "config.yaml").write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")

    def make():
        log = tmp_path / f"{len(made)}.txt"
        with log.open("wb") as f:
            p = subprocess.Popen(["bash", str(RUN), "--config", str(tmp_path / "config.yaml")], stdout=f,
                                 stderr=subprocess.STDOUT, env={**os.environ, "PYTHON": sys.executable, "VIRTUAL_CAMERA": "1"},
                                 start_new_session=True)
        made.append(p)
        return p, lambda: log.read_text(encoding="utf-8")
    yield make
    for p in made:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()


def ready(text):
    return "main의 값을 기다립니다" in text and text.count("입력을 기다립니다") == 2


@linux
@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM, getattr(signal, "SIGHUP", None)])
def test_stops_everything(start, sig):
    p, log = start()
    wait_for(lambda: ready(log()))
    pids = children(p.pid)
    assert set(pids) == set(MODULES) and "보정값: 실물" in log()
    (os.killpg if sig != signal.SIGTERM else os.kill)(p.pid, sig)     # Ctrl+C와 창 닫기는 모두에게, kill은 이 파일에만 간다
    assert p.wait(8) == 0
    assert not any(map(alive, pids.values())) and "!!!" not in log()


@linux
@pytest.mark.parametrize("name", MODULES)
def test_tells_which_one_died(start, name):
    p, log = start()
    wait_for(lambda: ready(log()))
    pids = children(p.pid)
    os.kill(pids[name], signal.SIGKILL)
    wait_for(lambda: f"!!! {name} 이(가) 꺼졌습니다" in log(), 3)
    time.sleep(0.5)
    assert p.poll() is None and set(children(p.pid)) == set(MODULES) - {name} and log().count("꺼졌습니다") == 1
    os.kill(p.pid, signal.SIGTERM)
    assert p.wait(8) == 0 and not any(map(alive, pids.values()))


@linux
def test_second_run_ends_and_leaves_the_first(start):
    first, log = start()
    wait_for(lambda: ready(log()))
    second, said = start()
    assert second.wait(20) == 1
    assert said().count("꺼졌습니다") == 3 and "이미 쓰는 포트" in said()
    assert first.poll() is None and set(children(first.pid)) == set(MODULES)
