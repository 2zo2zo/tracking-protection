"""Pi 5 성능 제한 (윈도우 전용)."""
import subprocess
import sys
import time

import pytest

from config import load_config
from tools.pi_run import ROOT, Program, calibrate, find_programs, judge, table

pytestmark = pytest.mark.skipif(sys.platform != "win32", reason="윈도우 전용")
PI = load_config()["PI"]


def test_find_programs(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "a" / "__main__.py").touch()
    (tmp_path / "b.py").touch()
    assert find_programs(["a", "b", "c"], tmp_path) == ({"a": ["-m", "a"], "b": ["-m", "b"]}, ["c"])


@pytest.mark.parametrize("args, ok, word", [
    ((True, None, 30, [("workers", 15, 15)]), True, "정상"),
    ((True, None, 30, [("workers", 9, 15)]), False, "주기 미달: workers 9/15Hz"),
    ((True, None, 95, []), False, "CPU"),
    ((False, 1, 0, []), False, "종료됨 (코드 1)"),
])
def test_judge(args, ok, word):
    got = judge(*args, PI)
    assert got[0] is ok and word in got[1]


def test_total_over_limit_is_red():
    row = [("x", 95.0, 0, [], (True, "정상"))]
    assert "\x1b[97;41m" in table(row, (195.0, 0), PI, [], 120, True)[-1]
    assert "\x1b[97;41m" not in table(row, (95.0, 0), PI, [], 120, True)[-1]


def test_design_rates():
    want = {"line_state": 30, "workers": 15, "vehicle_risk": 15, "ultrasonic": 20, "odom": 30, "state": 10, "cmd": 30}
    assert {c: PI["CHANNEL_HZ"][c] for c in want} == want


def test_runs_at_pi_speed_and_measures(tmp_path):
    """보정한 뒤 바쁜 프로그램은 약 100%, 한가한 프로그램은 낮게 나온다."""
    from tools.pi_limit import GB, Slowdown, bench, pick_cores
    mask = pick_cores(2)
    assert bin(mask).count("1") == 2
    slow = Slowdown([], bench() / PI["BENCH"], PI["SLICE"], mask)
    slow.start()
    programs = []
    try:
        speed = calibrate(slow, mask, PI["BENCH"])
        assert speed == pytest.approx(PI["BENCH"], rel=0.1)
        for name, code in (("busy", "while True: pass"), ("idle", "import time\nwhile True: time.sleep(0.05)"),
                           ("crash", "raise SystemExit('문제 발생')")):
            f = tmp_path / f"{name}.py"
            f.write_text(code, encoding="utf-8")
            programs.append(Program(name, [str(f)], mask, GB, tmp_path))
            slow.add(programs[-1].job)
        time.sleep(1.0)
        for p in programs:
            p.samples.clear()
            p.cpu(slow.ratio)
        time.sleep(2.0)
        busy, idle, _ = (p.cpu(slow.ratio) for p in programs)
        assert 80 < busy < 120 and idle < 15
        assert programs[2].process.poll() == 1 and "문제 발생" in programs[2].last_words()
        assert programs[0].process.poll() is None
    finally:
        slow.stop()
        for p in programs:
            p.job.close()
    assert programs[0].process.wait(5) is not None      # 끝낼 때 남지 않는다


def test_ratio_change_does_not_freeze():
    """돌던 중에 비율을 크게 바꿔도 프로그램이 오래 멈추지 않는다."""
    from tools.pi_limit import GB, Job, Slowdown, pick_cores
    slow, job = Slowdown([], 2, PI["SLICE"]), Job(pick_cores(2), GB)
    slow.start()
    try:
        slow.add(job)
        job.start([sys.executable, "-c", "while True: pass"])
        time.sleep(1.5)
        slow.set_ratio(20)
        time.sleep(0.2)
        before = job.cpu_time()
        time.sleep(1.5)
        assert job.cpu_time() - before > 0.03
    finally:
        slow.stop()
        job.close()


def test_bench_option():
    out = subprocess.run([sys.executable, "tools/pi_run.py", "--bench"], cwd=ROOT, capture_output=True).stdout
    assert b"BENCH" in out
