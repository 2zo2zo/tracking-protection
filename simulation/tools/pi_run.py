"""판단 프로그램들을 Raspberry Pi 5 성능 안에서 돌려 보고 사용량을 표로 보여준다 (윈도우 전용).

실행: python tools/pi_run.py              config.yaml의 PI.PROGRAMS 중 만들어진 것을 모두 실행
      python tools/pi_run.py tools/logger.py   특정 파일도 함께 실행
      python tools/pi_run.py --bench       계산 속도만 재기 (실제 Pi에서 재서 PI.BENCH에 적는다)
"""
import argparse
import math
import os
import shutil
import subprocess
import sys
import time
from collections import Counter, deque
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from bus import FRAME_CHANNELS, Subscriber  # noqa: E402
from config import load_config  # noqa: E402
from sim.board import parts_env  # noqa: E402
from tools.monitor import BOLD, RED, RESET, YELLOW, fit  # noqa: E402
from tools.pi_limit import GB, bench  # noqa: E402

PROBE = "import sys; sys.path.insert(0, sys.argv[1]); from tools.pi_limit import bench; "\
        "import time; time.sleep(0.4); print(bench(1.0), flush=True)"     # 감속이 걸린 뒤에 잰다


def find_programs(names, root=ROOT):
    """만들어져 있는 프로그램 {이름: 실행 인자}와 아직 없는 이름들."""
    ready, missing = {}, []
    for n in names:
        if (root / n / "__main__.py").exists() or (root / f"{n}.py").exists():
            ready[n] = ["-m", n]
        elif (root / n / "node.py").exists():
            ready[n] = ["-m", f"{n}.node"]
        elif (root / n / f"{n}.py").exists():
            ready[n] = [f"{n}/{n}.py"]
        else:
            missing.append(n)
    return ready, missing


def mode_programs(cfg, names):
    """지금 mode에서 켤 (만들어진 것, 아직 없는 이름들). 2모드는 follower도 켠다."""
    extra = ["follower"] if cfg["mode"] == "follow_worker" and "follower" not in names else []
    return find_programs([*names, *extra])


def judge(alive, code, cpu, rates, pi):
    """(정상인가, 설명). cpu = Pi 코어 하나를 100으로 본 %, rates = [(채널, 실제 Hz, 목표 Hz)]."""
    if not alive:
        return False, f"종료됨 (코드 {code})"
    slow = [f"{c} {hz:.0f}/{want}Hz" for c, hz, want in rates if hz < want * pi["RATE_OK"]]
    if slow:
        return False, "주기 미달: " + ", ".join(slow)
    if cpu >= pi["CPU_WARN"]:
        return False, "CPU 한도에 가까움"
    return True, "정상"


class Program:
    def __init__(self, name, args, mask, memory, log_dir):
        from tools.pi_limit import Job
        self.name, self.log = name, log_dir / f"pi_{name}.txt"
        self.job = Job(mask, memory)
        env = parts_env(dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1",
                             OMP_NUM_THREADS="2", OPENBLAS_NUM_THREADS="2"))
        with open(self.log, "wb") as out:
            self.process = self.job.start([sys.executable, *args], cwd=ROOT, env=env,
                                          stdout=out, stderr=subprocess.STDOUT)
        self.samples = deque([(time.perf_counter(), 0.0)])

    def cpu(self, ratio, window=3.0):
        """최근 몇 초의 평균 CPU. Pi 코어 하나를 꽉 쓰면 100."""
        now = time.perf_counter()
        self.samples.append((now, self.job.cpu_time()))
        while len(self.samples) > 2 and now - self.samples[1][0] > window:
            self.samples.popleft()
        (t0, c0), (t1, c1) = self.samples[0], self.samples[-1]
        return (c1 - c0) / max(t1 - t0, 1e-6) * ratio * 100

    def last_words(self):
        lines = self.log.read_text(encoding="utf-8", errors="replace").strip().splitlines()
        return lines[-1] if lines else ""


def calibrate(slow, mask, target):
    """제한된 상태의 실제 계산 속도가 target이 되도록 느려지는 정도를 맞춘다. 맞춘 뒤의 속도를 돌려준다.

    속도가 비율에 정확히 반비례하지 않으므로, 앞의 두 측정에서 기울기를 구해 맞춘다.
    """
    from tools.pi_limit import Job
    tried = []      # (비율, 속도)
    for _ in range(8):
        job = Job(mask, GB)
        slow.add(job)
        p = job.start([sys.executable, "-c", PROBE, str(ROOT)], stdout=subprocess.PIPE, text=True)
        speed = float(p.communicate()[0])
        slow.remove(job)
        job.close()
        tried.append((slow.ratio, speed))
        if abs(speed / target - 1) < 0.05 or (slow.ratio == 1 and speed < target):
            break
        slope = -1.0
        if len(tried) > 1 and abs(math.log(tried[-1][0] / tried[-2][0])) > 0.02:
            slope = math.log(tried[-1][1] / tried[-2][1]) / math.log(tried[-1][0] / tried[-2][0])
            slope = min(-0.3, max(-2.0, slope))
        slow.set_ratio(slow.ratio * (target / speed) ** (1 / slope))
    ratio, speed = min(tried, key=lambda r: abs(math.log(r[1] / target)))
    slow.set_ratio(ratio)
    return speed


def table(rows, total, pi, notes, width, color):
    paint = (lambda c, s: c + s + RESET) if color else (lambda c, s: s)
    out = [paint(BOLD, fit(fit("프로그램", 20) + fit("Pi CPU", 10) + fit("메모리", 11) + fit("주기", 30) + "판정", width))]
    for name, cpu, mem, rates, (ok, why) in rows:
        hz = "  ".join(f"{c} {h:.0f}/{w}" for c, h, w in rates) or "-"
        line = fit(fit(name, 20) + fit(f"{cpu:.0f}%", 10) + fit(f"{mem / 2**20:.0f} MB", 11) + fit(hz, 30) + why, width)
        out.append(line if ok else paint(RED, line))
    cpu, mem = total
    limit = (pi["CORES"] - pi["RESERVED_CORES"]) * 100
    line = fit(fit("합계", 20) + fit(f"{cpu:.0f}%", 10) + fit(f"{mem / 2**20:.0f} MB", 11)
               + f"한도: CPU {limit}% (코어 {limit // 100}개), 메모리 {pi['MEMORY_GB']} GB", width)
    over = cpu > limit * pi["CPU_WARN"] / 100 or mem > pi["MEMORY_GB"] * GB
    out.append(paint(RED, line) if over else line)
    return out + [paint(YELLOW, fit(n, width)) for n in notes]


def main():
    cfg = load_config()
    pi = cfg["PI"]
    ap = argparse.ArgumentParser(description="Pi 5 성능으로 실행")
    ap.add_argument("files", nargs="*", help="함께 실행할 파이썬 파일")
    ap.add_argument("--bench", action="store_true", help="계산 속도만 재고 끝내기")
    args = ap.parse_args()
    if args.bench:
        print(f"계산 속도: {bench(3.0):.2f}  (실제 Pi 5에서 잰 값이면 config.yaml의 PI: BENCH에 적으세요)")
        return
    if sys.platform != "win32":
        sys.exit("이 도구는 윈도우에서만 씁니다. 실제 Pi에서는 프로그램을 그냥 실행하세요.")
    from tools.pi_limit import Slowdown, pick_cores

    ready, missing = mode_programs(cfg, pi["PROGRAMS"])
    for f in args.files:
        if not (ROOT / f).is_file():
            sys.exit(f"파일이 없습니다: {f}")
        ready[Path(f).stem] = [f]
    missing = [n for n in missing if n not in ready]
    notes = ["아직 없는 프로그램: " + ", ".join(missing)] if missing else []
    if not ready:
        notes.append("실행할 프로그램이 없습니다. 폴더가 생기면 자동으로 함께 실행됩니다.")

    log_dir = ROOT / cfg["LOGGER"]["DIR"]
    log_dir.mkdir(exist_ok=True)
    mask = pick_cores(pi["CORES"] - pi["RESERVED_CORES"])
    slow = Slowdown([], bench() / pi["BENCH"], pi["SLICE"], mask)
    slow.start()
    programs, sub = [], None
    try:
        if ready:
            print("Pi 5 속도에 맞추는 중...", flush=True)
            speed = calibrate(slow, mask, pi["BENCH"])
            notes.insert(0, f"속도 보정: 목표 {pi['BENCH']:.2f}, 실제 {speed:.2f} ({speed / pi['BENCH'] * 100:.0f}%)")
            if speed < pi["BENCH"] * 0.85:
                notes.insert(1, "이 PC가 지금 Pi보다 느리게 돌고 있어 실제보다 나쁘게 나올 수 있습니다.")
        for name, a in ready.items():
            programs.append(Program(name, a, mask, pi["MEMORY_GB"] * GB, log_dir))
            slow.add(programs[-1].job)
        senders = cfg["CHANNELS"]
        mine = [c for c, s in senders.items() if s in ready and c not in FRAME_CHANNELS]
        if mine:
            sub = Subscriber(cfg, mine)
        watch(cfg, programs, mine, sub, slow, notes)
    except KeyboardInterrupt:
        pass
    finally:
        slow.stop()
        for p in programs:
            p.job.close()
        if sub:
            sub.close()


def watch(cfg, programs, channels, sub, slow, notes):
    pi, tty = cfg["PI"], sys.stdout.isatty()
    if tty:
        os.system("")
        print("\x1b[2J", end="")
    began = last = time.perf_counter()
    history = deque()       # (시각, 그 구간의 채널별 개수)
    while True:
        count = Counter()
        while (left := last + pi["PRINT_PERIOD"] - time.perf_counter()) > 0:
            if sub:
                count.update(r.channel for r in sub.poll_raw(max(0.001, left)))
            else:
                time.sleep(left)
        now = time.perf_counter()
        history.append((now - last, count))
        last = now
        while len(history) > 3:
            history.popleft()
        span = sum(s for s, _ in history)
        warming = now - began < pi["WARMUP"]
        rows, total_cpu, total_mem, tail = [], 0.0, 0, []
        for p in programs:
            cpu, mem = p.cpu(slow.ratio), p.job.peak_memory()
            rates = [(c, sum(n[c] for _, n in history) / span, pi["CHANNEL_HZ"][c])
                     for c in channels if cfg["CHANNELS"][c] == p.name]
            code = p.process.poll()
            verdict = judge(code is None, code, cpu, rates, pi)
            if warming and code is None:
                verdict = (True, "준비 중")
            if code is not None:
                cpu = 0.0
                tail.append(f"{p.name}: {p.last_words()} (자세히: {p.log.relative_to(ROOT)})")
            rows.append((p.name, cpu, mem, rates, verdict))
            total_cpu, total_mem = total_cpu + cpu, total_mem + mem
        clock = time.strftime("%H:%M:%S")
        if tty:
            lines = table(rows, (total_cpu, total_mem), pi, notes + tail, shutil.get_terminal_size().columns - 1, True)
            print("\x1b[H" + "".join(f"{ln}\x1b[K\n" for ln in [clock + "  Pi 5 성능으로 실행 중  Ctrl+C 종료", *lines])
                  + "\x1b[J", end="", flush=True)
        else:
            print(clock, *table(rows, (total_cpu, total_mem), pi, notes + tail, 160, False), "", sep="\n", flush=True)


if __name__ == "__main__":
    main()
