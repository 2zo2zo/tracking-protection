"""모드1, 2 통합 자동 검증: 정한 경로로 작업자와 차량을 움직이고 시뮬레이터의 참 위치로 판정한다.

python tools/integration_check.py                       모두 한 번씩
python tools/integration_check.py --only 2,6_10 --runs 5
python tools/integration_check.py --no-temp --only 6_10   모드2 방호의 빈 설정을 채우지 않고
python tools/integration_check.py --judge logs/integration_check      남은 기록만 다시 판정한다
기록은 logs/integration_check/<시나리오>-<번째>.json, 결과는 같은 폴더의 results.jsonl.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from config import load_config  # noqa: E402
from sim.core import PROGRAMS  # noqa: E402
from sim.scenario import KILL, SCENARIOS  # noqa: E402
from tools.check_empty_list import NAME as EMPTY, check as check_empty  # noqa: E402
from tools.check_rules import judge  # noqa: E402
from tools.integration import MAIN, SIM, Program, busy_team_ports, commands, say  # noqa: E402
from tools.launch import busy_ports, wait_for_sim  # noqa: E402

LIMIT = 170     # 초, 한 번이 이보다 길면 멈춘 것으로 본다
NAMES = [*SCENARIOS, EMPTY]     # 13e만 시뮬레이터 없이 두 코드를 불러 확인한다 (tools/check_empty_list.py)


class Quiet(Program):
    """출력은 로그에만 적고, 시나리오가 끄라고 한 프로그램을 끈다."""
    kill = staticmethod(lambda name: None)

    def _read(self):
        with open(self.log, "w", encoding="utf-8", newline="\n") as out:
            for raw in self.process.stdout:
                line = raw.decode("utf-8", "replace").rstrip()
                if line.startswith(KILL):
                    self.kill(line.removeprefix(KILL))
                out.write(f"{time.monotonic():.3f} {line}\n")
                out.flush()
                self.lines = [*self.lines[-40:], line]


def run(cfg, name, out, no_temp=False):
    """시나리오 하나. (기록 또는 None, 도중에 꺼진 프로그램의 설명)"""
    plan, programs, killed, problems = commands(cfg, no_temp), {}, set(), []
    plan[SIM] = ["-m", "sim.scenario", name, str(out), *plan[SIM][2:]]
    logs = out.with_suffix("")
    logs.mkdir(parents=True, exist_ok=True)
    out.unlink(missing_ok=True)

    def kill(target):
        killed.add(target)
        programs[target].process.kill()
    Quiet.kill = staticmethod(kill)
    try:
        for n, a in plan.items():
            programs[n] = Quiet(n, a, logs / f"{'sim' if n == SIM else n}.txt")
            if n == SIM and not wait_for_sim(programs[n].process):
                return None, ["시뮬레이터가 켜지지 않음: " + programs[n].why()]
        end = time.monotonic() + LIMIT
        while programs[SIM].process.poll() is None and time.monotonic() < end:
            for n, p in programs.items():
                if n not in killed and n != SIM and p.process.poll() is not None:
                    killed.add(n)
                    problems.append(f"{n}이(가) 도중에 꺼짐: {p.why()}")
            time.sleep(0.05)
        if programs[SIM].process.poll() is None:
            problems.append(f"{LIMIT}초 안에 끝나지 않음")
    finally:
        for p in reversed(programs.values()):
            if p.process.poll() is None:
                p.process.kill()
                p.process.wait()
            p.reader.join(2)
    if not out.exists():
        return None, problems or ["기록이 없음: " + programs[SIM].why()]
    return json.loads(out.read_text(encoding="utf-8")), problems


def free_ports(cfg):
    """앞에 켠 것의 포트가 비기를 잠깐 기다린다. 아직 쓰고 있는 것."""
    for _ in range(20):
        busy = [*busy_ports(cfg, sorted({*PROGRAMS, "worker_tracker", "vehicle_risk"}, key=cfg["PORTS"].get)), *busy_team_ports()]
        if not busy:
            return []
        time.sleep(0.25)
    return busy


def show(result):
    values = {k: round(x, 3) if isinstance(x, float) else x for k, x in result["values"].items()}
    word = {True: "통과", False: "실패", None: "시험되지 않음"}[result["ok"]]
    say(f"{word} {result['scenario']:6} {'; '.join(filter(None, [result.get('untested'), *result['fails']]))}\n       {values}")


def main():
    ap = argparse.ArgumentParser(description="모드1, 2 통합 자동 검증")
    ap.add_argument("--only", default="", help="시나리오 이름 (쉼표로 구분): " + ", ".join(NAMES))
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--first", type=int, default=1, help="몇 번째부터 번호를 붙일지")
    ap.add_argument("--no-temp", action="store_true")
    ap.add_argument("--out", default="logs/integration_check")
    ap.add_argument("--judge", action="store_true", help="돌리지 않고 남은 기록만 다시 판정")
    args = ap.parse_args()
    cfg, folder = load_config(), (ROOT / args.out).resolve()
    names = [n for n in args.only.split(",") if n] or NAMES
    wrong = [n for n in names if n not in NAMES]
    if wrong:
        sys.exit("모르는 시나리오: " + ", ".join(wrong))
    folder.mkdir(parents=True, exist_ok=True)
    if args.judge:
        for f in sorted(folder.glob("*-*.json")):
            log = json.loads(f.read_text(encoding="utf-8"))
            if log["scenario"] in names:
                show(judge(log, cfg))
        return
    os.environ["INTEGRATION_CHECK"] = "1"
    bad = 0
    with open(folder / "results.jsonl", "a", encoding="utf-8", newline="\n") as results:
        for i in range(args.first, args.first + args.runs):
            for name in names:
                start = time.monotonic()
                if name == EMPTY:
                    result = check_empty(cfg)
                else:
                    busy = free_ports(cfg)
                    if busy:
                        sys.exit("이미 실행 중인 프로그램이 있습니다: " + ", ".join(busy))
                    start = time.monotonic()
                    log, problems = run(cfg, name, folder / f"{name}-{i}.json", args.no_temp)
                    result = judge(log, cfg) if log else {"scenario": name, "ok": False, "fails": [], "values": {}}
                    result["fails"] += problems
                    result["ok"] = False if problems else result["ok"]
                result.update(run=i, no_temp=args.no_temp, seconds=round(time.monotonic() - start, 1))
                bad += not result["ok"]
                results.write(json.dumps(result, ensure_ascii=False) + "\n")
                results.flush()
                show(result)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
