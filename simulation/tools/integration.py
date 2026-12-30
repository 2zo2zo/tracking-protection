"""모드1과 모드2를 팀의 실제 main으로 함께 검증한다: 시뮬레이터 + main/main.py + team_input + vehicle_risk + worker_tracker.

"통합 검증.bat"   python tools/integration.py              모드2 방호의 빈 설정에 시험용 임시값을 넣는다
                  python tools/integration.py --no-temp    팀 설정 그대로
우분투에서는 "통합 검증.sh"를 쓴다.

시뮬레이터는 카메라, 모터, 초음파, LED, 부저만 대신하고 판단은 모두 실제 코드가 한다.
시뮬레이터 창이나 main 창을 닫으면 모두 꺼진다. 하나가 도중에 꺼지면 이름과 이유를 알리고 나머지는 계속 돈다.
"""
import argparse
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from config import load_config  # noqa: E402
from sim.board import parts_env  # noqa: E402
from sim.core import PROGRAMS  # noqa: E402
from team_input.topics import TOPICS  # noqa: E402,F401  communication을 찾을 수 있게 한다
from communication.MQ import PUB_ADDR, SUB_ADDR  # noqa: E402
from tools.launch import busy_ports, wait_for_sim  # noqa: E402
from tools.pi_run import find_programs  # noqa: E402

SIM, MAIN = "시뮬레이터", "main"
LAST = 40       # 꺼진 이유를 찾으려고 기억하는 마지막 줄 수


class Program:
    """켜 둔 프로그램 하나. 출력을 로그 파일과 이 창에 함께 적는다."""

    def __init__(self, name, args, log):
        self.name, self.log, self.lines = name, log, []
        env = parts_env(dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONDONTWRITEBYTECODE="1"))
        self.process = subprocess.Popen([sys.executable, "-u", *args], cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()

    def _read(self):
        with open(self.log, "w", encoding="utf-8", newline="\n") as out:
            for raw in self.process.stdout:
                line = raw.decode("utf-8", "replace").rstrip()
                out.write(f"{time.strftime('%H:%M:%S')} {line}\n")
                out.flush()
                self.lines = [*self.lines[-LAST:], line]
                if not line.startswith(":text(warning)"):       # 우분투에 한글 글꼴이 없으면 수백 줄이 나와 다른 알림을 덮는다
                    say(line if line.startswith(f"[{self.name}]") else f"[{self.name}] {line}")

    def why(self):
        """꺼진 이유: 종료 코드와 마지막으로 적은 줄."""
        self.reader.join(2)
        code, last = self.process.returncode, next((x for x in reversed(self.lines) if x.strip()), "출력 없음")
        if code and code < 0:       # 우분투에서 신호로 꺼짐
            code = f"{code}, {signal.Signals(-code).name}"
        return f"종료 코드 {code}, 마지막 출력: {last}"

    def stop(self):
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.reader.join(2)


def say(text):
    code = sys.stdout.encoding or "utf-8"
    print(text.encode(code, "replace").decode(code), flush=True)


def busy_team_ports():
    """main의 브로커가 쓸 포트 중 이미 쓰는 것."""
    busy = []
    for name, address in (("브로커 받기", PUB_ADDR), ("브로커 보내기", SUB_ADDR)):
        host, port = address.removeprefix("tcp://").split(":")
        with socket.socket() as s:
            s.settimeout(0.5)
            if s.connect_ex((host, int(port))) == 0:
                busy.append(f"{name}({port})")
    return busy


def commands(cfg, no_temp=False):
    """켤 순서대로 {이름: 실행 인자}."""
    c = cfg["FEATURES"]["INTEGRATION"]
    ready, missing = find_programs(c["PROGRAMS"])
    if missing:
        sys.exit("폴더가 없는 프로그램: " + ", ".join(missing))
    real = [*c["REPLACES"], *(p for p in ready if p in cfg["PORTS"])]
    return {SIM: ["-m", "sim", "--real", ",".join(real), "--parts-drive", "--no-keyboard",
                  "--feature", "INTEGRATION"], **ready,
            MAIN: ["-m", "features.run_main", *(["--no-temp"] if no_temp else [])]}


def watch(programs, going=lambda: True):
    """시뮬레이터나 main의 창을 닫을 때까지 기다린다. 도중에 꺼진 것의 설명을 돌려준다."""
    running, problems = dict(programs), []
    while going():
        for name in [n for n, p in running.items() if p.process.poll() is not None]:
            p = running.pop(name)
            if p.process.returncode == 0 and name in (SIM, MAIN):
                say(f"[통합 검증] {name} 창을 닫아 모두 끕니다")
                return problems
            problems.append(f"{name}이(가) 도중에 꺼졌습니다. {p.why()} (자세히: {p.log.relative_to(ROOT).as_posix()})")
            say("[통합 검증] !!! " + problems[-1])
            if name == SIM or not running:
                return problems
            say(f"[통합 검증] 나머지는 계속 켜 둡니다: {', '.join(running)}. 시뮬레이터 창을 닫으면 모두 꺼집니다")
        time.sleep(0.2)
    return problems


def main():
    ap = argparse.ArgumentParser(description="모드1, 2 통합 검증")
    ap.add_argument("--no-temp", action="store_true", help="모드2 방호에 시험용 임시값을 넣지 않고 팀 설정 그대로 켜기")
    args = ap.parse_args()
    cfg = load_config()
    if cfg["SIM"]["VIEW"] != "3d":
        sys.exit("카메라 영상은 3D 화면에서만 나옵니다. config.yaml의 SIM: VIEW를 3d로 바꾸세요.")
    plan = commands(cfg, args.no_temp)
    needed = {*PROGRAMS, *(p for p in plan if p in cfg["PORTS"])}
    busy = [*busy_ports(cfg, sorted(needed, key=cfg["PORTS"].get)), *busy_team_ports()]
    if busy:
        sys.exit("이미 실행 중인 프로그램이 있습니다: " + ", ".join(busy) + "\n열려 있는 시뮬레이터나 main을 닫고 다시 실행하세요.")
    time.sleep(0.3)     # 확인하느라 잠깐 연 포트가 완전히 닫힐 시간
    logs = ROOT / cfg["LOGGER"]["DIR"] / cfg["FEATURES"]["INTEGRATION"]["LOG_DIR"]
    logs.mkdir(parents=True, exist_ok=True)
    for name in ("SIGTERM", "SIGHUP"):      # 터미널 창을 닫거나 kill해도 모두 끄게
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: sys.exit(1))
    say("모드1, 2 통합 검증: main 창에서 1 = STOP, 2 = 모드1(작업자 추종), 3 = 모드2(라인 방호). 한글 입력은 영어로 바꾸세요.\n"
        "작업자와 차량은 시뮬레이터 창에서 넣습니다. 시뮬레이터 창이나 main 창을 닫으면 모두 꺼집니다.\n"
        f"로그: {logs.relative_to(ROOT).as_posix()}/<이름>.txt\n")
    programs, problems = {}, []
    try:
        for name, a in plan.items():
            programs[name] = Program(name, a, logs / f"{'sim' if name == SIM else name}.txt")
            if name == SIM and not wait_for_sim(programs[name].process):
                sys.exit("시뮬레이터가 켜지지 않았습니다. " + ("" if programs[name].process.poll() is None else programs[name].why()))
        problems = watch(programs)
    except KeyboardInterrupt:
        pass
    finally:
        for p in reversed(programs.values()):       # main부터 끄고 시뮬레이터를 마지막에
            p.stop()
    if problems:
        sys.exit("\n[통합 검증] 도중에 꺼진 프로그램:\n" + "\n".join(problems))


if __name__ == "__main__":
    main()
