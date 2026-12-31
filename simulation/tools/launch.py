"""시뮬레이터와 만들어진 로봇 프로그램을 한 번에 켜고, 시뮬레이터 창을 닫으면 모두 끈다.

"시뮬레이터 실행.bat"   python tools/launch.py              LAUNCH.PROGRAMS 중 만들어진 것 + monitor
"Pi 성능으로 실행.bat"  python tools/launch.py --pi         PI.PROGRAMS를 pi_run으로 Pi 5 성능에 맞춰 실행
"내 코드 실행.bat"      python tools/launch.py --code 파일 [옵션]  그 파일을 가상 부품과 함께 실행
"기능별 실행" 폴더      python tools/launch.py --feature 이름      팀의 기능 하나만 실행 (config.yaml의 FEATURES: RUN)
우분투에서는 같은 이름의 .sh를 쓴다. --pi는 윈도우에서만 된다.

아직 없는 프로그램이 할 일은 시뮬레이터가 대신한다.
"""
import argparse
import os
import shlex
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from bus import Publisher  # noqa: E402
from config import load_config  # noqa: E402
from sim.board import ask, parts_env  # noqa: E402
from sim.core import PROGRAMS  # noqa: E402
from sim.run_code import files_of, modules_of  # noqa: E402
from tools.pi_run import find_programs, mode_programs  # noqa: E402


def busy_ports(cfg, programs):
    """필요한 포트 중 이미 쓰는 것."""
    busy = []
    for program in programs:
        try:
            Publisher(cfg, program).close()
        except RuntimeError:
            busy.append(f"{program}({cfg['PORTS'][program]})")
    return busy


def start(args, pos=None, log=None, **extra):
    env = parts_env(dict(os.environ, PYTHONIOENCODING="utf-8", **extra))
    if pos:
        env["SDL_VIDEO_WINDOW_POS"] = f"{pos[0]},{pos[1]}"
    if log is None:
        return subprocess.Popen([sys.executable, *args], cwd=ROOT, env=env)
    with open(log, "wb") as out:
        return subprocess.Popen([sys.executable, "-u", *args], cwd=ROOT, env=env, stdout=out, stderr=subprocess.STDOUT)


def mentions(path, *words):
    """파일이나 그 파일이 불러 쓰는 같은 프로젝트의 파일에 이 단어가 있는지."""
    return any(w in f.read_text(encoding="utf-8", errors="replace") for f in files_of(path) for w in words)


def role_of(path, cfg):
    """실행할 파일이 맡는 역할: 설계서의 프로그램 이름, "parts"(부품을 직접 다룸), 또는 None(그 밖)."""
    name = path.parent.name if path.name == "__main__.py" else path.stem
    if name in cfg["PORTS"] or name == "alarm":
        return name
    return "parts" if modules_of(path) & {"Raspbot_Lib", "McLumk_Wheel_Sports", "mecanum"} else None


def opens_camera(path):
    return mentions(path, "VideoCapture", "picamera2")


def seeing_programs(programs, view, role=None, direct=False):
    """camera를 켤 수 없으면 그 영상이 필요한 프로그램도 함께 뺀다. 빠진 프로그램의 메시지는 시뮬레이터가 대신 보낸다.

    view = 화면 종류, role = 실행할 코드의 역할, direct = 그 코드가 카메라를 직접 여는가.
    """
    taken = direct and role not in ("camera", "detector")       # 카메라는 한 프로그램만 열 수 있다
    if view == "3d" and not taken:      # 카메라 영상은 3D 화면에서만 나온다
        return programs
    return {n: a for n, a in programs.items() if n not in ("camera", "detector", "line_follow")}


def ask_options(path):
    """옵션을 받는 파일이면 물어본다. 끌어다 놓기로는 옵션을 적을 수 없다."""
    source = path.read_text(encoding="utf-8", errors="replace")
    if "sys.argv" not in source and "argparse" not in source:
        return []
    print(f"{path.name}은(는) 옵션을 받을 수 있는 코드입니다. 예: run --source 0")
    try:
        line = input("옵션 (없으면 그냥 Enter): ")
    except EOFError:
        return []
    return [w.strip('"') for w in shlex.split(line, posix=False)]     # 윈도우 경로의 역슬래시를 그대로 둔다


def wait_for_sim(sim, seconds=20):
    end = time.monotonic() + seconds
    while sim.poll() is None and time.monotonic() < end:
        try:
            if ask("hello"):
                return True
        except OSError:
            pass
        time.sleep(0.05)
    return False


def rehome_motor(cfg, running, args, log):
    """화면에서 로봇 위치 초기화를 눌렀으면 motor를 껐다 켠다. motor가 세는 위치(odom)도 시작 위치부터 다시 세게."""
    try:
        if "motor" not in running or not ask("home_wanted"):
            return False
        running["motor"].terminate()
        running["motor"].wait()
        end = time.monotonic() + 3
        while busy_ports(cfg, ["motor"]) and time.monotonic() < end:        # 완전히 꺼질 때까지
            time.sleep(0.05)
        ask("home_ready")
    except OSError:     # 시뮬레이터가 꺼지는 중
        return False
    running["motor"] = start(args, log=log)
    return True


def main():
    ap = argparse.ArgumentParser(description="한 번에 실행")
    ap.add_argument("--pi", action="store_true", help="로봇 프로그램들을 Pi 5 성능으로 실행")
    ap.add_argument("--feature", metavar="이름", help="기능 하나만 실행 (config.yaml의 FEATURES: RUN에 있는 이름)")
    ap.add_argument("--ask", action="store_true", help="--code 파일의 옵션을 물어보기")
    ap.add_argument("--code", nargs=argparse.REMAINDER, metavar=("파일", "옵션"),
                    help="가상 부품과 함께 실행할 파이썬 파일. 뒤에 적은 것은 모두 그 파일의 옵션이 된다")
    args = ap.parse_args()
    if args.code == []:
        ap.error("--code 뒤에 파이썬 파일을 적으세요")
    if args.pi and sys.platform != "win32":
        sys.exit("Pi 5 성능으로 실행하기는 윈도우에서만 됩니다.")
    options = args.code[1:] if args.code else []
    args.code = Path(args.code[0]) if args.code else None
    cfg = load_config()
    feature = None
    if args.feature:
        if args.code or args.pi:
            ap.error("--feature는 --code, --pi와 함께 쓸 수 없습니다")
        feature = cfg["FEATURES"]["RUN"].get(args.feature)
        if feature is None:
            ap.error("--feature에 쓸 수 있는 이름: " + ", ".join(cfg["FEATURES"]["RUN"]))
        if "CODE" in feature:
            args.code, options = ROOT / feature["CODE"], feature.get("OPTIONS", [])
        print(f"{feature['TITLE']}\n{feature['HELP']}\n시뮬레이터 창을 닫으면 모두 끝납니다.\n", flush=True)
    outside = find_programs(cfg["PI"]["OUTSIDE"])[0] if args.pi else {}     # Pi 성능 제한 없이 켤 것
    if feature:
        ready, _ = find_programs(feature.get("PROGRAMS", []))
    else:
        ready, _ = mode_programs(cfg, cfg["PI" if args.pi else "LAUNCH"]["PROGRAMS"])
    programs, role = {**outside, **ready}, None
    programs = seeing_programs(programs, cfg["SIM"]["VIEW"])
    if cfg["SIM"]["VIEW"] != "3d":
        outside = {}
    if args.code:
        args.code = args.code.resolve()
        if not args.code.is_file() or args.code.suffix != ".py":
            sys.exit(f"파이썬 파일이 아닙니다: {args.code}")
        if args.ask and not options:
            options = ask_options(args.code)
        role = role_of(args.code, cfg)
        if role == "parts":         # 부품을 직접 다루는 코드와 motor, alarm이 다투지 않게
            programs = {}
        else:
            programs = seeing_programs(programs, cfg["SIM"]["VIEW"], role, opens_camera(args.code))
        programs.pop(role, None)
    real = [*programs, *([role] if role and role != "parts" else [])]

    # behavior_manager가 cmd를 보내면 키보드 조작은 끈다 (같은 포트)
    auto = "behavior_manager" in real
    flat = cfg["SIM"]["VIEW"] == "2d" and not auto
    needed = {*PROGRAMS, *(p for p in real if p in cfg["PORTS"])}
    if "alarm" in real:
        needed.add("vehicle_risk")
    if flat:
        needed.add("behavior_manager")
    busy = busy_ports(cfg, sorted(needed, key=cfg["PORTS"].get))
    if busy:
        sys.exit("이미 실행 중인 프로그램이 있습니다: " + ", ".join(busy)
                 + "\n열려 있는 시뮬레이터나 키보드 창을 닫고 다시 실행하세요.")
    time.sleep(0.3)     # 확인하느라 잠깐 연 포트가 완전히 닫힐 시간
    logs, pos = ROOT / cfg["LOGGER"]["DIR"], cfg["LAUNCH"]
    logs.mkdir(exist_ok=True)
    windows, others, running, code = [], [], {}, None
    problems = []
    try:
        sim_args = ["-m", "sim", "--real", ",".join(real)] if real else ["-m", "sim"]
        if role == "parts":
            sim_args.append("--parts-drive")
        if feature:
            sim_args += ["--feature", args.feature]
        windows.append(start([*sim_args, *(["--no-keyboard"] if auto else [])], pos["SIM_POS"],
                             **({"MOTOR_RESTARTS": "1"} if "motor" in programs and not args.pi else {})))
        if (real or role == "parts") and not wait_for_sim(windows[0]):
            sys.exit("시뮬레이터가 켜지지 않았습니다. 위의 메시지를 확인하세요.")
        if flat:
            time.sleep(1.5)     # 키보드 창이 나중에 떠서 바로 입력을 받게
            windows.append(start(["tools/keyboard_cmd.py"], pos["KEYBOARD_POS"]))
        if args.pi:
            others.append(start(["tools/pi_run.py"]))
        for name, a in (outside if args.pi else programs).items():
            running[name] = start(a, log=logs / f"run_{name}.txt")
        if args.code:
            what = {"parts": "부품을 직접 다루는 코드", None: "일반 코드"}.get(role, f"{role} 프로그램")
            print(f"실행: {' '.join([args.code.name, *options])} ({what})\n" + "-" * 50, flush=True)
            code = start(["-u", "-m", "sim.run_code", *(["-m"] if feature and feature.get("MODULE") else []), str(args.code), *options],
                         START_KEY=feature.get("START_KEY", "") if feature else "",
                         PYTHONDONTWRITEBYTECODE="1")       # 팀원 폴더에 __pycache__를 만들지 않게
        elif not args.pi:
            others.append(start(["tools/monitor.py"]))
        while all(p.poll() is None for p in windows):
            time.sleep(0.2)
            rehome_motor(cfg, running, programs.get("motor"), logs / "run_motor.txt")
            for name in [n for n, p in running.items() if p.poll() is not None]:
                running.pop(name)
                problems.append(f"{name}이(가) 도중에 꺼졌습니다. 자세히: {logs.name}/run_{name}.txt")
                if args.code:
                    print(problems[-1], flush=True)
            if code and code.poll() is not None:
                print("-" * 50 + f"\n코드가 {'끝났습니다' if code.returncode == 0 else '오류로 끝났습니다'}. "
                      "시뮬레이터 창을 닫으면 모두 종료됩니다.", flush=True)
                code = None
    except KeyboardInterrupt:
        pass
    finally:
        failed = any(p.poll() not in (None, 0) for p in windows)
        for p in [*([code] if code else []), *running.values(), *others, *windows]:
            if p.poll() is None:
                p.terminate()
            p.wait()
    if failed:
        problems.append("시뮬레이터가 오류로 끝났습니다. 위의 메시지를 확인하세요.")
    if problems:
        sys.exit("\n".join(problems))


if __name__ == "__main__":
    main()
