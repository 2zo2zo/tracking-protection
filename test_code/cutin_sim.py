# 끼어들기(cutin.py)를 simulation 폴더의 3D 시뮬레이터에서 실행
#
# 실행: 이 파일을 열고 F5 → 시뮬레이터 창과 카메라 화면이 뜸 (처음 한 번은 simulation/설치.bat 먼저)
#   작업자를 마우스로 끌어 왼쪽(가운데) 빨간 라인 20cm 안에 놓으면 로봇이 끼어듦. 스페이스바 = 작업자 움직임 켜기/끄기
#   끝내기: 시뮬레이터 창 닫기
#
# 판단·주행은 cutin.py, 좌표는 coordinate.py, 실행 순서는 cutin_test.py 그대로.
# YOLO·카메라 보정값·초음파·LED·모터는 시뮬레이터가 알아서 가상 부품으로 바꿔 줌. 모터 속도는 manual/cutin/config.py의 실측값(LOW_PWM → NORMAL_SPEED, FAST_PWM → FAST_SPEED)에 맞춤
import importlib.util
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SIM = ROOT / "simulation"
START_X, START_GAP = 0.20, 0.30     # 로봇 출발 위치: 판 앞쪽 끝에서, 왼쪽 라인에서 [m]. (판이 2.7 m라 뒤쪽에서 출발하면 라인이 곧 끝남)


def window():
    """시뮬레이터 창 (출발 위치와 모터 속도만 바꿔서 켬. simulation 폴더의 설정 파일은 그대로)."""
    sys.path.insert(0, str(SIM))
    import config
    sys.path.append(str(ROOT))                            # 맨 뒤에: 시뮬레이터의 모듈이 먼저 쓰이게
    from manual.cutin.config import FAST_PWM, FAST_SPEED, LOW_PWM, NORMAL_SPEED
    cfg = config.load_config()
    cfg["SIM"]["PARTS"].update(MOTOR_MAX_SPEED=NORMAL_SPEED * 255 / LOW_PWM, MOTOR_DEAD=0)      # 모터값 LOW_PWM일 때 NORMAL_SPEED로 감
    cfg["START_X"], cfg["LINE_MARGIN"] = START_X, START_GAP - cfg["ROBOT_WIDTH"] / 2
    config.load_config = lambda *_: cfg
    from sim.board import Board
    handle, slope = Board.handle, (FAST_SPEED - NORMAL_SPEED) / max(1, FAST_PWM - LOW_PWM) * LOW_PWM / NORMAL_SPEED

    def real_motor(board, op, **a):                       # 실제 모터는 LOW_PWM보다 크면 속도가 덜 늘어남
        if op == "motor" and abs(a["speed"]) > LOW_PWM:
            v = LOW_PWM + (abs(a["speed"]) - LOW_PWM) * slope
            a["speed"] = round(v if a["speed"] > 0 else -v)
        return handle(board, op, **a)

    Board.handle = real_motor
    from sim.__main__ import main
    sys.argv = ["sim", "--view", "3d", "--parts-drive", "--no-keyboard"]
    main()


def launch():
    """시뮬레이터 창을 켜고, 그 안에서 이 파일을 다시 실행. 창을 닫으면 모두 끝남."""
    sys.path.insert(0, str(SIM))
    from tools.launch import start, wait_for_sim
    me, code = str(Path(__file__).resolve()), None
    sim = start([me, "--window"])
    try:
        if not wait_for_sim(sim):
            sys.exit("시뮬레이터가 켜지지 않음 (이미 켜진 시뮬레이터 창이 있으면 닫고 다시 실행)")
        code = start(["-u", "-m", "sim.run_code", me, *sys.argv[1:]])
        sim.wait()
    except KeyboardInterrupt:
        pass
    finally:
        for p in (code, sim):
            if p is not None and p.poll() is None:
                p.terminate()
                p.wait()


def connect():
    """cutin_test.py를 가상 카메라에 맞춤."""
    import cutin_test
    sys.path.insert(0, str(ROOT / "coordinate"))
    import coordinate
    coordinate.BEV["y_min"] = 0.15                         # 가상 카메라는 화각이 넓어 더 가까운 바닥도 보임
    read = coordinate.Camera.read

    def patient_read(camera):                             # 화면이 잠깐 늦어도 끝내지 않고 5초까지 기다림
        return next((f for f in (read(camera) for _ in range(5)) if f is not None), None)

    coordinate.Camera.read = patient_read
    cutin_test.aim = lambda bot: None                     # 가상 카메라는 이미 앞을 보고 있음
    return cutin_test


if __name__ == "__main__":
    python = SIM / ".venv" / "Scripts" / "python.exe"
    if "--window" in sys.argv:
        window()
    elif "sim.board" in sys.modules:                      # 시뮬레이터 안에서 실행됨
        sys.exit(connect().main())
    elif importlib.util.find_spec("Raspbot_Lib") is not None:
        sys.exit("로봇에서는 cutin_test.py를 실행하세요 (이 파일은 PC 시뮬레이터용)")
    elif not python.exists():
        sys.exit("시뮬레이터가 설치되지 않음 → simulation 폴더의 설치.bat을 먼저 실행하세요")
    elif Path(sys.prefix).resolve() != python.parent.parent.resolve():      # F5 → 시뮬레이터용 파이썬으로 다시 실행
        sys.exit(subprocess.call([str(python), str(Path(__file__).resolve()), *sys.argv[1:]]))
    else:
        launch()
