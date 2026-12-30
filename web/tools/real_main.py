"""실제 main/main.py --web을 가짜 모터 보드와 가짜 카메라로 켠다. check_main.py가 켠다.

바꾸는 것은 하드웨어(보드, 카메라, AI 칩)와 모드 2의 주행 판단("모터값 20으로 전진"으로 고정)뿐이다.
main.py, button.py, 모드 전환, 웹 요청 처리, 영상 보내기, 정리는 모두 실제 코드다. 모니터가 없는 것처럼 켠다.
입력으로 STOP|MANUAL|AUTO(로봇 화면의 버튼), front off|on, rear off|on(카메라 고장), tracker off(worker_tracker 끄기), quit을 받는다. 결과는 @로 시작하는 줄에 JSON으로 적는다.
"""
import json
import os
import runpy
import subprocess
import sys
import threading
import time
import types
from pathlib import Path

root, pub, sub, video = Path(sys.argv[1]).resolve(), *sys.argv[2:5]
sys.path[:0] = [str(Path(__file__).resolve().parents[2]), str(root / "main"), str(root)]
for stream in (sys.stdout, sys.stdin, sys.stderr):
    stream.reconfigure(encoding="utf-8", errors="replace")


def tell(**data):
    print("@" + json.dumps(dict(t=time.monotonic(), **data)), flush=True)


class Board:
    """가짜 확장 보드."""
    def __init__(self):
        self.motor = [0] * 4

    def Ctrl_Muto(self, number, speed):
        before = any(self.motor)
        self.motor[number] = speed
        if any(self.motor) != before:
            tell(moving=any(self.motor))

    def __getattr__(self, name):
        if name.startswith("Ctrl_"):
            return lambda *a: None
        raise AttributeError(name)


class DistanceSensor:
    distance = 4.0

    def __init__(self, *a, **k):
        pass

    def close(self):
        pass


sys.modules["Raspbot_Lib"] = types.SimpleNamespace(Raspbot=Board)
sys.modules["gpiozero"] = types.SimpleNamespace(DistanceSensor=DistanceSensor)
sys.modules["sim.board"] = types.ModuleType("sim.board")       # main.py가 I2C 서보 대신 보드 함수를 쓰게

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from web.tools import fake_main, separate  # noqa: E402

separate.use_ports(pub, sub)
import button  # noqa: E402
import control  # noqa: E402
import programs  # noqa: E402

control.VIDEO_ADDR = f"tcp://127.0.0.1:{video}"
if pub != "5570":       # 다른 포트로 시험할 때: 보조 프로그램은 원래 포트로 연결되므로 켜지 않는다
    programs.start = lambda **k: None
broken, count, commands = set(), {"front": 0, "rear": 0}, []


def camera(name):
    def shoot():
        time.sleep(0.05)
        if name in broken:
            return None
        return fake_main.picture(name, time.monotonic() // 2 * 2)       # 2초마다 움직여, 그 사이에는 박스와 영상을 정확히 비교할 수 있다
    return lambda: (shoot, lambda: None)


def detect(frame):
    """AI 칩 대신 색으로 찾는다: 노란 사람, 파란 차."""
    found = []
    for label, low, high in (("person", (30, 170, 220), (90, 230, 255)), ("car", (170, 50, 0), (230, 110, 60))):
        ys, xs = np.nonzero(cv2.inRange(frame, low, high))
        if len(xs) > 500:
            found.append((label, 0.9, (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max()))))
    time.sleep(0.03)
    return found


def cone(mode):
    """새 main처럼 모드 2에서만 라바콘을 찾은 것으로 한다. 토픽으로 나오면 안 된다."""
    return [("cone", 0.8, (20, 20, 40, 50))] if mode == "AUTO" else []


encode = cv2.imencode


def counted(ext, image, *a):
    count["front" if image.shape[0] == 480 else "rear"] += 1
    return encode(ext, image, *a)


cv2.imencode = counted
control.open_front, control.open_rear = camera("front"), camera("rear")
by_method = hasattr(control.Control, "load_yolo")       # 새 main은 Control.load_yolo, 예전 main은 load_person으로 AI 칩을 켠다
if by_method:
    control.Control.load_yolo = lambda self: (lambda frame: detect(frame) + cone(self.mode), lambda: None)
else:
    control.load_person = lambda: (detect, lambda: None)
if os.name == "nt":     # button.py는 윈도우면 창을 연다. 로봇처럼 모니터가 없는 것으로 보이게
    button.os = types.SimpleNamespace(name="posix", environ={})
os.environ.pop("DISPLAY", None)
os.environ.pop("WAYLAND_DISPLAY", None)

first, real_step = control.Control.__init__, control.Control.step
seen = dict(mode=None, count=0.0)


def start(self, bot):
    first(self, bot)
    self.auto.step = lambda *a: [20] * 4
    tell(on=True, loader="Control.load_yolo" if by_method else "load_person")


def step(self):
    real_step(self)
    if self.mode != seen["mode"]:
        seen["mode"] = self.mode
        tell(mode=self.mode, web_on=self.web_on)
    if commands:
        word, _, value = commands.pop(0).partition(" ")
        if word == "quit":
            raise KeyboardInterrupt     # 터미널의 Ctrl+C와 같다
        if word == "tracker":
            programs._running[programs.MODULES.index("worker_tracker")].kill()
        elif value:
            (broken.add if value == "off" else broken.discard)(word)
        else:
            self.set_mode(word)         # 로봇 화면의 버튼과 같은 함수
    if time.monotonic() - seen["count"] > 0.5:
        seen["count"] = time.monotonic()
        tell(encoded=dict(count), hz=[len([t for t in c.times if time.monotonic() - t < 1]) for c in self.cams.values()])


control.Control.__init__, control.Control.step = start, step
threading.Thread(target=lambda: [commands.append(line.strip()) for line in sys.stdin], daemon=True).start()
sys.argv = [str(root / "main" / "main.py"), *sys.argv[5:]]
helpers = []
if pub == "5570":
    begin = programs.start

    def begin_and_keep(**k):
        # 이 파일이 명령을 받는 입력을 물려주면 윈도우에서 보조 프로그램이 켜지다 멈춘다
        programs.subprocess = types.SimpleNamespace(TimeoutExpired=subprocess.TimeoutExpired, Popen=lambda *a, **o: subprocess.Popen(*a, stdin=subprocess.DEVNULL, **o))
        begin(**k)
        helpers.extend(programs._running)

    programs.start = begin_and_keep
runpy.run_path(sys.argv[0], run_name="__main__")
tell(helpers=[p.poll() for p in helpers])
