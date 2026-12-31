"""가상 부품: 모터, 앞 초음파, LED 바, 부저, GPIO의 우측 초음파, 카메라 2대.

로봇 코드가 부르는 sim/parts/의 Raspbot_Lib, gpiozero, cv2, picamera2가 여기로 연결된다.
포트 5560은 이 연결에만 쓰며 설계서의 채널과는 관계없다.
"""
import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import zmq

from config import blank_rows, load_config

ROOT = Path(__file__).resolve().parent.parent
PARTS = ROOT / "sim" / "parts"
LF, LB, RF, RB = range(4)       # 모터 번호: 왼쪽 앞, 왼쪽 뒤, 오른쪽 앞, 오른쪽 뒤


def parts_env(env=None):
    """이 환경 변수로 실행한 파이썬은 실물 라이브러리 대신 가상 부품을 쓴다."""
    env = dict(os.environ if env is None else env)
    env["VIRTUAL_CAMERA"] = "1"     # detector가 실물 카메라의 보정값을 쓰지 않게
    env["PYTHONPATH"] = os.pathsep.join([str(PARTS), str(ROOT), *filter(None, [env.get("PYTHONPATH")])])
    return env


READY_STEPS = 5


class Board:
    """시뮬레이터 쪽. 요청에는 화면 주기와 상관없이 바로 답한다."""

    def __init__(self, cfg):
        self.cfg, self.p = cfg, cfg["SIM"]["PARTS"]
        self.pwm = [0, 0, 0, 0]                                 # -255~255
        self.spun = 0.0         # 멈춰 있다가 옆으로 돌기 시작한 뒤 지난 시간 (s)
        self.leds = [(0, 0, 0)] * cfg["BOARD"]["LED_COUNT"]
        self.beep = self.front_on = False
        self.servos = deque()   # 아직 반영하지 않은 (서보 번호, 각도)
        self.steps = 0          # 시뮬레이터가 지금까지 돈 주기 수
        self.yolo = None        # 화면에서 고른 YOLO 모델의 이름 (sim/models.py)
        self.home = None        # 로봇 위치 초기화: "wanted" = 버튼을 눌렀다, "ready" = motor를 껐으니 옮겨도 된다
        self.ranges = {"front": None, "right": None}            # m. 시뮬레이터가 매 주기 채운다
        self.frames = {}        # 카메라: (번호, 높이, 폭, BGR 바이트). 3D 화면이 채운다
        self.wanted = dict.fromkeys(("front", "rear"), -math.inf)     # 영상을 마지막으로 달라고 한 시각
        self.sock = zmq.Context.instance().socket(zmq.REP)
        self.sock.setsockopt(zmq.LINGER, 0)
        try:
            self.sock.bind(f"tcp://{cfg['HOST']}:{self.p['PORT']}")
        except zmq.ZMQError as e:
            self.sock.close()
            raise RuntimeError(f"가상 부품 포트 {self.p['PORT']}를 열 수 없습니다. "
                               f"시뮬레이터가 이미 켜져 있는지 확인하세요. ({e})") from e
        self.stopped = threading.Event()
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        while not self.stopped.is_set():
            if self.sock.poll(50):
                blob = b""
                try:
                    ask = json.loads(self.sock.recv())
                    if ask["op"] == "frame":
                        head, blob = self.frame(ask["name"], ask["after"])
                        answer = {"ok": head}
                    else:
                        answer = {"ok": self.handle(**ask)}
                except (TypeError, ValueError, KeyError, IndexError) as e:
                    answer = {"error": f"{type(e).__name__}: {e}"}
                self.sock.send_multipart([json.dumps(answer).encode(), blob])
        self.sock.close()

    def frame(self, name, after):
        """after번보다 새 영상이 있으면 ([번호, 높이, 폭], 바이트)."""
        self.wanted[name] = time.monotonic()
        n, h, w, data = self.frames.get(name, (0, 0, 0, b""))
        return ([n, h, w], data) if n > after else (None, b"")

    def want_frame(self, name):
        """이 카메라의 영상을 누가 쓰고 있는가."""
        return time.monotonic() - self.wanted[name] < 1.0

    def put_frame(self, name, image):
        n = self.frames.get(name, (0,))[0]
        self.frames[name] = n + 1, *image.shape[:2], image.tobytes()

    def handle(self, op, **a):
        if op == "motor":
            if a["id"] not in range(4):
                raise ValueError(f"모터 번호는 0~3입니다: {a['id']}")
            self.pwm[a["id"]] = max(-255, min(255, int(a["speed"])))
        elif op == "led":
            rgb = tuple(max(0, min(255, int(v))) for v in a["rgb"])
            if a["n"] is None:
                self.leds = [rgb] * len(self.leds)
            elif 1 <= a["n"] <= len(self.leds):
                self.leds[a["n"] - 1] = rgb
        elif op == "beep":
            self.beep = bool(a["on"])
        elif op == "servo":
            self.servos.append((int(a["id"]), max(0, min(180, int(a["angle"])))))
        elif op == "front_us":
            self.front_on = bool(a["on"])
        elif op == "read":
            return self.read(a["reg"], a["n"])
        elif op == "right":
            return self.ranges["right"]
        elif op == "status":
            return {"pwm": self.pwm, "leds": self.leds, "beep": self.beep}
        elif op == "hello":     # 3D 화면을 만드는 몇 초 동안은 로봇이 움직이지 않으므로 아직 준비 전이다
            return self.steps >= READY_STEPS
        elif op == "yolo":
            return self.yolo
        elif op == "home_wanted":
            return self.home == "wanted"
        elif op == "home_ready":
            self.pwm = [0, 0, 0, 0]     # 꺼진 motor의 마지막 명령으로 계속 가지 않게
            self.home = "ready"
        else:
            raise ValueError(f"모르는 요청: {op}")
        return True

    def read(self, reg, n):
        """확장 보드의 레지스터 n개."""
        front = self.ranges["front"]
        mm = round(front * 1000) if self.front_on and front is not None else 0
        values = {0x1A: mm & 0xFF, 0x1B: mm >> 8,   # 앞 초음파 (mm)
                  0x0A: 0x0F,                       # 바닥 라인 센서: 검은 선 없음
                  0x0C: 0xFF, 0x0D: 1}              # 리모컨, 버튼: 눌리지 않음
        if reg not in values:
            raise ValueError(f"가상 부품에 없는 레지스터: {reg:#04x}")
        return [values.get(reg + i, 0) for i in range(n)]

    def measured_velocity(self, dt=None):
        """팀 실측표(MOTOR_TABLE)로 구한 로봇의 (vx, vy, wz). dt를 주면 옆으로 출발할 때 헛도는 시간을 뺀다."""
        w = self.pwm
        ahead, side = (w[LF] + w[LB] + w[RF] + w[RB]) / 4, (-w[LF] + w[LB] + w[RF] - w[RB]) / 4
        vx, vy = self._speed("AHEAD", ahead), self._speed("SIDE", side)
        if ahead and side:      # 대각선이면 두 표의 값보다 느리다. 정확히 45도일 때 어림값과 같아지게 줄인다
            value, *want = self.p["MOTOR_DIAGONAL"]
            slant = min(abs(ahead), abs(side)) / max(abs(ahead), abs(side))
            vx *= 1 - slant * (1 - want[0] / self._speed("AHEAD", value / 2))
            vy *= 1 - slant * (1 - want[1] / self._speed("SIDE", value / 2))
        if dt:
            vy *= self._side_moving(side, dt)
        return vx, vy, self._speed("TURN", (-w[LF] - w[LB] + w[RF] + w[RB]) / 4)

    def _speed(self, name, value):
        u, rows = abs(value), self.p["MOTOR_TABLE"][name]
        low, high = next(((a, b) for a, b in zip(rows, rows[1:]) if u <= b[0]), rows[-2:])
        return math.copysign(low[1] + (u - low[0]) * (high[1] - low[1]) / (high[0] - low[0]), value)

    def _side_moving(self, side, dt):
        """이번 dt 가운데 실제로 옆으로 간 비율. 이미 굴러가던 중이면 헛돌지 않는다."""
        delay = self.p["MOTOR_SIDE_DELAY"]
        if not any(self.pwm):
            self.spun = 0.0
        elif not side:
            self.spun = delay
        else:
            start, self.spun = self.spun, self.spun + dt
            return max(0.0, self.spun - max(delay, start)) / dt
        return 0.0

    def velocity(self):
        """바퀴 4개의 속도로 정해지는 로봇의 (vx, vy, wz). motor 프로그램이 돌릴 때 쓴다."""
        dead, top = self.p["MOTOR_DEAD"], self.p["MOTOR_MAX_SPEED"]
        w = [0.0 if abs(v) <= dead else (1 if v > 0 else -1) * (abs(v) - dead) / (255 - dead) * top
             for v in self.pwm]
        arm = (self.cfg["WHEELBASE"] + self.cfg["WHEEL_TRACK"]) / 2
        return ((w[LF] + w[LB] + w[RF] + w[RB]) / 4,
                (-w[LF] + w[LB] + w[RF] - w[RB]) / 4,
                (-w[LF] - w[LB] + w[RF] + w[RB]) / (4 * arm))

    def close(self):
        self.stopped.set()
        self.thread.join()


# ---- 로봇 코드 쪽 (sim/parts/가 부른다) ----
_local = threading.local()
_address = None


def connect_to(cfg):
    """가상 부품이 연결할 곳. 부르지 않으면 config.yaml을 따른다."""
    global _address
    _address = f"tcp://{cfg['HOST']}:{cfg['SIM']['PARTS']['PORT']}"


def ask(op, **a):
    """가상 보드에 요청하고 답을 받는다. 답이 없으면 실물의 I2C 오류처럼 OSError."""
    return _request(op, **a)[0]


class Camera:
    """가상 카메라 하나에서 새 영상을 받는다. 위쪽의 검은 줄은 camera가 붙이는 것이라 떼고 준다."""

    def __init__(self, name):
        self.name, self.last = name, 0
        self.blank = blank_rows(load_config()["CAMERA"], name)

    def read(self, timeout):
        """아직 받지 않은 가장 새 영상 (BGR 배열). 시간 안에 없으면 None."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                head, data = _request("frame", name=self.name, after=self.last)
            except OSError:
                return None
            if head:
                self.last, h, w = head
                return np.frombuffer(data, np.uint8).reshape(h, w, 3)[self.blank:]
            time.sleep(0.004)
        self.last = 0       # 시뮬레이터가 다시 켜져 번호가 처음부터 시작했을 수 있다
        return None


def fit(frame, size):
    """실물 카메라처럼 비율이 다르면 가운데만 남기고 (폭, 높이) = size로 바꾼다."""
    import cv2
    (h, w), (tw, th) = frame.shape[:2], size
    cw, ch = min(w, round(h * tw / th)), min(h, round(w * th / tw))
    x, y = (w - cw) // 2, (h - ch) // 2
    frame = frame[y:y + ch, x:x + cw]
    # 키울 때는 점을 그대로 늘린다. 코드가 다시 줄였을 때 흐려지지 않게
    return cv2.resize(frame, (tw, th), interpolation=cv2.INTER_NEAREST if tw > cw else cv2.INTER_AREA)


def _request(op, **a):
    if _address is None:
        connect_to(load_config())
    if getattr(_local, "address", None) != _address:
        s = zmq.Context.instance().socket(zmq.REQ)
        for option, value in ((zmq.LINGER, 0), (zmq.RCVTIMEO, 500), (zmq.SNDTIMEO, 500),
                              (zmq.REQ_RELAXED, 1), (zmq.REQ_CORRELATE, 1)):
            s.setsockopt(option, value)
        s.connect(_address)
        _local.sock, _local.address = s, _address
    try:
        _local.sock.send_string(json.dumps({"op": op, **a}))
        head, blob = _local.sock.recv_multipart()
        answer = json.loads(head)
    except zmq.Again:
        _local.sock.close()         # 새로 연결한다. 밀린 명령이 나중에 전달되지 않게 버린다
        _local.address = None
        raise OSError("가상 부품이 답하지 않습니다. 시뮬레이터가 켜져 있는지 확인하세요.") from None
    if "error" in answer:
        raise ValueError(answer["error"])
    return answer["ok"], blob
