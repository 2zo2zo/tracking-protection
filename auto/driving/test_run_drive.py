# 김주형 : run_drive.py 를 가짜 로봇에 이어 화면부터 바퀴까지 통째로 시험 (PC용. 약 45초)
#   판, 테이프, 라바콘을 로봇이 있는 자리에서 본 카메라 화면으로 그려 넣고, 나온 모터값으로 로봇을 움직인다.
#
# 실행:  python3 auto/driving/test_run_drive.py      → 마지막에 OK
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import types

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
BOX = {"front": None, "rear": None}                      # 지금 화면에 보이는 라바콘 네모 (640x640 기준)


class Yolo:                                              # 키트의 hailo_yolo.HailoYolo (라바콘 모델)
    def __init__(self, **_):
        self.close = lambda: None

    def detect(self, square):
        time.sleep(0.03)
        box = BOX["rear" if (square[85] == 114).all() else "front"]
        return [("cone", 0.9, box)] if box else []


sys.modules["hailo_yolo"] = types.SimpleNamespace(HailoYolo=Yolo)
import run_drive  # noqa: E402
import sim_auto  # noqa: E402
import sim_cone  # noqa: E402

control, auto_drive = run_drive.control, sim_auto.auto_drive
LEN, RES = sim_auto.LEN, 0.005


def board():
    """위에서 본 판. 가로 = 앞뒤 x (-1 ~ LEN + 1), 세로 = 옆 y (+1 ~ -1)"""
    top = np.full((int(2 / RES), int((LEN + 2) / RES), 3), 90, np.uint8)
    a, b = int(1 / RES), int((LEN + 1) / RES)
    top[140:260, a:b] = 235
    for y in (0.295, -0.295):
        r = int(round((1 - y) / RES))
        top[r - 1:r + 1, a:b] = (30, 30, 210)
    return top


class World:
    def __init__(self, cones, **kw):
        self.r, self.top, self.lock = sim_auto.Robot(1, cones=cones, pace=1.14, delay=0.0, **kw), board(), threading.Lock()
        self.over, self.turned, self.values = threading.Event(), [], [0] * 4
        self.maps = {name: control.coord.load_calib(control.CALIB[name]) for name in BOX}
        threading.Thread(target=self.move, daemon=True).start()

    def move(self):
        last = time.monotonic()
        while not self.over.is_set():
            time.sleep(0.01)
            now = time.monotonic()
            with self.lock:
                self.r.send(self.values)
                self.r.sleep(now - last)
            last = now

    def Ctrl_Muto(self, m, v):                           # Raspbot_Lib 의 모터 (다른 명령을 부르면 오류 → 서보를 안 움직이는 것도 확인됨)
        with self.lock:
            self.values[m] = v

    def camera(self, name):
        H, size = self.maps[name]

        def shoot():
            time.sleep(0.05)
            with self.lock:
                x, y, psi = self.r.x, self.r.y, self.r.psi
            d = 1 if name == "front" else -1
            back, right = (0.0, 0.0) if d > 0 else (auto_drive.REAR_BACK, auto_drive.REAR_RIGHT)
            fx, fy = d * math.cos(psi), d * math.sin(psi)              # 카메라가 보는 방향
            rx, ry = fy, -fx                                           # 그 오른쪽
            ahead = 0.10 - back                                        # 로봇 가운데에서 보정의 0점까지
            ox, oy = x + ahead * fx - right * rx, y + ahead * fy - right * ry
            # 바닥 (오른쪽, 앞) 그림 1 px = 5 mm, 오른쪽 -1 ~ 1, 앞 0 ~ 3 → 판 그림의 픽셀
            R, F = np.array([[RES, 0, -1], [0, -RES, 3], [0, 0, 1]]), np.array([[rx, fx, ox], [ry, fy, oy], [0, 0, 1]])
            P = np.array([[1 / RES, 0, 1 / RES], [0, -1 / RES, 1 / RES], [0, 0, 1]])
            near = cv2.warpAffine(self.top, (P @ F @ R)[:2], (400, 600), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderValue=(90, 90, 90))
            img = cv2.warpPerspective(near, np.linalg.inv(H) @ R, size, flags=cv2.INTER_AREA, borderValue=(90, 90, 90))
            box = None
            for cx, cy in self.r.cones:
                right_, ahead_ = (cx - ox) * rx + (cy - oy) * ry, (cx - ox) * fx + (cy - oy) * fy - 0.04
                if not 0.12 < ahead_ < 1.6:
                    continue
                (x1, v), (x2, _) = (control.coord.vehicle_to_img(H, right_ + s, ahead_) for s in (-0.04, 0.04))
                top_ = v - 1.5 * (x2 - x1)
                if x2 < 5 or x1 > size[0] - 5 or top_ > size[1] - 20:
                    continue
                c, w = (x1 + x2) / 2, x2 - x1
                cv2.fillPoly(img, [np.int32([(x1, v), (x2, v), (c + 0.1 * w, top_), (c - 0.1 * w, top_)])], (40, 60, 230))
                k, pad = size[0] / 640, 80 if d > 0 else 140
                found = max(0, x1 / k), max(0, top_ / k) + pad, min(640, x2 / k), min(size[1], v) / k + pad
                box = min((b for b in (box, found) if b), key=lambda b: -b[3])
            BOX[name] = box
            return img
        return lambda: (shoot, lambda: None)


def drive(cones, sec, x=0.6, **kw):
    w = World(cones, x=x, **kw)
    control.open_front, control.open_rear = w.camera("front"), w.camera("rear")
    r = run_drive.Runner(w)
    xs, ran = [], []
    step = r.auto.step

    def spy(*a):
        xs.append(w.r.x)
        ran.append((r.auto.tracker.direction, r.auto.tracker.state))
        return step(*a)
    r.auto.step = spy
    try:
        r.start()
        print(" ", r.text())
        r.run(sec)
    finally:
        r.close()
    time.sleep(0.3)
    assert w.values == [0] * 4 and abs(w.r.v[0]) < 0.02, "끝났는데 바퀴가 돎"
    w.over.set()
    turns = [round(xs[i], 2) for i in range(1, len(ran)) if ran[i][0] != ran[i - 1][0]]
    passed = {d for d, s in ran if s == "PASS"}
    print(f"  라바콘과의 틈 {w.r.touch * 100:.1f} cm, 돌아선 곳 {turns}, 지나간 방향 {passed}, 움직인 범위 {min(xs):.2f} ~ {max(xs):.2f}")
    return w, turns, passed


def empty():
    """라바콘 없이 왕복"""
    with tempfile.TemporaryDirectory() as run_drive.LOGS:
        _, turns, _ = drive((), 26)
        assert len(turns) >= 2 and turns[0] > LEN - 0.75 and turns[1] < 0.75, turns


def cone():
    """라바콘을 피하고 복귀하며 왕복"""
    with tempfile.TemporaryDirectory() as run_drive.LOGS:
        w, turns, passed = drive(((1.6, 0.20),), 38)
        assert len(turns) >= 2 and w.r.touch > 0 and passed == {1, -1}, (turns, w.r.touch, passed)
        lines = open(os.path.join(run_drive.LOGS, os.listdir(run_drive.LOGS)[0])).read().splitlines()
        assert len(lines) > 100 and lines[0].startswith("t,state"), lines[:2]


if __name__ == "__main__":
    if len(sys.argv) > 1:
        {"empty": empty, "cone": cone}[sys.argv[1]]()
        sys.exit()
    jobs = [subprocess.Popen([sys.executable, __file__, name]) for name in ("empty", "cone")]      # 동시에
    if any([j.wait() for j in jobs]):
        sys.exit("실패")
    print("OK")
