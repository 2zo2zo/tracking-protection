"""line_follow: 팀의 차선 결과를 line_state로 바꾸기, 가상 카메라 영상으로 잰 정확도, 실제 ZeroMQ 통신."""
import math
import os
import threading
import time

import cv2
import numpy as np
import pytest

import messages
from bus import Publisher, Subscriber
from config import load_config
from line_follow.core import Chooser, LineFollowCore
from line_follow.node import Finder, run
from sim.core import Sim
from sim.view3d import View3D
from sim.world import World

SHIFT = 20000 + os.getpid() // 4 % 100 * 100        # 켜져 있는 프로그램이나 동시에 도는 다른 시험과 겹치지 않게
GAPS = (0.02, 0.04, 0.08, 0.12, 0.20)               # 로봇의 라인 쪽 끝에서 라인까지 m
ANGLES = (-8, -5, -3, 0, 3, 5, 8)


@pytest.fixture
def cfg():
    return load_config()


def robot_y(cfg, gap, a, work_lane):
    """라인까지 gap, 각도 a인 로봇 중심의 트랙 y. 1차로가 +."""
    return (gap + cfg["ROBOT_WIDTH"] / 2 * math.cos(a)) * (1 if work_lane == 1 else -1)


def offset_of(cfg, gap, a, work_lane):
    """그때의 line_state offset. 로봇 왼쪽 끝에서 라인까지라 1차로에서는 음수다."""
    return -robot_y(cfg, gap, a, work_lane) - cfg["ROBOT_WIDTH"] / 2 * math.cos(a)


class Eye:
    """3D 화면이 그린 카메라 영상을 받아 두는 가짜 보드."""

    def __init__(self, cfg):
        self.leds, self.frames = [(0, 0, 0)] * cfg["BOARD"]["LED_COUNT"], {}

    def want_frame(self, name):
        return True

    def put_frame(self, name, image):
        self.frames[name] = image.copy()

    def __getattr__(self, name):
        return None


@pytest.fixture(scope="module")
def shoot():
    """로봇을 놓고 찍은 {카메라: 영상}을 주는 함수. shoot(라인까지 거리, 각도, 트랙에서의 x, 작업 차로)"""
    cfg = load_config()
    cfg["PORTS"] = {k: v + SHIFT for k, v in cfg["PORTS"].items()}
    sim = Sim(cfg)
    sim.board = Eye(cfg)
    view, w = View3D(sim, offscreen=True), sim.world
    for o in w.workers:
        o.x -= 5

    def take(gap, deg, x=cfg["START_X"], work_lane=2):
        w.x, w.yaw = x, math.radians(deg)
        w.y = robot_y(cfg, gap, w.yaw, work_lane)
        for _ in range(3):
            view.draw()
        return dict(sim.board.frames)
    yield take
    view.close()
    sim.board = None
    sim.close()


# ---------- 계산 ----------
def seen_by(camera, cfg, gap, deg, lanes=0, lens=(0.0, 0.0), work_lane=2):
    """라인까지 gap, 각도 deg인 로봇의 coordinate.py 결과. lanes = 몇 차로 옆으로 잘못 봤는지."""
    a, side = math.radians(deg), 1 if camera == "front" else -1
    x, y = cfg[camera.upper() + "_CAM_X"] - side * lens[0], side * lens[1]
    left = robot_y(cfg, gap, a, work_lane) + x * math.sin(a) + y * math.cos(a)      # 보정값의 원점의 트랙 y
    lane = cfg["LANE_WIDTH"] + cfg["LINE_WIDTH"]
    middle = (cfg["LINE_WIDTH"] + cfg["LANE_WIDTH"] / 2) * (1 if work_lane == 1 else -1)
    return {"ok": True, "y": side * (left - middle + lanes * lane), "psi_deg": deg}


@pytest.mark.parametrize("camera", ["front", "rear"])
@pytest.mark.parametrize("lanes", [-1, 0, 1])
@pytest.mark.parametrize("deg", [-8, 0, 8])
@pytest.mark.parametrize("gap", [-0.05, 0.02, 0.20, 0.40])
@pytest.mark.parametrize("work_lane", [1, 2])
def test_distance_and_angle(cfg, work_lane, gap, deg, lanes, camera):
    """옆 차로로 잘못 봐도 로봇이 있는 작업 차로로 되돌린다."""
    cfg["WORK_LANE"] = work_lane
    m = LineFollowCore(cfg, virtual=True).line_state(camera, seen_by(camera, cfg, gap, deg, lanes, work_lane=work_lane), 5.0)
    assert messages.validate("line_state", m) == [] and (m["valid"], m["camera"], m["t"]) == (True, camera, 5.0)
    assert m["offset"] == pytest.approx(offset_of(cfg, gap, math.radians(deg), work_lane))
    assert m["angle"] == pytest.approx(math.radians(deg))


def test_wrong_work_lane_is_rejected(cfg):
    cfg["WORK_LANE"] = 3
    with pytest.raises(RuntimeError, match="WORK_LANE"):
        LineFollowCore(cfg)


@pytest.mark.parametrize("camera", ["front", "rear"])
def test_calibration_origin_away_from_lens(cfg, camera):
    cfg["DETECTOR"][camera.upper() + "_CALIB_LENS"] = [-0.13, 0.01]
    m = LineFollowCore(cfg).line_state(camera, seen_by(camera, cfg, 0.04, 5, lens=(-0.13, 0.01)), 1.0)
    assert m["offset"] == pytest.approx(0.04)


@pytest.mark.parametrize("work_lane", [1, 2])
def test_same_meaning_as_simulator(cfg, work_lane):
    """시뮬레이터가 보내는 line_state와 거리, 각도의 뜻이 같다."""
    cfg["WORK_LANE"], w = work_lane, World(cfg)
    w.x, w.y, w.yaw = cfg["START_X"], 0.15 if work_lane == 1 else -0.15, math.radians(5)
    want = w.line_state("forward", 1.0)
    gap = 0.15 - cfg["ROBOT_WIDTH"] / 2 * math.cos(w.yaw)
    assert want["valid"]
    for camera in ("front", "rear"):
        got = LineFollowCore(cfg, virtual=True).line_state(camera, seen_by(camera, cfg, gap, 5, work_lane=work_lane), 1.0)
        assert got["offset"] == pytest.approx(want["offset"]) and got["angle"] == pytest.approx(want["angle"])


def test_line_not_found(cfg):
    m = LineFollowCore(cfg).line_state("front", {"ok": False, "y": None, "psi_deg": None}, 1.0)
    assert messages.validate("line_state", m) == []
    assert (m["valid"], m["offset"], m["angle"]) == (False, None, None)


def test_rear_is_used_only_when_front_fails():
    def msg(camera, valid, t):
        return messages.make_line_state(valid, camera, 0.1 if valid else None, 0.0 if valid else None, t)
    c = Chooser(0.5)
    assert c.needs("rear", 0.0) and c.use(msg("front", False, 0.0))     # 아무도 못 찾으면 그대로 알린다
    assert c.use(msg("rear", True, 0.1))
    assert not c.use(msg("front", False, 0.2))                          # 후방이 찾고 있다
    assert c.use(msg("front", True, 0.3)) and not c.needs("rear", 0.4)  # 전방이 먼저
    assert c.needs("front", 0.4) and c.needs("rear", 0.9)               # 전방이 끊기면 다시 후방
    assert not c.use(msg("rear", False, 0.7)) and c.use(msg("rear", False, 1.0))


# ---------- 가상 영상 ----------
@pytest.mark.parametrize("x", [0.45, 0.8, 1.0, 1.125, 1.5])
@pytest.mark.parametrize("work_lane", [1, 2])
def test_line_is_found_everywhere_in_work_zone(cfg, shoot, work_lane, x):
    """작업 구간의 다섯 곳에서 전방이나 후방 카메라로 찾고, 찾은 값은 모두 2 cm, 2도 안에 있다.

    두 카메라에 남은 라인이 모두 짧은 x = 0.78~0.80, 라인까지 0.19~0.20 m 근처에는 못 찾는 좁은 구간이 있다.
    """
    cfg["WORK_LANE"] = work_lane
    core, missed, wrong = LineFollowCore(cfg, virtual=True), [], []
    for gap in GAPS:
        for deg in ANGLES:
            images, found = shoot(gap, deg, x, work_lane), False
            offset = offset_of(cfg, gap, math.radians(deg), work_lane)
            for camera, image in images.items():
                finder = Finder(cfg, camera, virtual=True)
                for i in range(2):
                    m = core.line_state(camera, finder.find(image, 100 + i / 15), 100 + i / 15)
                    found |= m["valid"]
                    if m["valid"] and (abs(m["offset"] - offset) > 0.02 or abs(math.degrees(m["angle"]) - deg) > 2):
                        wrong.append((camera, gap, deg, m["offset"] - offset, math.degrees(m["angle"])))
            if not found:
                missed.append((gap, deg))
    assert wrong == [] and missed == []


def test_real_calibration_loads(cfg):
    for camera, size in (("front", (640, 480)), ("rear", (1280, 720))):
        f = Finder(cfg, camera, virtual=False)
        assert f.processor.img_size == size and not f.find(np.full((480, 640, 3), 90, np.uint8), 1.0)["ok"]
    cfg["DETECTOR"]["REAR_CALIB"] = "detector/없음.npz"
    with pytest.raises(RuntimeError, match="REAR_CALIB"):
        Finder(cfg, "rear", virtual=False)


def test_rear_image_matches_calibration(cfg):
    """camera가 줄이고 위를 검게 채운 후방 영상에서 검은 부분을 떼고 넘긴다."""
    f, got = Finder(cfg, "rear", virtual=False), []
    f.processor.process = lambda image, *_: got.append(image.shape) or type("R", (), {"robot": {"ok": False}})
    f.find(np.zeros((480, 640, 3), np.uint8), 1.0)
    f.find(np.zeros((720, 1280, 3), np.uint8), 1.0)
    assert got == [(360, 640, 3), (720, 1280, 3)]


# ---------- 통신 ----------
def test_photos_to_line_state(cfg, shoot):
    """영상을 보내면 같은 촬영 시각의 line_state가 나온다. 깨진 영상에는 멈추지 않고, 라인이 없으면 valid가 false다."""
    cfg["PORTS"] = {k: v + SHIFT + 1000 for k, v in cfg["PORTS"].items()}
    near, start = shoot(0.04, 3, 0.8), shoot(0.04, 3)
    blank = dict.fromkeys(near, np.full((480, 640, 3), 90, np.uint8))
    stop, pub, sub = threading.Event(), Publisher(cfg, "camera"), Subscriber(cfg, ("line_state",))
    node = threading.Thread(target=run, args=(cfg, lambda: not stop.is_set(), True))

    def play(images, seconds):
        """영상을 보내고 받은 line_state. 앞의 0.8초는 이전 영상의 결과가 남아 있어 버린다."""
        jpegs = {c: i if isinstance(i, bytes) else cv2.imencode(".jpg", i)[1].tobytes() for c, i in images.items()}
        times, got, begin = set(), [], time.time()
        while time.time() < begin + seconds:
            for camera, jpeg in jpegs.items():
                times.add(t := time.time())
                pub.send_frame("frame_" + camera, messages.make_frame_header(t), jpeg)
            got += [m for _, m in sub.poll(0.07)]
        got = [m for m in got if m["t"] > begin + 0.8]
        assert all(messages.validate("line_state", m) == [] and m["t"] in times for m in got)
        return got
    node.start()
    try:
        end = time.time() + 15
        while not (got := play(near, 1.5)) and time.time() < end:       # 프로그램이 켜지기를 기다린다
            pass
        for images, camera in ((near, "front"), (start, "rear")):
            got = play(images, 2)
            assert len(got) >= 5 and {(m["valid"], m["camera"]) for m in got} == {(True, camera)}
            assert got[-1]["offset"] == pytest.approx(0.04, abs=0.02)
        assert play({"front": b"broken", "rear": b"broken"}, 1.2) == [] and node.is_alive()
        got = play(blank, 1.5)
        assert got and not any(m["valid"] for m in got)
    finally:
        stop.set()
        node.join(5)
        pub.close()
        sub.close()
    assert not node.is_alive()
