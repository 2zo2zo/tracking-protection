"""가상 카메라 -> camera -> detector: 화면에 그린 사진 작업자를 YOLO가 찾아 바닥 위치까지 맞히는지."""
import math
import sys
import threading
import time

import numpy as np
import onnxruntime  # noqa: F401  (한 프로세스에서 함께 쓰려면 panda3d보다 먼저 불러야 한다)
import pytest
from panda3d.core import Point2, Point3

import messages
import sim.board
from bus import Subscriber
from config import blank_rows, load_config
from sim.core import Sim
from sim.view3d import View3D

if str(sim.board.PARTS) not in sys.path:
    sys.path.insert(0, str(sim.board.PARTS))        # 로봇 코드처럼 가상 부품을 먼저 찾는다
import cv2  # noqa: E402

from camera.__main__ import run as run_camera  # noqa: E402
from camera.__main__ import upright  # noqa: E402
from detector.__main__ import run as run_detector  # noqa: E402
from detector.__main__ import to_message  # noqa: E402
from detector.ground import Ground, make_ground  # noqa: E402
from detector.yolo import ConeYolo, HailoYolo, OnnxYolo, classes_of, find, limits, load  # noqa: E402
from sim.world import Cone  # noqa: E402


@pytest.fixture(scope="module")
def view():
    cfg = load_config()
    cfg["PORTS"] = {k: v + 7000 for k, v in cfg["PORTS"].items()}
    cfg["SIM"]["PARTS"].update(PORT=12560, BUZZER_SOUND=False)
    cfg["SIM"]["CROWD"]["MOVE"] = False
    cfg["DETECTOR"]["FRONT_CALIB"] = None       # 가상 카메라
    sim.board.connect_to(cfg)
    vars(sim.board._local).clear()
    s = Sim(cfg, ("camera", "detector"))
    v = View3D(s, offscreen=True)
    yield v
    v.close()
    s.close()


@pytest.fixture(autouse=True)
def reset(view):
    w = view.sim.world
    w.x, w.y, w.yaw = view.cfg["START_X"], -0.123, 0.0
    for o, (x, y) in zip(w.workers, view.cfg["SIM"]["WORKERS"]):
        o.x, o.y = x, y


def spin(view, seconds, each=lambda: None):
    end = last = time.perf_counter()
    end += seconds
    while last < end:
        time.sleep(1 / 60)
        now = time.perf_counter()
        view.sim.step(now - last)
        view.draw()
        each()
        last = now


def while_drawing(view, work, seconds=8):
    """화면을 계속 그리는 동안 다른 스레드에서 work를 한다."""
    out = []

    def body():
        try:
            out.append((work(), None))
        except Exception as e:
            out.append((None, e))
    t = threading.Thread(target=body)
    t.start()
    end = time.monotonic() + seconds
    while t.is_alive() and time.monotonic() < end:
        spin(view, 0.05)
    t.join(1)
    assert out, "시간 안에 끝나지 않음"
    if out[0][1]:
        raise out[0][1]
    return out[0][0]


@pytest.mark.parametrize("camera", ["front", "rear"])
@pytest.mark.parametrize("spot", [(0.4, 0.05), (0.6, -0.2), (1.0, 0.15)])
def test_ground_matches_drawn_camera(view, camera, spot):
    """바닥의 한 점이 영상에 찍히는 픽셀을 다시 바닥 좌표로 바꾸면 원래 자리다."""
    view.draw()
    cam_x, side, _ = view.sim.world.cameras[camera]
    x, y = cam_x + side * spot[0], spot[1]
    cam = view.pips[camera].getCamera()
    p = Point2()
    assert cam.node().getLens().project(cam.getRelativePoint(view.robot, Point3(x, y, 0)), p)
    blank = blank_rows(view.cfg["CAMERA"], camera)
    u, v = (p.x + 1) * 320, blank + (1 - p.y) / 2 * (480 - blank)
    assert make_ground(view.cfg, camera, 640, 480, True).locate(u, v) == pytest.approx((x, y), abs=0.002)


def test_above_horizon_has_no_ground(view):
    g = Ground(view.cfg, "front", 640, 480)
    assert g.locate(320, 100) is None
    m = to_message("front", [("person", 0.9, [300, 10, 340, 100]), ("person", 0.9, [300, 10, 340, 400])], g, 1.0)
    assert len(m["objects"]) == 1 and messages.validate("detections", m) == []


def test_virtual_cv2_and_picamera2(view):
    """로봇 코드가 쓰는 방식 그대로 열고, 전방과 후방에 다른 영상이 나온다."""
    def work():
        from picamera2 import Picamera2
        cap = cv2.VideoCapture(0)
        assert cap.isOpened()
        ok, front = cap.read()
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
        small = cap.read()[1]
        cap.release()
        cam = Picamera2()
        cam.configure(cam.create_video_configuration(main={"size": (1280, 720), "format": "RGB888"}))
        cam.start()
        bgr = cam.capture_array()
        cam.configure(cam.create_video_configuration(main={"size": (1280, 720), "format": "BGR888"}))
        rgb = cam.capture_array()
        cam.configure(cam.create_preview_configuration(main={"size": (640, 480), "format": "RGB888"}))
        narrow = cam.capture_array()
        cam.close()
        back = cv2.VideoCapture(2)
        upright_rear = back.read()[1]
        back.release()
        return ok, front, small, bgr, rgb, narrow, upright_rear
    ok, front, small, bgr, rgb, narrow, upright_rear = while_drawing(view, work)
    assert ok and front.shape == (480, 640, 3) and small.shape == (240, 320, 3)
    assert bgr.shape == upright_rear.shape == (720, 1280, 3)
    # 실물처럼 거꾸로 달려 있고, 4:3으로 받으면 양옆이 잘린다
    assert np.abs(cv2.rotate(bgr, cv2.ROTATE_180).astype(int) - upright_rear).mean() < 1
    assert np.abs(bgr.astype(int) - upright_rear).mean() > 3
    assert np.abs(cv2.resize(bgr[:, 160:1120], (640, 480)).astype(int) - narrow).mean() < 4
    sent = upright(bgr, view.cfg["CAMERA"])     # camera가 보내는 모양: 위쪽 120줄만 검다
    assert not sent[:120].any() and sent[124:].any(axis=2).all()
    assert np.abs(bgr[:, :, ::-1].astype(int) - rgb).mean() < 1
    b, g, r = front[5, 5]
    assert b > r                    # 하늘은 파란색: 색 순서가 B, G, R
    assert (front[300:, :, 2].astype(int) - front[300:, :, 0] > 100).any()      # 빨간 라인
    assert not (front[:120, :300, 2].astype(int) - front[:120, :300, 0] > 100).any()     # 위아래가 뒤집히지 않았다


def test_video_file_still_opens(tmp_path):
    path = str(tmp_path / "a.avi")
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 10, (64, 48))
    for _ in range(3):
        out.write(np.zeros((48, 64, 3), np.uint8))
    out.release()
    cap = cv2.VideoCapture(path)
    assert cap.isOpened() and cap.read()[1].shape == (48, 64, 3)
    cap.release()


def test_camera_is_not_drawn_when_unused(view):
    spin(view, 1.3)
    assert not any(buf.isActive() for buf, _ in view.shots.values())


def test_photos_to_detections(view):
    """세 프로그램을 이어 돌린다: 주기, 지연, 위치, 화면의 박스."""
    cfg, going = view.cfg, threading.Event()
    going.set()
    errors = []
    w = view.sim.world
    w.x = 0.75      # 앞뒤 카메라에 두 명씩 보이게 세운다
    spots = [(1.45, -0.15), (1.55, -0.32), (0.10, -0.15), (0.05, -0.38)] + [(0.75, -0.50)] * 3
    for o, (x, y) in zip(w.workers, spots):
        o.x, o.y = x, y

    def start(run):
        def body():
            try:
                run(cfg, going.is_set)
            except Exception as e:
                errors.append(e)
        t = threading.Thread(target=body)
        t.start()
        return t
    sub = Subscriber(cfg, ("detections", "frame_front", "frame_rear"))
    threads = [start(run_camera), start(run_detector)]
    got, sizes = [], []

    def each():
        for r in sub.poll_raw():
            if r.jpeg:
                sizes.append((r.channel, len(r.jpeg)))
            else:
                got.append((r.recv_t - r.data["t"], r.data))
    try:
        spin(view, 2.5, each)
        got.clear()
        sizes.clear()
        spin(view, 2.0, each)
        assert view.box_nodes["front"] and "YOLO" in view.pip_text["front"].getText()
    finally:
        going.clear()
        for t in threads:
            t.join(5)
        sub.close()
    assert not errors
    for camera in ("front", "rear"):
        assert 40 <= sum(c == "frame_" + camera for c, _ in sizes) <= 66        # 30 Hz x 2초
        assert 22 <= sum(m["camera"] == camera for _, m in got) <= 33           # 15 Hz x 2초
    assert 0.09 < np.median([d for d, _ in got]) < 0.16
    near = {"front": [], "rear": []}
    people = [w.to_robot(o.x, o.y) for o in w.workers]
    for _, m in got:
        assert messages.validate("detections", m) == []
        near[m["camera"]] += [min(math.dist(o["ground"], p) for p in people) for o in m["objects"] if o["cls"] == "person"]
    for camera, d in near.items():
        assert len(d) >= sum(m["camera"] == camera for _, m in got) and np.median(d) < 0.06, camera


def test_empty_picture_finds_nothing():
    d = load_config()["DETECTOR"]
    assert OnnxYolo(d)(np.full((480, 640, 3), 200, np.uint8)) == []
    assert ConeYolo(d)(np.full((480, 640, 3), 200, np.uint8)) == []


@pytest.mark.parametrize("camera, x", [("front", 0.2), ("rear", 1.6)])
def test_cone_model_finds_cone(view, monkeypatch, camera, x):
    """화면에 그린 라바콘을 찾아 바닥판 근처를 가리키고, 메시지와 화면에 나온다."""
    w, cfg = view.sim.world, view.cfg
    monkeypatch.setattr(w, "workers", [])
    monkeypatch.setattr(w, "cones", [])
    w.place_robot(x, -0.25, 0.0)
    side = w.cameras[camera][1]
    spot = w.cameras[camera][0] + side * 0.5, 0.05
    net = ConeYolo(cfg["DETECTOR"])
    buf, tex = view._shot("cone-" + camera, view.pips[camera].getCamera())
    buf.setActive(True)

    def shoot():
        for _ in range(2):
            view.draw()
        return np.frombuffer(bytes(tex.getRamImageAs("BGR")), np.uint8).reshape(480, 640, 3)[::-1].copy()
    try:
        assert net(shoot()) == []
        w.cones.append(Cone(*w.to_track(*spot)))
        found = net(shoot())
    finally:
        view.base.graphicsEngine.removeWindow(buf)
    assert [cls for cls, _, _ in found] == ["cone"]
    msg = to_message(camera, found, make_ground(cfg, camera, 640, 480, True), 1.0)
    assert messages.validate("detections", msg) == []
    assert math.dist(msg["objects"][0]["ground"], spot) < 0.08
    monkeypatch.setitem(view.sim.boxes, camera, (time.monotonic(), msg["objects"]))
    view.draw()
    assert "라바콘 1" in view.pip_text[camera].getText() and "차량" not in view.pip_text[camera].getText()


def test_hailo_result_parsing():
    """칩의 출력 형식(0~1, y가 먼저, 640x640에 여백)을 원래 영상의 픽셀로 되돌린다. 칩 자체는 시험하지 못한다."""
    y = HailoYolo.__new__(HailoYolo)
    y.classes, y.labels = classes_of(None), None
    y.conf = [0.35] * len(y.classes)
    result = [np.zeros((0, 5)) for _ in range(80)]
    result[0] = np.array([[0.25, 0.1, 0.75, 0.2, 0.9], [0.2, 0.2, 0.3, 0.3, 0.1]])
    assert y.parse(result, (640, 640, 0, 80, 1.0), 640, 480) == [("person", 0.9, pytest.approx([64, 80, 128, 400]))]


def test_hailo_merged_model():
    """사람, 차량, 라바콘을 합친 모델: 적어 둔 순서대로 읽고, 라바콘에는 라바콘의 신뢰도 기준을 쓴다."""
    y = HailoYolo.__new__(HailoYolo)
    y.labels = ["person", "car", "cone"]
    y.classes = classes_of(y.labels)
    y.conf = limits({"CONF": 0.35, "CONE_CONF": 0.5}, y.classes)
    box = [0.25, 0.1, 0.75, 0.2]
    result = [np.array([[*box, 0.4]]), np.zeros((0, 5)), np.array([[*box, 0.4], [*box, 0.6]])]
    assert [(name, conf) for name, conf, _ in y.parse(result, (640, 640, 0, 80, 1.0), 640, 480)] == [("person", 0.4), ("cone", 0.6)]
    with pytest.raises(RuntimeError, match="2가지"):
        y.parse(result[:2], (640, 640, 0, 80, 1.0), 640, 480)
    # COCO 80종 뒤에 라바콘(80번)을 더한 모델 (config.yaml의 HEF_LABELS)
    y.labels = load_config()["DETECTOR"]["HEF_LABELS"]
    y.classes = classes_of(y.labels)
    y.conf = limits({"CONF": 0.35, "CONE_CONF": 0.5}, y.classes)
    result = [np.zeros((0, 5)) for _ in range(81)]
    result[0] = result[2] = result[16] = result[80] = np.array([[*box, 0.6]])
    assert [name for name, _, _ in y.parse(result, (640, 640, 0, 80, 1.0), 640, 480)] == ["person", "car", "cone"]
    with pytest.raises(RuntimeError, match="81가지"):
        y.parse(result[:80], (640, 640, 0, 80, 1.0), 640, 480)
    with pytest.raises(RuntimeError, match="traffic"):
        classes_of(["person", "traffic"])


class FakeNet:
    """입력 640x640, 종류 3가지인 합친 ONNX 모델 흉내. 후보마다 (cx, cy, w, h, 종류별 점수)."""

    def __init__(self, *rows):
        self.out = np.array(rows, np.float32).T[None]

    def get_inputs(self):
        return [type("I", (), {"name": "images", "shape": [1, 3, 640, 640]})]

    def get_outputs(self):
        return [type("O", (), {"shape": [1, 7, 100]})]

    def run(self, *_):
        return [self.out]


def test_onnx_merged_model(monkeypatch):
    """겹쳐 있어도 종류가 다르면 남기고, 합친 모델에 라바콘이 있으면 라바콘 모델을 따로 쓰지 않는다."""
    net = FakeNet((320, 320, 64, 64, .9, 0, 0), (322, 320, 64, 64, .8, 0, 0), (320, 320, 64, 64, 0, 0, .7), (100, 100, 20, 20, 0, 0, .4))
    d = {**load_config()["DETECTOR"], "ONNX_LABELS": ["person", "car", "cone"], "BACKEND": "onnx"}
    monkeypatch.setattr("detector.yolo.open_onnx", lambda *_: net)
    loaded, on_pc = load(d)
    assert on_pc and isinstance(loaded, OnnxYolo)
    found = loaded(np.zeros((480, 640, 3), np.uint8))
    assert [name for name, _, _ in found] == ["person", "cone"] and found[0][2] == pytest.approx([288, 216, 352, 264])
    with pytest.raises(RuntimeError, match="3가지"):
        OnnxYolo({**d, "ONNX_LABELS": ["person", "cone"]})
    assert find(net, np.zeros((480, 640, 3), np.uint8), {2: "cone"}, [0.3], [0], 0.5)[0][0] == "cone"


def test_virtual_hailo_yolo(view, monkeypatch, capsys):
    """로봇 코드의 hailo_yolo를 그대로 부른다: 기본 모델, 라바콘 모델, 아직 없는 합친 모델."""
    import hailo_yolo
    monkeypatch.setattr(view.sim.board, "yolo", "지금 2개")      # 모델을 따로 쓰는 방식을 본다. 합친 모델은 test_choose_yolo_model_while_running
    w = view.sim.world
    monkeypatch.setattr(w, "cones", [])
    w.x = 0.75
    for o, (x, y) in zip(w.workers, [(1.45, -0.15), (1.55, -0.32)] + [(0.1, -0.5)] * 5):
        o.x, o.y = x, y
    w.cones.append(Cone(*w.to_track(w.cameras["front"][0] + 0.5, 0.05)))
    image = while_drawing(view, lambda: cv2.VideoCapture(0).read()[1])
    default = hailo_yolo.HailoYolo(score_th=0.5)
    found = default.detect(image)
    names = [name for name, _, _ in found]
    assert names.count("person") == 2 and "cone" not in names
    name, score, box = found[0]
    assert type(score) is float and type(box) is tuple and all(type(v) is int for v in box)
    assert hailo_yolo.nearest(found, "person", 480) > 0.2 and hailo_yolo.nearest(found, "dog", 480) == 0
    hailo_yolo.draw(image.copy(), found)
    default.close()
    cones = hailo_yolo.HailoYolo(hef_path="dataset/best_cone.hef", labels=["cone"])
    assert [name for name, _, _ in cones.detect(image)] == ["cone"]
    merged = hailo_yolo.HailoYolo("models/all.hef", labels=["person", "car", "cone"])
    names = [name for name, _, _ in merged.detect(image)]
    assert names.count("person") == 2 and names.count("cone") == 1
    t = time.monotonic()
    for _ in range(5):
        cones.detect(image)
    assert time.monotonic() - t >= 4.9 / view.cfg["PI"]["DETECTOR_FPS"]     # 칩보다 빠르지 않다
    assert "best_cone.onnx" in capsys.readouterr().out
    with pytest.raises(RuntimeError, match="HEF_MODELS"):
        hailo_yolo.HailoYolo("other.hef", labels=["helmet"])


def test_choose_yolo_model_while_running(view, monkeypatch, capsys):
    """화면의 YOLO 버튼으로 바꾸면 켜 둔 detector와 hailo_yolo가 다음 물음부터 그 모델로 찾는다."""
    import hailo_yolo
    import sim.models
    from detector.__main__ import choosable
    monkeypatch.setattr(sim.models, "ASK_PERIOD", 0.0)
    w, board = view.sim.world, view.sim.board
    w.x, w.y = 0.75, -0.123
    for i, o in enumerate(w.workers):
        o.x, o.y = (1.55, -0.32) if i == 0 else (0.1, -0.5)
    lens = w.cameras["front"][0]
    w.cones[:] = [Cone(*w.to_track(lens + 0.8, -0.02))]
    usual = []
    assert board.yolo == "합친 640"                                  # 켤 때의 모델 (config.yaml의 YOLO_START)
    view.next_yolo()
    net = choosable(view.cfg, lambda image: usual.append(1) or [])
    cone, all80 = hailo_yolo.HailoYolo("best_cone.hef", 0.5, ["cone"]), hailo_yolo.HailoYolo(score_th=0.5)
    try:
        image = while_drawing(view, lambda: cv2.VideoCapture(0).read()[1])
        before = while_drawing(view, lambda: cone.detect(image))
        assert board.yolo == "지금 2개" and view.yolo_button["text"] == "YOLO 지금 2개"
        assert while_drawing(view, lambda: net(image)) == [] and usual == [1]
        view.next_yolo()
        assert board.yolo == "합친 640" and view.yolo_button["text"] == "YOLO 합친 640"
        found = while_drawing(view, lambda: net(image))
        assert usual == [1] and {n for n, _, _ in found} == {"person", "cone"}
        after, people = while_drawing(view, lambda: (cone.detect(image), all80.detect(image)))
        assert [n for n, _, _ in after] == ["cone"] and "cone" not in [n for n, _, _ in people] and "person" in [n for n, _, _ in people]
        assert after[0][1] != before[0][1]                          # 다른 모델이 답했다
        sides = [0, 2, 3]       # 라바콘 모델은 윗부분을 자르는 때가 많아 윗변은 견주지 않는다
        assert np.allclose(np.take(after[0][2], sides), np.take(before[0][2], sides), atol=12)      # 여백을 뺀 원래 영상의 자리로 돌려준다
        padded = cv2.copyMakeBorder(image, 80, 80, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))      # 팀의 coneleng.py처럼
        box = while_drawing(view, lambda: cone.detect(padded))[0][2]
        assert np.allclose(np.subtract(box, (0, 80, 0, 80)), after[0][2], atol=3)
        wide = cv2.resize(image[60:420], (1280, 720))               # 후방처럼 비율이 다른 영상
        box = while_drawing(view, lambda: cone.detect(wide))[0][2]
        assert np.allclose(np.divide(box, 2) + (0, 60, 0, 60), after[0][2], atol=12)
        assert "YOLO 모델을 바꿈: 합친 640" in capsys.readouterr().out
        view.next_yolo()
        while_drawing(view, lambda: net(image))
        assert board.yolo == "지금 2개" and usual == [1, 1]
    finally:
        board.yolo = "합친 640"
        w.cones.clear()


def test_missing_model_is_not_offered(view):
    """모델 파일이 없는 사람에게는 고를 수 있는 것만 나온다."""
    from sim.models import choices, first
    cfg = {"SIM": {"PARTS": {"YOLO_MODELS": {"지금 2개": None, "없음": "models/none.onnx"}, "YOLO_START": "없음"}}}
    assert list(choices(cfg)) == ["지금 2개"]
    with pytest.raises(RuntimeError, match="YOLO_START"):
        first(cfg)
