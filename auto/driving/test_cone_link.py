# 김주형 : 카메라 화면의 라바콘이 main/control.py 를 거쳐 AUTO 까지 가는지 확인 (PC용. 가짜 카메라, 가짜 AI 칩, 모터 없음)
#
# 실행:  python3 auto/driving/test_cone_link.py      → 마지막에 OK
import os
import sys
import time
import types

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
sys.path[:0] = [os.path.join(ROOT, "main"), ROOT]
AT = {"front": (-0.10, 0.60), "rear": (0.10, 0.60)}       # 라바콘 자리 (카메라 0점의 오른쪽, 앞) [m]
CONES = True                                              # 가짜 AI 칩이 라바콘을 찾는지


def scene(H, size):
    """흰 판, 빨간 테이프 두 줄을 위에서 그려 카메라 화면으로 바꾼 것."""
    top = np.full((600, 400, 3), 90, np.uint8)            # 1 px = 5 mm, 가로 -1 ~ 1 m, 앞 0 ~ 3 m
    top[:, 140:260] = 235
    for x in (-0.295, 0.295):
        c = int(round((x + 1) / 0.005))
        top[:, c - 1:c + 1] = (30, 30, 210)
    A = np.array([[0.005, 0, -1], [0, -0.005, 3], [0, 0, 1]])
    return cv2.warpPerspective(top, np.linalg.inv(H) @ A, size, flags=cv2.INTER_AREA)


class Yolo:                                               # 키트의 hailo_yolo.HailoYolo
    def __init__(self, hef_path=None, score_th=0.5, labels=None):
        self.labels, self.cone, self.close = labels, "cone" in (labels or []), lambda: None

    def detect(self, square):
        """coneleng 은 위아래를 채워 정사각형으로 준다: 전방 640x480 → 640x640, 후방 1280x720 → 1280x1280."""
        if not self.cone:
            return [("person", 0.9, (10, 10, 20, 40)), ("dog", 0.9, (0, 0, 9, 9))]
        name = {(640, 640, 3): "front", (1280, 1280, 3): "rear"}[square.shape]
        found = [(self.labels[i], 0.9, (300, 200, 340, 400)) for i in (0, 2, 16)]      # 합친 모델은 한 번에 모두 찾음: 사람, 차, 개
        return found + [(self.labels[80], 0.9, BOX[name])] * CONES


sys.modules["hailo_yolo"] = types.SimpleNamespace(HailoYolo=Yolo)
import control  # noqa: E402

BOX = {}
for name, (x, y) in AT.items():                           # 바닥의 라바콘 자리 → 정사각형으로 채운 화면의 네모 (높이 12 cm, 폭 8 cm)
    H, size = control.coord.load_calib(control.CALIB[name])
    pad = (size[0] - size[1]) // 2
    (x1, v), (x2, _) = (control.coord.vehicle_to_img(H, x + s, y) for s in (-0.04, 0.04))
    BOX[name] = x1, v - 1.5 * (x2 - x1) + pad, x2, v + pad


def main():
    global CONES
    c = control.Control.__new__(control.Control)
    c.mode = "AUTO"
    detect, close = c.load_yolo()
    assert not c.cone_off
    for name in ("front", "rear"):
        H, size = control.coord.load_calib(control.CALIB[name])
        frame, view, robots = scene(H, size), control.View(name), []
        assert size == control.SIZE[name]
        view.probe, view.proc.lane_det = None, control.TapeProbe(H, size)     # 시작할 때의 각도 보정은 여기서 보지 않음
        for n in range(1, 8):
            CONES = n <= 2
            found = detect(frame)
            assert [b[0] for b in found] == ["person", "car"] + ["cone"] * CONES, found
            cones = [b for b in found if b[0] == "cone"]
            view.update(frame, 0, [], cones, n)
            robots.append(view.robot)
            assert len(view.hidden) == (1 if n <= 5 else 0), (n, view.hidden)     # 3번까지는 놓쳐도 직전 자리를 가림
        got = robots[1]
        assert got["ok"] and abs(got["y"]) < 0.02, got
        assert abs(got["cone"]["dist"] - AT[name][1]) < 0.03 and abs(got["cone"]["dy"] + AT[name][0]) < 0.02, (name, got["cone"])
        assert robots[2]["cone"] is None, "못 찾은 화면에 예전 거리를 다시 넣음"
        view.update(frame, 0, [], [("cone", 0.9, (0, 0, 9, 9))], 7)
        assert view.robot["cone"] is None, "같은 화면을 두 번 씀"
        print(f"{name}: 라바콘 {got['cone']['dist'] * 100:.0f} cm 앞, 옆 {got['cone']['dy'] * 100:+.0f} cm (왼쪽 +)")
    CONES = True
    f, r = control.AutoDrive.step.__globals__["from_rear_end"], robots[1]
    assert abs(r["cone"]["dist"] - f(r)["cone"]["dist"] - 0.048) < 1e-6 and abs(r["y"] + r["cone"]["dy"] - f(r)["y"] - f(r)["cone"]["dy"]) < 1e-6
    c.mode = "MANUAL"
    assert [b[0] for b in detect(frame)] == ["person", "car", "cone"], "모드 1 에서도 셋 다 찾아야 함"
    close()
    # 카메라 → 찾기 → 바퀴까지: 번호와 시간이 이어지는지
    cam = types.SimpleNamespace(read=lambda: (5, scene(*control.coord.load_calib(control.CALIB["front"]))), when=lambda n: 1.0)
    c.mode, finder = "AUTO", control.Finder("시험", c.load_yolo, {"front": cam})
    finder.start()
    end = time.monotonic() + 5
    while not finder.cones("front")[1] and time.monotonic() < end:
        time.sleep(0.02)
    finder.stop()
    assert finder.cones("front")[0] == 5 and len(finder.cones("front")[1]) == 1 and [b[0] for b in finder.boxes("front")[1]] == ["person"]
    # 합친 모델을 못 켜도 키트의 기본 모델로 사람은 계속 찾음
    sys.modules["dataset.coneleng"] = None
    detect, close = c.load_yolo()
    assert c.cone_off and [b[0] for b in detect(frame)] == ["person"]
    print("OK")


if __name__ == "__main__":
    main()
