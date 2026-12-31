# 김주형 : YOLO 라바콘 박스 → 라인 추적의 cone 입력

# cone.py — YOLO(dataset/coneleng.py 의 boxes(), infer_yolo_onnx.py 의 detect())가 찾은 박스를 coordinate.py 의 좌표 변환으로
#           "카메라 앞 거리, 로봇 기준 옆 거리" 로 바꾼다. coordinate.py 는 고치지 않는다.
#
# 쓰는 법 (진행 방향 카메라 하나만. 후방도 같은 방법이고 좌우는 driving.py 가 뒤집음)
#     dets  = detect(frame)                                     # 라바콘을 먼저 찾고
#     res   = proc.process(hide_cones(frame, dets), None)       # 가린 화면으로 선을 찾음. proc = CoordinateProcessor(calib=...)
#     front = {**res.robot, "cone": find_cone(dets, proc.H, res.lane, frame.shape, proc.img_size)}
#     YOLO 를 돌리지 않은 프레임은 직전 dets 로 가리기만 하고 "cone": None  (예전 거리를 다시 넣지 말 것)
#
# 실행:  python auto/driving/cone.py      → 가짜 카메라로 변환 확인, 마지막에 OK  (numpy, opencv 필요)

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "coordinate"))
from coordinate import image_to_lane, img_to_vehicle  # noqa: E402

CONE_H, CONE_W = 0.12, 0.08   # 라바콘 높이, 바닥판 폭 [m]
NEAR = 0.30              # 박스 크기로 본 거리가 이보다 가까우면 바닥 좌표를 믿지 않음 [m]
EDGE = 0.985             # 박스 아래쪽이 화면 높이의 이 비율보다 내려가면 바닥이 잘린 것
HIDE_PAD = 0.1           # 라바콘을 가릴 때 박스보다 더 넓히는 비율
SIDE_MAX = 0.25          # 로봇 중심에서 옆으로 이보다 먼 라바콘은 무시 [m]

def find_cone(dets, H, lane, frame_shape, img_size):
    """가장 가까운 라바콘 {"dist", "dy"} 또는 None.

    dist = 카메라에서 라바콘까지 차선 방향 거리 [m], 너무 가까워 잴 수 없으면 None
    dy   = 로봇 기준 차선 수직 방향 옆 거리 [m], 카메라가 보는 쪽에서 왼쪽 +
    dets = [("cone", 점수, (x1, y1, x2, y2)), ...]  frame 기준 픽셀.  H = proc.H, lane = res.lane
    """
    if not lane.ok:
        return None
    sx, sy = img_size[0] / frame_shape[1], img_size[1] / frame_shape[0]
    best = None
    for _, _, (x1, y1, x2, y2) in dets:
        u, v, h = (x1 + x2) / 2 * sx, y2 * sy, (y2 - y1) * sy
        m = image_to_lane(H, u, v, lane)
        if m["yv"] <= 0 or h <= 0 or x2 <= x1:                       # 지평선 위 = 바닥에 있지 않음
            continue
        # 박스 크기로 본 거리: 그 자리에 있다면 1 px 가 몇 m 인지로 높이를 재서 실제 높이와 비교
        m_per_px = abs(img_to_vehicle(H, u + 1, v)[0] - img_to_vehicle(H, u, v)[0])
        by_size = min(m["yv"], m["yv"] * CONE_H / (h * m_per_px))
        near = v >= img_size[1] * EDGE or by_size < NEAR
        dist, dy = m["y"], lane.e - m["x"]
        if near:
            # 아래가 잘리면 높이가 작게 재어지므로 폭으로 본 거리도 함께 씀. 같은 방향으로 거리만 줄임
            dist = min(by_size, m["yv"] * CONE_W / ((x2 - x1) * sx * m_per_px))
            dy *= dist / m["yv"]
        if abs(dy) <= SIDE_MAX and (best is None or dist < best[0]):
            best = dist, dy, near
    return best and {"dist": None if best[2] else float(best[0]), "dy": float(best[1])}


def hide_cones(frame, dets):
    """라바콘 자리를 회색으로 가린 사본. 라바콘이 빨간 테이프와 같은 색이라 선으로 섞이는 것을 막는다.
    박스 전체가 아니라 라바콘 모양(위가 좁음)만 가려, 바로 옆의 라인은 덜 지운다 (실차: 라바콘 옆에서 라인을 놓쳐 멈춤)."""
    import cv2
    import numpy as np
    out = frame.copy()
    for _, _, (x1, y1, x2, y2) in dets:
        w, h, c = x2 - x1, y2 - y1, (x1 + x2) / 2
        m = HIDE_PAD * max(w, h)                         # 박스가 조금 작거나 직전 프레임 것이어도 덮이게
        top, foot = 0.2 * w + m, y2 - 0.15 * h           # 꼭대기의 반폭, 바닥판의 윗면
        cv2.fillPoly(out, [np.int32([(x1 - m, y2 + m), (x2 + m, y2 + m), (x2 + m, foot), (c + top, y1 - m),
                                     (c - top, y1 - m), (x1 - m, foot)])], (114, 114, 114))
    return out


def _demo():
    import numpy as np
    from coordinate import LaneResult
    # 가짜 카메라: 640x480, 높이 11 cm, 6도 위를 봄. 바닥 (오른쪽 X, 앞 Y, 높이 Z) → 픽셀
    f, h, a = 542.0, 0.11, np.radians(6)

    def px(X, Y, Z=0.0):
        d, up = Y * np.cos(a) + (Z - h) * np.sin(a), (Z - h) * np.cos(a) - Y * np.sin(a)
        return 320 + f * X / d, 240 - f * up / d

    import cv2
    pts = [(-.2, .5), (.2, .5), (-.3, 1.5), (.3, 1.5)]
    H = cv2.getPerspectiveTransform(np.float32([px(*p) for p in pts]), np.float32(pts)).astype(float)

    def lane(e, deg=0.0):                      # 로봇이 차선 중앙에서 오른쪽으로 e, 반시계로 deg 틀어짐
        psi = np.radians(deg)
        return LaneResult(ok=True, center=np.array([np.tan(psi), -e / np.cos(psi)]), e=e, psi=psi)

    def box(X, Y, score=0.9, base=0.0):        # 가까운 변이 (X, Y)에 있는 라바콘의 박스. base = 박스에서 빠진 아래쪽 높이
        (x1, y2), (x2, _), (_, y1) = px(X - .04, Y, base), px(X + .04, Y, base), px(X, Y, .12)
        return "cone", score, (x1, y1, x2, min(y2, 480))

    def find(dets, ln=lane(-0.14), size=(640, 480)):
        return find_cone(dets, H, ln, (size[1], size[0], 3), (640, 480))

    c = find([box(0.05, 0.60)])                # 정면에서 오른쪽 5 cm, 60 cm 앞
    assert c and abs(c["dist"] - 0.60) < 0.01 and abs(c["dy"] + 0.05) < 0.01, c
    c = find([box(0.0, 1.2), box(-0.05, 0.42)])        # 둘 중 가까운 것
    assert abs(c["dist"] - 0.42) < 0.01 and abs(c["dy"] - 0.05) < 0.01, c
    half = [("cone", 0.9, tuple(v / 2 for v in box(0.05, 0.60)[2]))]   # 해상도가 달라도 같음
    assert abs(find(half, size=(320, 240))["dist"] - 0.60) < 0.01
    c = find([box(0.05, 0.15)])                # 바닥이 화면 아래로 잘림 → 거리 모름, 옆 위치는 대략
    assert c["dist"] is None and abs(c["dy"] + 0.05) < 0.03, c
    c = find([box(0.0, 0.22, base=0.015)])     # 바닥판(두께 약 1 cm)이 박스에서 빠져 멀어 보여도 크기로 가까움을 앎
    assert c["dist"] is None, c
    assert find([]) is None and find([box(0, .6)], LaneResult()) is None and find([box(0.45, 0.8)]) is None
    c = find([box(0.0, 0.60)], lane(-0.14, 5))         # 5도 틀어지면 차선 기준으로는 왼쪽
    assert abs(c["dy"] - 0.60 * np.sin(np.radians(5))) < 0.01, c

    # 빨간 라바콘이 왼쪽 선 옆에 있어도, 가리면 선 위치를 제대로 찾음
    from coordinate import LANE_WIDTH, CoordinateProcessor
    y_true, cone_x = 0.0, -0.19                 # 로봇은 차선 중앙, 라바콘은 왼쪽 선에서 약 10 cm 안쪽
    scene = np.full((480, 640, 3), 120, np.uint8)

    def strip(x1, x2, color):
        q = [px(x1, .4), px(x1, 2.4), px(x2, 2.4), px(x2, .4)]
        cv2.fillPoly(scene, [np.int32(np.round(np.array(q) * 16))], color, cv2.LINE_AA, 4)

    strip(-.30, .30, (235, 235, 235))
    for s in (-1, 1):
        strip(s * LANE_WIDTH / 2 - .005, s * LANE_WIDTH / 2 + .005, (40, 40, 200))
    dets = [box(cone_x, 0.5)]
    x1, y1, x2, y2 = map(int, dets[0][2])
    cv2.fillPoly(scene, [np.int32([(x1, y2), (x2, y2), ((x1 + x2) / 2 + 0.15 * (x2 - x1), y1), ((x1 + x2) / 2 - 0.15 * (x2 - x1), y1)])], (50, 65, 205))
    keep = scene.copy()

    def err(img):
        got = CoordinateProcessor(H=H, img_size=(640, 480)).process(img, None).robot
        return abs(got["y"] - y_true) if got["ok"] else 9.0

    raw, hidden = err(scene), err(hide_cones(scene, dets))
    print(f"선 위치 오차: 그대로 {raw * 100:.1f} cm, 라바콘을 가리면 {hidden * 100:.1f} cm")
    assert hidden < 0.015 and hidden < raw, (raw, hidden)
    assert (scene == keep).all()                # 원본은 바뀌지 않음
    assert hide_cones(scene, [("cone", .9, (-50, -50, 9999, 9999))]).shape == scene.shape
    print("OK")


if __name__ == "__main__":
    _demo()
