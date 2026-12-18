# 김의현 : 좌표 전처리
"""coordinate_sim.py — coordinate.py 검증·시연용 (로봇에서 실행할 때는 필요 없음)

카메라 없이 PC에서:
    python coordinate/coordinate_sim.py test                      # 합성 영상으로 정확도 검증 (오차 표 + 통과 여부)
    python coordinate/coordinate_sim.py video --out ref.mp4 --gt ref_gt.csv --calib sim_calib.npz
                                                                  # 노이즈 넣은 참조 영상 + 프레임별 정답
    python coordinate/coordinate_sim.py demo --source ref.mp4 --calib sim_calib.npz --gt ref_gt.csv --out demo.mp4
                                                                  # ADAS 스타일 BEV 시연 영상 + 오차 통계
실제 카메라 + tracing으로 시연:
    python coordinate/coordinate_sim.py demo --source 0 --tracing tracing.tracing:detect --show
      --tracing "모듈:함수" = frame(BGR) → 사람 박스 리스트를 주는 tracing 쪽 함수. 안 주면 합성 영상용 색 검출 대역(FakeTracing)
필요: numpy, opencv-python, (영상 저장 시) ffmpeg
"""
import argparse
import csv
import importlib.util
import importlib
import os
import subprocess
import sys
import time
from collections import deque, defaultdict
import numpy as np
import cv2


def _load_core():
    """같은 폴더의 coordinate.py를 불러온다 (폴더 이름과 겹쳐도 확실하게 이 파일을)."""
    name = "coordinate_core"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, os.path.join(os.path.dirname(os.path.abspath(__file__)), "coordinate.py"))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


core = _load_core()
config = core
CoordinateProcessor, Detection = core.CoordinateProcessor, core.Detection
LaneDetector, draw_bev, draw_on_image = core.LaneDetector, core.draw_bev, core.draw_on_image
compute_homography, save_calib, Camera = core.compute_homography, core.save_calib, core.Camera



# ====================================================================================================
# tracing 대역: 합성 영상의 자홍색 작업복을 색으로 찾아 tracing과 같은 형식으로
# ====================================================================================================
class FakeTracing:
    def __init__(self, lo=(140, 120, 80), hi=(170, 255, 255), min_area=150):
        self.lo, self.hi, self.min_area = np.array(lo), np.array(hi), min_area

    def __call__(self, frame):
        """→ [{"bbox": [x1, y1, x2, y2], "score": s, "cls": 0}, ...]  (tracing과 같은 형식, id 없음)"""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        m = cv2.inRange(hsv, self.lo, self.hi)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, _, st, _ = cv2.connectedComponentsWithStats(m)
        boxes = [[x, y, x + w - 1, y + h - 1, a] for x, y, w, h, a in st[1:] if a >= self.min_area]
        merged = True                       # 갈라진 두 다리를 한 사람으로 합침
        while merged and len(boxes) > 1:
            merged = False
            for i in range(len(boxes)):
                for j in range(i + 1, len(boxes)):
                    A, B = boxes[i], boxes[j]
                    gap = max(A[0], B[0]) - min(A[2], B[2])
                    wmax = max(A[2] - A[0], B[2] - B[0])
                    if gap < 1.5 * wmax and abs(A[3] - B[3]) < 0.25 * max(A[3] - A[1], B[3] - B[1]):
                        boxes[i] = [min(A[0], B[0]), min(A[1], B[1]), max(A[2], B[2]), max(A[3], B[3]), A[4] + B[4]]
                        boxes.pop(j); merged = True
                        break
                if merged:
                    break
        return [{"bbox": [float(x1), float(y1), float(x2), float(y2)], "score": min(1.0, a / 2000), "cls": 0}
                for x1, y1, x2, y2, a in sorted(boxes, key=lambda b: -b[4])]


# ====================================================================================================
# 참조 영상(노이즈 포함) + 정답 CSV 생성
# ====================================================================================================
IW, IH, F = 640, 480, 500.0
CX, CY = IW / 2, IH / 2
CAM_H, PITCH0 = 0.12, np.radians(4.0)
BOARD_LEN, FPS, DUR = 4.0, 15, 22.0
rng = np.random.default_rng(7)

u_, v_ = np.meshgrid(np.arange(IW, dtype=np.float32), np.arange(IH, dtype=np.float32))  # OpenCV 픽셀 중심 = 정수
A_, B_ = (u_ - CX) / F, (v_ - CY) / F
yy, xx = np.mgrid[0:IH, 0:IW]
VIGNETTE = (1 - 0.35 * (((xx - CX) / CX) ** 2 + ((yy - CY) / CY) ** 2) / 2)[..., None].astype(np.float32)


def cam(pitch):
    """로봇 좌표 (x_v, y_v, z) → 이미지 (u, v, z_c)"""
    def project(xv, yv, z=0.0):
        d1, d2 = yv, z - CAM_H
        yc = -d1 * np.sin(pitch) - d2 * np.cos(pitch)
        zc = d1 * np.cos(pitch) - d2 * np.sin(pitch)
        return CX + F * xv / zc, CY + F * yc / zc, zc
    return project


# ---------------- 시나리오 (차선 좌표: x 차선 중앙 0·오른쪽 +, s = 널빤지 시작점부터 거리) ----------------
def robot_state(t):
    s = 0.0 + 1.5 * np.clip((t - 2) / 18, 0, 1) ** 1.2        # 2~20 s 동안 1.5 m 전진
    e = 0.12 * np.sin(t / 2.6) + 0.10 * np.sin(t / 1.1 + 1)   # 메카넘 횡 흔들림
    psi = np.radians(1.2 * np.sin(t / 1.7))                    # yaw 0 제어 잔차 (±1.2°)
    return s, e, psi


WAY = [(0.0, -0.95, 3.1), (2.0, -0.95, 3.1), (7.0, 0.75, 2.6), (9.0, 0.75, 2.6),
       (13.0, 0.05, 2.0), (15.0, 0.05, 2.0), (19.0, -0.45, 2.9), (22.0, -0.45, 2.9)]


def worker_state(t):
    ts = [w[0] for w in WAY]
    i = int(np.clip(np.searchsorted(ts, t) - 1, 0, len(WAY) - 2))
    t0, x0, s0 = WAY[i]; t1, x1, s1 = WAY[i + 1]
    a = np.clip((t - t0) / (t1 - t0), 0, 1); a = a * a * (3 - 2 * a)
    moving = (x0, s0) != (x1, s1) and 0 < a < 1
    return x0 + (x1 - x0) * a, s0 + (s1 - s0) * a, moving


def lane_to_vehicle(xl, sl, s, e, psi):
    c, sn = np.cos(psi), np.sin(psi)
    dx, dy = xl - e, sl - s
    return c * dx + sn * dy, -sn * dx + c * dy


# ---------------- 렌더링 ----------------
def render(t):
    s, e, psi = robot_state(t)
    pitch = PITCH0 + np.radians(0.35) * np.sin(t * 9.0) + np.radians(0.15) * rng.standard_normal()
    dz = -(B_ * np.cos(pitch) + np.sin(pitch))
    ground = dz < -1e-4
    tt = np.where(ground, CAM_H / np.where(ground, -dz, 1), 0)
    xv = tt * A_
    yv = tt * (np.cos(pitch) - B_ * np.sin(pitch))
    c, sn = np.cos(psi), np.sin(psi)
    xl = c * xv - sn * yv + e
    sl = sn * xv + c * yv + s

    img = np.empty((IH, IW, 3), np.float32)
    img[:] = (205, 196, 186)                                            # 벽
    tile = 205 + 6 * ((np.floor(xl / 0.3) + np.floor(sl / 0.3)) % 2)  # 바닥 타일 무늬
    img[ground] = np.stack([tile, tile + 8, tile + 2], -1)[ground]
    board = ground & (np.abs(xl) <= config.BOARD_WIDTH / 2) & (sl > -0.3) & (sl < BOARD_LEN - 0.3)
    img[board] = (236, 238, 238)
    tape = board & (np.abs(xl) >= config.BOARD_WIDTH / 2 - config.TAPE_WIDTH)
    img[tape] = (72, 123, 166)
    glare = tape & (((xl - 0.33) ** 2 / 0.02 ** 2 + (sl - 2.3) ** 2 / 0.25 ** 2) < 1)     # 광택 반사
    img[glare] = (230, 236, 240)
    # 갈색 종이 상자(바닥 위 0.3 m 정육면체, 널빤지 오른쪽 바깥)
    box = ground & (np.abs(xl - 0.95) < 0.15) & (np.abs(sl - 2.2) < 0.15)
    img[box] = (70, 120, 160)
    # 지나가는 그림자
    sh_c = (-0.6 + 0.12 * t, 1.6 + s)
    shadow = ground & (((xl - sh_c[0]) / 0.5) ** 2 + ((sl - sh_c[1]) / 0.35) ** 2 < 1)
    img[shadow] *= 0.62

    proj = cam(pitch)
    # 상자 앞면(세워진 면)
    bxv, byv = lane_to_vehicle(np.array([0.80, 1.10, 1.10, 0.80]), np.array([2.05, 2.05, 2.05, 2.05]), s, e, psi)
    pts = [proj(bxv[i], byv[i], z) for i, z in enumerate([0, 0, 0.3, 0.3])]
    if all(p[2] > 0.05 for p in pts):
        cv2.fillPoly(img, [np.int32([[p[0], p[1]] for p in pts])], (60, 108, 150))

    # 작업자
    wx, ws, moving = worker_state(t)
    wxv, wyv = lane_to_vehicle(wx, ws, s, e, psi)
    uf, vf, zc = proj(wxv, wyv, 0.0)
    if zc > 0.2:
        m = F / zc
        cv2.ellipse(img, (int(uf), int(vf)), (int(0.3 * m), int(0.05 * m)), 0, 0, 360, (150, 150, 150), -1)  # 발 그림자
        sw = 0.18 * np.sin(t * 7.5) if moving else 0.0
        col = (170, 45, 225)                                            # 작업복(자홍)
        hip = vf - 0.88 * m; sh = vf - 1.42 * m
        for d in (-1, 1):
            foot_x = uf + d * 0.09 * m + d * sw * m
            cv2.fillPoly(img, [np.int32([[uf + d * 0.02 * m, hip], [uf + d * 0.16 * m, hip],
                                         [foot_x + d * 0.07 * m, vf], [foot_x - d * 0.07 * m, vf]])], col)
            cv2.line(img, (int(uf + d * 0.2 * m), int(sh + 0.05 * m)),
                     (int(uf + d * 0.27 * m - d * sw * m * 0.6), int(hip + 0.05 * m)), col, max(1, int(0.1 * m)))
        cv2.rectangle(img, (int(uf - 0.19 * m), int(sh)), (int(uf + 0.19 * m), int(hip + 0.05 * m)), col, -1)
        cv2.circle(img, (int(uf), int(sh - 0.14 * m)), max(1, int(0.12 * m)), (150, 180, 220), -1)

    # ---- 카메라 노이즈 ----
    gain = 1.0 + 0.06 * np.sin(t * 3.1) + 0.02 * rng.standard_normal()
    wb = np.array([1 + 0.03 * np.sin(t * 0.7), 1.0, 1 - 0.03 * np.sin(t * 0.7)], np.float32)
    img = img * gain * wb * VIGNETTE
    vx = abs(np.cos(t / 2.6) * 0.12 / 2.6 + np.cos(t / 1.1 + 1) * 0.1 / 1.1)  # 횡속도 → 모션 블러
    k = int(1 + vx * 25)
    if k > 1:
        img = cv2.blur(img, (k, 1))
    img += rng.normal(0, 6, img.shape).astype(np.float32)
    hot = rng.random((IH, IW)) < 0.0005
    img[hot] = 255
    img = np.clip(img, 0, 255).astype(np.uint8)
    _, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 60])
    img = cv2.imdecode(enc, cv2.IMREAD_COLOR)

    # 정답 (차선 좌표 규약: x = 차선 중앙 기준, y = 로봇 기준 종거리 = y_v)
    gt = dict(t=t, e=e, psi_deg=np.degrees(psi), worker_x=wx, worker_y=wyv, worker_xv=wxv,
              worker_visible=int(zc > 0.2 and 0 <= uf < IW and vf < IH - 1))
    return img, gt


def calibration_H():
    """정지 상태(e=0, ψ=0, 진동 없음)에서 0.5 m, 1.5 m 테이프 중심 4점을 정수 픽셀로 클릭했다고 가정."""
    proj = cam(PITCH0)
    world = [(-config.TAPE_X, 0.5), (config.TAPE_X, 0.5), (config.TAPE_X, 1.5), (-config.TAPE_X, 1.5)]
    img = [(round(proj(x, y)[0]), round(proj(x, y)[1])) for x, y in world]
    return compute_homography(img, world)


def cmd_video(argv=None):
    ap = argparse.ArgumentParser(prog="coordinate_sim.py video")
    ap.add_argument("--out", default="ref.mp4")
    ap.add_argument("--gt", default="ref_gt.csv")
    ap.add_argument("--calib", default="sim_calib.npz")   # 실제 calib.npz를 덮어쓰지 않게 따로
    a = ap.parse_args(argv)
    save_calib(a.calib, calibration_H(), (IW, IH))
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                           "-s", f"{IW}x{IH}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-preset", "veryfast",
                           "-crf", "18", "-pix_fmt", "yuv420p", a.out], stdin=subprocess.PIPE)
    with open(a.gt, "w", newline="") as f:
        wr = None
        for i in range(int(DUR * FPS)):
            img, gt = render(i / FPS)
            ff.stdin.write(img.tobytes())
            if wr is None:
                wr = csv.DictWriter(f, fieldnames=list(gt)); wr.writeheader()
            wr.writerow({k: round(float(v), 5) for k, v in gt.items()})
    ff.stdin.close(); ff.wait()
    print("저장:", a.out, a.gt, a.calib)



# ====================================================================================================
# 합성 영상 정확도 테스트
# ====================================================================================================
PITCH = PITCH0
_trng = np.random.default_rng(0)
np.seterr(invalid="ignore")


def _t_project(xv, yv, z=0.0):
    """로봇 좌표 (x_v, y_v, z) → 이미지 (u, v)."""
    d = np.array([xv, yv, z - CAM_H])
    xc = d[0]
    yc = -d[1] * np.sin(PITCH) - d[2] * np.cos(PITCH)
    zc = d[1] * np.cos(PITCH) - d[2] * np.sin(PITCH)
    return CX + F * xc / zc, CY + F * yc / zc, zc


def _t_lane_to_vehicle(xl, yl, e, psi):
    c, s = np.cos(psi), np.sin(psi)
    return c * (xl - e) + s * yl, -s * (xl - e) + c * yl


def _t_render(e, psi, worker, floor):
    """e: 차선 기준 로봇 x, psi: 로봇 yaw(왼쪽 +), worker: 차선 기준 (x, y_lane), floor: 바닥 BGR"""
    u, v = np.meshgrid(np.arange(IW) + 0.5, np.arange(IH) + 0.5)
    a, b = (u - CX) / F, (v - CY) / F
    dz = -(b * np.cos(PITCH) + np.sin(PITCH))                 # 광선의 z 성분 (아래로 가면 음수)
    t = np.where(dz < -1e-6, CAM_H / -np.where(dz < -1e-6, dz, -1), np.inf)
    xv = t * a
    yv = t * (np.cos(PITCH) - b * np.sin(PITCH))
    c, s = np.cos(psi), np.sin(psi)
    xl = c * xv - s * yv + e
    yl = s * xv + c * yv
    img = np.zeros((IH, IW, 3), np.float32)
    img[:] = (215, 200, 185)                                  # 벽/하늘
    ground = np.isfinite(t)
    img[ground] = floor
    board = ground & (np.abs(xl) <= config.BOARD_WIDTH / 2) & (yl > -0.3) & (yl < BOARD_LEN - 0.3)
    img[board] = (236, 238, 238)                              # 흰 널빤지
    tape = board & (np.abs(xl) >= config.BOARD_WIDTH / 2 - config.TAPE_WIDTH)
    img[tape] = (72, 123, 166)                                # 갈색 박스 테이프 (BGR)
    # 작업자: 바닥에 선 자홍색 기둥(폭 0.45 m, 키 1.7 m)
    wxv, wyv = _t_lane_to_vehicle(worker[0], worker[1], e, psi)
    uf, vf, zc = _t_project(wxv, wyv, 0.0)
    _, vh, _ = _t_project(wxv, wyv, 1.7)
    half = F * 0.225 / zc
    cv2.rectangle(img, (int(uf - half), int(max(0, vh))), (int(uf + half), int(vf)), (180, 40, 230), -1)
    img += _trng.normal(0, 4, img.shape)
    img = cv2.GaussianBlur(np.clip(img, 0, 255).astype(np.uint8), (3, 3), 0)
    return img, (wxv, wyv), (uf, vf)


def _t_calibrate(y1=0.5, y2=1.5):
    """사용자가 하는 캘리브레이션 흉내: 로봇을 널빤지 중앙에 정렬(e=0, ψ=0)하고 테이프 중심 4점을 찍음."""
    world = [(-config.TAPE_X, y1), (config.TAPE_X, y1), (config.TAPE_X, y2), (-config.TAPE_X, y2)]
    img = []
    for x, y in world:
        u, v, _ = _t_project(x, y)
        img.append((round(u), round(v)))                      # 클릭은 정수 픽셀
    return compute_homography(img, world)


def cmd_test(argv=None):
    H = _t_calibrate()
    cases = [  # e[m], psi[deg], 작업자 차선좌표 (x, y_lane), 바닥
        (0.00, 0.0, (0.10, 1.50), (209, 218, 211)),
        (0.15, 3.0, (-0.20, 1.20), (205, 210, 205)),
        (-0.30, -4.0, (0.30, 2.00), (205, 210, 205)),
        (0.25, 2.0, (0.00, 0.90), (140, 140, 135)),
    ]
    tracing = FakeTracing()                                   # tracing(YOLO) 대역
    print(f"{'case':>4} | {'e 정답':>7} {'e 추정':>7} | {'ψ 정답':>7} {'ψ 추정':>7} | {'W':>5} {'mode':>10} | "
          f"{'x 정답':>7} {'x 추정':>7} | {'y 정답':>6} {'y 추정':>6}")
    errs = []
    for i, (e, pdeg, wk, floor) in enumerate(cases):
        img, (wxv, wyv), _ = _t_render(e, np.radians(pdeg), wk, floor)
        proc = CoordinateProcessor(H=H, img_size=(IW, IH))  # 케이스마다 새로 (이전 프레임 영향 없이)
        dets = tracing(img)
        res = proc.process(img, dets, t=0.0)
        lane, w = res.lane, res.primary
        x_true = wk[0] * 1.0                                  # 차선 중앙 기준 횡거리
        print(f"{i:>4} | {e:+7.3f} {lane.e:+7.3f} | {pdeg:+7.2f} {np.degrees(lane.psi):+7.2f} | "
              f"{(lane.width or float('nan')):5.3f} {lane.mode:>10} | {x_true:+7.3f} {w.x:+7.3f} | {wyv:6.3f} {w.y:6.3f}")
        errs.append((abs(lane.e - e), abs(np.degrees(lane.psi) - pdeg), abs(w.x - x_true), abs(w.y - wyv)))
        vis = draw_on_image(img.copy(), lane, proc.H)
        d = Detection.from_any(dets[0])
        cv2.rectangle(vis, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), (255, 0, 255), 2)
        bev = cv2.resize(draw_bev(lane), None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
        bev = cv2.resize(bev, (int(bev.shape[1] * IH / bev.shape[0]), IH))
        cv2.imwrite(f"synth_{i}.png", np.hstack([vis, bev]))
    errs = np.array(errs)
    print("\n[단일 프레임] 최대 오차: e {:.3f} m, ψ {:.2f}°, 작업자 x {:.3f} m, 작업자 y {:.3f} m".format(*errs.max(0)))
    assert errs[:, 0].max() < 0.03 and errs[:, 1].max() < 1.0 and errs[:, 2].max() < 0.05 and errs[:, 3].max() < 0.10

    # 연속 프레임: 로봇이 옆으로 움직이며(메카넘) yaw가 조금씩 흔들릴 때 이전 프레임 추적이 따라가는지
    lane_det = LaneDetector(H, (IW, IH))
    seq_err = []
    for k in range(60):
        e = 0.3 * np.sin(k / 10)
        pdeg = 2.0 * np.sin(k / 7)
        img, _, _ = _t_render(e, np.radians(pdeg), (0.0, 2.6), (205, 210, 205))
        lane = lane_det.detect(img)
        if k >= 5:   # 평활(smooth) 초기 구간 제외
            seq_err.append((abs(lane.e - e), abs(np.degrees(lane.psi) - pdeg)))
    seq_err = np.array(seq_err)
    print("[연속 60프레임] 최대 오차: e {:.3f} m, ψ {:.2f}° (평활 때문에 약간 늦게 따라감)".format(*seq_err.max(0)))
    assert seq_err[:, 0].max() < 0.05 and seq_err[:, 1].max() < 1.5

    # 입력 형식 / 규칙 확인
    img, (wxv, wyv), _ = _t_render(0.1, 0.0, (0.2, 1.5), (205, 210, 205))
    d = tracing(img)[0]; x1, y1, x2, y2 = d["bbox"]
    for fmt in ([d], [(x1, y1, x2, y2, 0.9, 0, 7)], [Detection(x1, y1, x2, y2, 0.9, 0, 7)]):
        r = CoordinateProcessor(H=H, img_size=(IW, IH)).process(img, fmt, t=0)
        assert r.primary is not None and abs(r.primary.y - wyv) < 0.1, fmt
    r = CoordinateProcessor(H=H, img_size=(IW, IH)).process(img, [(x1, y1, x2, IH - 1, 0.9)], t=0)
    assert not r.workers, "발이 화면 아래로 잘린 박스는 좌표로 쓰면 안 됨"
    small = cv2.resize(img, (320, 240))                       # tracing이 줄인 영상을 썼을 때: 박스도 같은 비율
    r = CoordinateProcessor(H=H, img_size=(IW, IH)).process(small, [(x1 / 2, y1 / 2, x2 / 2, y2 / 2, 0.9)], t=0)
    assert abs(r.primary.y - wyv) < 0.15, r.primary
    p = CoordinateProcessor(H=H, img_size=(IW, IH))
    p.process(img, [d], t=0.0)
    r = p.process(img, None, t=0.1)                           # None = 이번 프레임 탐지 안 함 → 예측
    assert r.primary is not None and r.primary.src == "pred"
    print("[입력 형식] dict / tuple / Detection / 해상도 다른 입력 / 예측 프레임 / 잘린 박스 거르기: 통과")
    print("통과")



# ====================================================================================================
# ADAS 스타일 BEV 시연
# ====================================================================================================
BW, BH = 480, 480                         # BEV 패널 크기 [px]
BY0, BY1 = -0.30, 3.20                    # BEV 종 범위 [m]
S = BH / (BY1 - BY0)                      # px/m
COL = dict(bg=(22, 18, 15), grid=(58, 52, 46), text=(235, 235, 235), mute=(150, 150, 150), lane=(240, 240, 240),
           carpet=(90, 160, 60), center=(60, 60, 235), ped=(200, 60, 255), gt=(80, 220, 255), robot=(213, 155, 91),
           warn=(40, 40, 220), fov=(48, 40, 34))


def B(x, y):
    """로봇 좌표 (x_v, y_v) [m] → BEV 픽셀"""
    return int(round(BW / 2 + x * S)), int(round(BH - (y - BY0) * S))


def lane_to_vehicle_gt(xl, yl_rel, e, psi):
    """정답 차선 좌표(로봇 위치 기준 종거리) → 로봇 좌표"""
    c, s = np.cos(psi), np.sin(psi)
    return c * (xl - e) + s * yl_rel, -s * (xl - e) + c * yl_rel


class BevPanel:
    def __init__(self, H, img_size):
        # 카메라가 보는 바닥 영역(FOV) 다각형: 이미지 아래/옆 테두리를 H로 바닥에 투영
        w, h = img_size
        far = np.linalg.inv(H) @ np.array([0.0, BY1, 1.0])            # BEV 위쪽 끝(y = BY1)이 찍히는 영상 높이
        v0 = int(np.clip(far[1] / far[2], 0, h - 2))
        border = [(u, h - 1) for u in np.linspace(w - 1, 0, 20)] + [(0, v) for v in np.linspace(h - 1, v0, 10)] + \
                 [(u, v0) for u in np.linspace(0, w - 1, 20)] + [(w - 1, v) for v in np.linspace(v0, h - 1, 10)]
        g = cv2.perspectiveTransform(np.float64(border).reshape(-1, 1, 2), H).reshape(-1, 2)
        self.fov = np.int32([B(x, y) for x, y in g])

    def draw(self, lane, workers, primary, trails, gt, warn):
        img = np.full((BH, BW, 3), COL["bg"], np.uint8)
        cv2.fillPoly(img, [self.fov], COL["fov"])
        for x in np.arange(-1.5, 1.51, 0.5):
            cv2.line(img, B(x, BY0), B(x, BY1), COL["grid"], 1)
            cv2.putText(img, f"{x:+.1f}", (B(x, 0)[0] - 14, BH - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.35, COL["mute"], 1, cv2.LINE_AA)
        for y in np.arange(0, BY1, 0.5):
            cv2.line(img, B(-2, y), B(2, y), COL["grid"], 1)
            cv2.putText(img, f"{y:.1f}m", (4, B(0, y)[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.38, COL["mute"], 1, cv2.LINE_AA)
        ys = np.linspace(config.BEV["y_min"], config.BEV["y_max"], 30)
        if lane.ok:
            L = np.int32([B(np.polyval(lane.left, y), y) for y in ys])
            R = np.int32([B(np.polyval(lane.right, y), y) for y in ys])
            carpet = img.copy()
            cv2.fillPoly(carpet, [np.vstack([L, R[::-1]])], COL["carpet"])
            img = cv2.addWeighted(carpet, 0.35, img, 0.65, 0)
            for pts, side in ((L, "left"), (R, "right")):
                inferred = (lane.mode == "left_only" and side == "right") or (lane.mode == "right_only" and side == "left")
                if inferred:
                    for i in range(0, len(pts) - 1, 2):
                        cv2.line(img, tuple(pts[i]), tuple(pts[i + 1]), COL["lane"], 2, cv2.LINE_AA)
                else:
                    cv2.polylines(img, [pts], False, COL["lane"], 3, cv2.LINE_AA)
            C = np.int32([B(lane.c(y), y) for y in ys])
            for i in range(0, len(C) - 1, 2):
                cv2.line(img, tuple(C[i]), tuple(C[i + 1]), COL["center"], 2, cv2.LINE_AA)
        if gt is not None:                                   # 정답 테이프 위치(점선) / 작업자(링)
            for xl in (-config.TAPE_X, config.TAPE_X):
                for k, y in enumerate(np.linspace(0.2, 3.0, 29)):
                    if k % 2 == 0:
                        cv2.circle(img, B(*lane_to_vehicle_gt(xl, y, gt["e"], np.radians(gt["psi_deg"]))), 1, COL["gt"], -1)
        # 로봇 (카메라 = 원점)
        cv2.rectangle(img, B(-0.18, -0.02), B(0.18, BY0 + 0.02), COL["robot"], -1)
        cv2.putText(img, "ROBOT", (B(0, 0)[0] - 22, B(0, -0.17)[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
        # 작업자 (primary = 굵게, 나머지 = 작게)
        for tid, tr in trails.items():
            for k, p in enumerate(tr):
                cv2.circle(img, B(*p), 2, tuple(int(c * (0.3 + 0.7 * k / max(1, len(tr)))) for c in COL["ped"]), -1)
        if gt is not None and gt.get("worker_visible"):
            cv2.circle(img, B(gt["worker_xv"], gt["worker_y"]), 11, COL["gt"], 1, cv2.LINE_AA)
        for w in workers:
            if w.xv is None:
                continue
            p = B(w.xv, w.y)
            big = primary is not None and w.id == primary.id
            r = 8 if big else 5
            cv2.circle(img, p, r, COL["ped"], -1 if w.src == "meas" else 2, cv2.LINE_AA)
            cv2.circle(img, p, r + 1, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(img, f"#{w.id}  x {w.x:+.2f}  y {w.y:.2f}", (p[0] + 12, p[1] + 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45 if big else 0.38, COL["ped"], 1, cv2.LINE_AA)
        if warn:
            cv2.rectangle(img, (0, 0), (BW, 30), COL["warn"], -1)
            cv2.putText(img, warn, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2, cv2.LINE_AA)
        return img


SH = 96  # 아래 정보 띠 높이


def info_strip(width, cols):
    """cols: [[(텍스트, 색), ...], ...] 를 왼쪽부터 칸으로 나눠 그린다."""
    img = np.full((SH, width, 3), (12, 10, 8), np.uint8)
    cw = width // len(cols)
    for k, col in enumerate(cols):
        for i, (t, c) in enumerate(col):
            cv2.putText(img, t, (12 + k * cw, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)
    return img


def load_tracing(spec):
    if spec == "fake":
        return FakeTracing()
    mod, fn = spec.split(":")
    sys.path.insert(0, os.getcwd())
    return getattr(importlib.import_module(mod), fn)


def cmd_demo(argv=None):
    ap = argparse.ArgumentParser(prog="coordinate_sim.py demo")
    ap.add_argument("--source", default="ref.mp4")
    ap.add_argument("--calib", default=None, help="기본: coordinate/calib.npz")
    ap.add_argument("--tracing", default="fake", help='"모듈:함수" (frame → 사람 박스 리스트) 또는 fake')
    ap.add_argument("--every", type=int, default=3, help="N 프레임마다 tracing 호출(사이 프레임은 예측)")
    ap.add_argument("--gt", default=None, help="정답 CSV (sim_video가 만든 것). 있으면 정답 비교 표시")
    ap.add_argument("--out", default=None, help="결과 영상 저장 경로(mp4)")
    ap.add_argument("--fps", type=float, default=15)
    ap.add_argument("--show", action="store_true")
    a = ap.parse_args(argv)

    proc = CoordinateProcessor(a.calib)
    size = proc.img_size
    cam = Camera(a.source, *size)
    tracing = load_tracing(a.tracing)
    panel = BevPanel(proc.lane_det.H0, size)
    gts = list(csv.DictReader(open(a.gt))) if a.gt else None
    ff = None
    if a.out:
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                               "-s", f"{size[0] + BW}x{BH + SH}", "-r", str(a.fps), "-i", "-", "-c:v", "libx264",
                               "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", a.out], stdin=subprocess.PIPE)
    trails = defaultdict(lambda: deque(maxlen=45))
    n = 0
    stats = dict(e=[], psi=[], tx=[], ty=[], ms=[], mode={})
    dets = []
    while True:
        frame = cam.read()
        if frame is None:
            break
        if (frame.shape[1], frame.shape[0]) != size:
            frame = cv2.resize(frame, size)
        gt = {k: float(v) for k, v in gts[n].items()} if gts and n < len(gts) else None
        t_frame = n / a.fps if a.source not in ("0", "1", "picam") else time.time()

        if n % max(1, a.every) == 0:
            dets = tracing(frame)                       # ← tracing(YOLO) 결과
            new = dets
        else:
            new = None                                  # 이번 프레임은 탐지 안 함 → 예측만
        t0 = time.perf_counter()
        res = proc.process(frame, new, t=t_frame)       # ← coordinate
        ms = (time.perf_counter() - t0) * 1000
        lane, pr = res.lane, res.primary
        alive = {w.id for w in res.workers}
        for tid in list(trails):
            if tid not in alive:
                del trails[tid]
        for w in res.workers:
            if w.xv is not None:
                trails[w.id].append((w.xv, w.y))
        warn = f"WORKER AHEAD  {pr.y:.2f} m" if pr and pr.in_lane and 0 < pr.y < 1.6 else None

        stats["ms"].append(ms)
        stats["mode"][lane.mode] = stats["mode"].get(lane.mode, 0) + 1
        if gt is not None:
            if lane.ok:
                stats["e"].append(lane.e - gt["e"]); stats["psi"].append(np.degrees(lane.psi) - gt["psi_deg"])
            if pr and gt["worker_visible"]:
                stats["tx"].append(pr.x - gt["worker_x"]); stats["ty"].append(pr.y - gt["worker_y"])

        cam_vis = draw_on_image(frame.copy(), lane, proc.H)
        for d in map(Detection.from_any, dets):
            cv2.rectangle(cam_vis, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), COL["ped"], 2)
            cv2.circle(cam_vis, tuple(int(v) for v in d.foot()), 5, (255, 255, 255), -1)
        cv2.rectangle(cam_vis, (0, 0), (size[0], 24), (0, 0, 0), -1)
        cv2.putText(cam_vis, f"CAMERA  frame {n}   coordinate {ms:.1f} ms" + (f"   t={gt['t']:.1f}s" if gt else ""),
                    (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        W_txt = f"{lane.width:.3f} m" if lane.width else "--"
        c1 = [(f"LANE  {lane.mode.upper()}   W {W_txt}", COL["text"]),
              (f"robot x(e) {lane.e:+.3f} m   psi {np.degrees(lane.psi):+.2f} deg" if lane.ok else "robot x(e) --   psi --", COL["text"]),
              (f"pitch comp {proc.lane_det.dv:+.1f} px   tracks {len(res.workers)}", COL["mute"])]
        c2 = [("PRIMARY WORKER (x: lane centre, y: robot)", COL["ped"])]
        if pr:
            c2.append((f"#{pr.id}  x {pr.x:+.2f} m   y {pr.y:.2f} m   [{pr.src}]", COL["ped"]))
            c2.append((f"v ({pr.vx:+.2f}, {pr.vy:+.2f}) m/s   in_lane {pr.in_lane}", COL["mute"]))
        c3 = []
        if gt:
            c3.append((f"GT  e {gt['e']:+.3f}   psi {gt['psi_deg']:+.2f}", COL["gt"]))
            if gt["worker_visible"]:
                c3.append((f"GT  worker x {gt['worker_x']:+.2f}  y {gt['worker_y']:.2f}", COL["gt"]))
                if pr:
                    c3.append((f"err  dx {pr.x - gt['worker_x']:+.3f}  dy {pr.y - gt['worker_y']:+.3f} m", COL["gt"]))
        bev = panel.draw(lane, res.workers, pr, trails, gt, warn)
        out = np.vstack([np.hstack([cam_vis, bev]), info_strip(size[0] + BW, [c1, c2, c3] if gt else [c1, c2])])
        if ff:
            ff.stdin.write(out.tobytes())
        if a.show:
            cv2.imshow("ADAS BEV demo", out)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        n += 1
    if ff:
        ff.stdin.close(); ff.wait()
    cam.release()
    cv2.destroyAllWindows()

    f = lambda v: (np.mean(np.abs(v)), np.max(np.abs(v))) if v else (float("nan"),) * 2
    print(f"프레임 {n}, coordinate 처리 시간 평균 {np.mean(stats['ms']):.1f} ms (tracing·그리기 제외)")
    print("차선 모드:", stats["mode"])
    if gts:
        print("오차  평균 / 최대")
        print("  로봇 x(e)  {:.3f} / {:.3f} m".format(*f(stats["e"])))
        print("  psi        {:.2f} / {:.2f} deg".format(*f(stats["psi"])))
        print("  작업자 x   {:.3f} / {:.3f} m".format(*f(stats["tx"])))
        print("  작업자 y   {:.3f} / {:.3f} m".format(*f(stats["ty"])))



if __name__ == "__main__":
    cmds = {"test": cmd_test, "video": cmd_video, "demo": cmd_demo}
    if len(sys.argv) < 2 or sys.argv[1] not in cmds:
        print("사용법: python coordinate_sim.py {test|video|demo} [옵션]")
        sys.exit(1)
    cmds[sys.argv[1]](sys.argv[2:])
# 12.17 최초 생성
