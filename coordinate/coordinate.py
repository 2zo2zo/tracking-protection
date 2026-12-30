# 김의현 : 좌표 전처리

# 12.17 최초 생성

# coordinate.py — tracing(YOLO) 사람 박스 → 차선(흰 우드락 + 빨간 테이프) 기준 좌표
#
# 좌표 규약 (출력, 단위 m) — 차량 기준 축: x = 정면(종방향), y = 횡방향(왼쪽 +), 위에서 볼 때 반시계가 +
#   x = 로봇(카메라) 위치 0, 차선 방향 전방 +
#   y = 차선 중앙 0, 왼쪽 +
#   ψ = 로봇이 차선에 대해 틀어진 각도, 왼쪽(반시계) +
#   로봇이 차선에 대해 틀어져 있으면(ψ ≠ 0) x는 차선 방향으로 잰 거리, y는 차선 중앙선까지의 수직 거리
#   x_robot, y_robot = 순수 로봇 좌표 (로봇 0, 로봇 정면 x, 로봇 왼쪽 y)
#   (내부 계산·BEV 영상은 화면 그대로 '가로(오른쪽 +), 앞' 순서를 쓰고, 결과를 낼 때만 위 규약으로 바꿈)
#
# 하는 일 (매 프레임)
#   1) 같은 프레임에서 빨간 테이프 차선 검출 → 로봇의 차선 기준 위치 e, 방향 ψ (소실점으로 pitch 흔들림 보정)
#   2) tracing이 준 사람 박스의 아래 중앙(발 위치)을 바닥 좌표로 → (x 정면, y 차선 중앙 기준 왼쪽 +)
#   3) 사람별 칼만 추적 (탐지 없는 프레임은 예측) → 가장 중요한 작업자(primary) 선정
#
# 다른 모듈에서 쓰기
#     from coordinate.coordinate import CoordinateProcessor      # 또는 sys.path에 coordinate 폴더를 넣고 import coordinate
#     proc = CoordinateProcessor()                                # 같은 폴더의 calib_front.npz 사용
#     res = proc.process(frame, detections, t=time.monotonic())
#     res.primary      # Worker(id, x, y, vx, vy, src, in_lane, ...) 또는 None
#     res.robot        # {"ok", "y"(차선 중앙 기준 로봇 횡위치, 왼쪽 +), "psi_deg", "lane_width", "lane_mode", "pitch_dv_px"}
#     res.to_dict()    # auto/avoidance_rear / auto/avoidance_side 로 넘길 dict (JSON 가능)
#   ZeroMQ로 보내기: CoordinateProcessor(calib, mq=MQ()) → process()할 때마다 LANE, WORKERS를 보냄. 받는 쪽은 recv(mq, cache, LANE)
#   한 줄로: coordinate.process(frame, detections, t)  (처음 부를 때 calib_front.npz로 자동 생성)
#
# detections (tracing → coordinate) 형식, 아무거나:
#     [{"bbox": [x1, y1, x2, y2], "score": 0.9, "cls": 0, "id": 3}, ...]   # score·cls·id 생략 가능
#     [(x1, y1, x2, y2, score, cls, id), ...]                               # 뒤쪽 생략 가능
#     from_ultralytics(results[0])                                          # ultralytics model()/model.track() 결과
#     None = 이번 프레임은 탐지 안 함(예측만) / [] = 탐지했는데 사람 없음
#   박스 좌표는 넘긴 frame 기준 픽셀, 박스 아래 변 = 발이 땅에 닿는 위치여야 함.
#
# 명령 (레포 최상위에서)
#     python coordinate/coordinate.py tune --source 0                       # 테이프 색 맞추기 → TAPE_COLOR에 반영
#     python coordinate/coordinate.py calibrate --source 0 --x1 0.75 --x2 1.65  # 4점 클릭 → coordinate/calib_front.npz
#     python coordinate/coordinate.py run --source 0 [--tracing 모듈:함수] --show   # 차선·좌표 확인 (JSON 출력)
# 필요 패키지: numpy, opencv-python  (라즈베리파이 카메라 모듈이면 picamera2)
import argparse
import importlib
import itertools
import json
import os
import sys
import time
from dataclasses import dataclass, field, asdict
import numpy as np
import cv2

# 이 파일이 있는 폴더 (Colab/Jupyter 셀에 붙여 넣어 실행하면 __file__이 없으므로 현재 폴더)
_HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
_IN_NOTEBOOK = "ipykernel" in sys.modules        # Colab/Jupyter 안이면 명령줄 처리와 창 띄우기를 건너뜀


def _close_windows():
    try:
        cv2.destroyAllWindows()
    except Exception:          # Colab·headless OpenCV에는 창 기능이 없음
        pass


# ====================================================================================================
# 설정 (필요하면 여기 값만 고치세요)
# ====================================================================================================

# ---- 카메라 (이 파일 단독 실행 명령용. 실제 캡처는 main/app 쪽에서) ----
CAMERA = dict(
    source=0,            # USB 카메라 번호, 동영상 경로, 또는 "picam"(picamera2)
    width=640,
    height=480,
    mount_yaw_deg=8.35,  # 카메라가 로봇 정면에서 틀어져 달린 각도 [°] (왼쪽 +, 사진 3장 맞춤값).
                         # 4점 캘리브레이션에서 로봇 ψ를 구할 때만 쓰고, calib_front.npz 안에는 이미 들어 있음.
)

# ---- 캘리브레이션 파일 (이 파일과 같은 폴더의 calib_front.npz) ----
CALIB_FILE = os.path.join(_HERE, "calib_front.npz")

# ---- 차선(흰 우드락 + 양쪽 가장자리 빨간 테이프) ----
BOARD_WIDTH = 0.60       # 빨간 테이프 '바깥쪽 끝' 사이 거리 [m] (실측)
TAPE_WIDTH = 0.010       # 실습판 빨간 테이프 한 줄의 폭 [m]
OUTER_X = BOARD_WIDTH / 2               # 테이프 바깥쪽 끝 x = ±0.30 (캘리브레이션 클릭 기준)
LANE_WIDTH = BOARD_WIDTH - TAPE_WIDTH   # 좌/우 테이프 '중심선' 사이 거리 = 차선 폭 W
TAPE_X = LANE_WIDTH / 2                 # 테이프 중심선 x = ±TAPE_X

# ---- BEV 격자 (로봇 기준 바닥 좌표) ----
BEV = dict(
    x_min=-0.60, x_max=0.60,   # 횡 범위 [m] (차선 반폭 + 로봇이 옆으로 비킨 만큼 여유)
    y_min=0.15, y_max=2.50,    # 종 범위 [m]  화면에 안 보이는 가까운 바닥은 알아서 뺌. 라바콘이 앞을 가려도 가까운 라인으로 이어 보게 0.35에서 줄임
    res=0.005,                 # 1 px = 5 mm (폭 1 cm 테이프는 약 2 px)
)

# ---- 빨간 테이프 색 (OpenCV HSV: H 0~179, S/V 0~255) ----
# 흰 우드락·회색 바닥은 채도(S)가 낮아 걸러지고, 빨간 테이프만 남게 하는 범위.
# 실제 테이프로 맞추려면: python coordinate/coordinate.py tune --source 0
TAPE_COLOR = dict(
    h_lo=170, h_hi=10,   # 빨간색 기본 범위 H 170~179 및 0~10 (h_lo > h_hi이면 0을 통과)
    s_min=80,            # 채도 이상 (흰 우드락·회색 바닥 제외). 테이프가 바래 보이면 낮춤
    v_min=55, v_max=255, # 밝은 빨간색도 포함하고 흰색 반사는 채도로 제외
    min_cover=0.5,       # 테이프 폭 안에 빨간 픽셀이 이 비율 이상이어야 테이프 점으로 인정
    near_board=True,     # 흰 우드락 바로 옆의 빨간색만 테이프로 인정
)
BOARD_COLOR = dict(s_max=55, v_min=150)   # 흰 우드락 (채도 낮고 밝음). 그늘이 지면 v_min을 낮춤
SIDE_COLOR = dict(BOARD_COLOR)            # 테이프의 어느 쪽이 흰 판인지 볼 때의 흰색. BOARD_COLOR를 넓혀도 회색 바닥이 섞이지 않게 따로 둠

# ---- 차선 피팅 ----
LANE_FIT = dict(
    degree=1,          # 1 = 직선(우드락 모서리는 직선)
    psi_max_deg=10.0,  # 로봇이 차선에 대해 틀어질 수 있는 최대 각도 [°]. 이보다 큰 기울기는 이 값으로 자름
    fit_y_max=1.8,     # 이 거리[m]까지의 테이프 점만 피팅 (우드락이 살짝 휘어 있으면 먼 쪽이 휘어 보임)
    margin_wide=0.10,  # 1차 탐색 반폭 [m] (이전 프레임/초기 추정 주변)
    margin_tight=0.03, # 2차 탐색 반폭 [m] (1차 피팅선 주변)
    min_rows=40,       # 한쪽 피팅에 필요한 최소 점(행) 수 (BEV 1행 = 5 mm)
    short_rows=25,     # 위 조건에 모자랄 때, 이만큼은 이어지면 짧은 라인으로 인정 (라바콘이 그 너머를 가림)
    side_reach=0.80,   # 첫 프레임에 차선 가운데에서 이만큼 벗어난 곳까지 찾음 [m] (판 밖으로 나간 경우)
    width_tol=0.12,    # 측정 차선 폭이 LANE_WIDTH ±12% 밖이면 한쪽만 믿음
    smooth=0.4,        # 프레임 간 지수 평활 (0 = 안 함, 1 = 안 바뀜)
)

# ---- pitch 흔들림 보정 (두 테이프의 소실점 이용) ----
PITCH_COMP = dict(
    enable=True,   # 보정 후 측정 차선 폭이 실제 폭에서 더 멀어지면(우드락 휨 등) 그 보정은 자동으로 버림
    alpha=0.6,     # 새 추정값 반영 비율 (1이면 매 프레임 그대로)
    max_dv=30,     # 이보다 큰 세로 이동[px]은 오검출로 보고 무시
)

# ---- tracing(YOLO)에서 받는 탐지 결과 ----
INPUT = dict(
    person_classes=None,  # 사람으로 볼 클래스 번호 목록. None이면 받은 박스를 모두 사람으로 봄 (예: [0])
    min_score=0.30,       # 이보다 낮은 점수의 박스는 무시
    min_box_h=8,          # 너무 작은 박스(px)는 무시
    edge_margin=2,        # 박스 아래쪽이 영상 아래 끝에 붙으면 발이 잘린 것이라 좌표를 쓰지 않음 [px]
)

# ---- 추적 ----
TRACK = dict(
    q_acc=1.0,          # 가속도 잡음 [m/s^2]
    r_x=(0.03, 0.02),   # 횡 측정 잡음 = a + b*y [m]
    r_y=(0.05, 0.06),   # 종 측정 잡음 = a + b*y^2 [m] (낮은 카메라는 멀수록 급격히 커짐)
    gate_chi2=13.8,     # 마할라노비스 게이트 (2자유도 99.9%)
    max_lost=1.5,       # 이 시간[s] 동안 측정이 없으면 추적 해제
    v_max=2.5,          # 사람 속도 상한 [m/s]
    reinit_after=3,     # 연속 n번 걸러지면 그 측정으로 다시 시작
    assoc_dist=0.8,     # tracing이 id를 안 줄 때, 기존 트랙과 이 거리[m] 안이면 같은 사람으로 봄
)

# ---- 출력: 가장 중요한 작업자(primary) 고르는 기준 ----
PRIMARY = dict(
    lane_margin=0.25,   # |x| < 차선 반폭 + margin 이면 '차선 안'으로 봄
)

config = sys.modules[__name__]   # 아래 코드가 config.XXX 로 위 설정을 읽음


# ====================================================================================================
# 캘리브레이션: H(이미지 px → 바닥 m)
# ====================================================================================================
def compute_homography(img_pts, world_pts):
    """이미지 점(px)과 바닥 점(m, 로봇 좌표)으로 H(이미지 → 바닥)를 구한다. 4점 이상."""
    img_pts = np.asarray(img_pts, np.float64)
    world_pts = np.asarray(world_pts, np.float64)
    method = 0 if len(img_pts) == 4 else cv2.RANSAC
    H, _ = cv2.findHomography(img_pts, world_pts, method, 0.02)
    if H is None:
        raise ValueError("호모그래피 계산 실패: 점 배치를 확인하세요(세 점이 한 줄에 있으면 안 됨)")
    return H / H[2, 2]


def bev_matrix(H, bev=config.BEV):
    """이미지 → BEV 픽셀 변환 행렬과 BEV 크기 (w, h)."""
    r = bev["res"]
    A = np.array([[1 / r, 0, -bev["x_min"] / r],
                  [0, -1 / r, bev["y_max"] / r],
                  [0, 0, 1]], np.float64)
    w = int(round((bev["x_max"] - bev["x_min"]) / r))
    h = int(round((bev["y_max"] - bev["y_min"]) / r))
    return A @ H, (w, h)


def save_calib(path, H, img_size):
    np.savez(path, H=H, img_w=img_size[0], img_h=img_size[1])


def load_calib(path=None):
    d = np.load(path or config.CALIB_FILE)
    return d["H"], (int(d["img_w"]), int(d["img_h"]))


# ====================================================================================================
# 차선 검출 (흰 우드락 + 빨간 테이프)
# ====================================================================================================
@dataclass
class LaneResult:
    ok: bool = False
    left: np.ndarray = None      # 왼쪽 테이프 중심선 x = polyval(left, y)
    right: np.ndarray = None
    center: np.ndarray = None    # 차선 중앙 c(y)
    width: float = None          # 측정 차선 폭(테이프 중심 간) [m]
    e: float = None
    psi: float = None
    n_left: int = 0
    n_right: int = 0
    mode: str = "none"           # both / left_only / right_only / none
    dv: float = 0.0              # 추정한 pitch 흔들림(영상 세로 이동, px)
    raw_left: np.ndarray = field(default=None, repr=False)    # 평활 전 원래 피팅 (소실점 계산용)
    raw_right: np.ndarray = field(default=None, repr=False)
    bev: np.ndarray = field(default=None, repr=False)
    mask: np.ndarray = field(default=None, repr=False)
    pts_left: np.ndarray = field(default=None, repr=False)
    pts_right: np.ndarray = field(default=None, repr=False)

    def c(self, y):
        return float(np.polyval(self.center, y))


def tape_mask_hsv(bgr, t=config.TAPE_COLOR):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    lo, hi = t["h_lo"], t["h_hi"]

    def band(start, end):
        return cv2.inRange(hsv, (start, t["s_min"], t["v_min"]), (end, 255, t["v_max"]))

    if lo > hi:
        return cv2.bitwise_or(band(lo, 179), band(0, hi))
    return band(lo, hi)


class LaneDetector:
    def __init__(self, H, img_size, bev=config.BEV):
        self.b = bev
        self.img_size = img_size
        self.H0 = np.asarray(H, np.float64)                        # 캘리브레이션 H (정지 상태)
        vp = np.linalg.inv(self.H0) @ np.array([0.0, 1.0, 0.0])    # 전방 방향의 소실점 = 지평선 높이
        self.v_h0 = float(vp[1] / vp[2])
        self.dv = 0.0                                              # 현재 pitch 흔들림에 해당하는 영상 세로 이동 [px]
        r = bev["res"]
        self.r = r
        self.kw = max(1, int(round(config.TAPE_WIDTH / r)))       # 테이프 폭 [px]
        self._set_H(self.H0)
        w, h = self.size
        self.white = np.zeros((h, w), np.float32)               # 테이프 오른쪽이 희면 +1, 왼쪽이 희면 -1에 가까움 (features()가 채움)
        self.col_x = bev["x_min"] + np.arange(w) * r            # 열 → x [m] (OpenCV 픽셀 중심 = 정수 좌표)
        self.row_y = bev["y_max"] - np.arange(h) * r            # 행 → y [m]
        self.prev = None

    def _set_H(self, H):
        """지금 쓰는 H(이미지 → 바닥). pitch 보정 시 프레임마다 바뀜. 좌표 변환(coords)에도 이 값을 쓰세요."""
        self.H = H
        self.M, self.size = bev_matrix(H, self.b)
        ones = np.full((self.img_size[1], self.img_size[0]), 255, np.uint8)
        valid = cv2.warpPerspective(ones, self.M, self.size, flags=cv2.INTER_NEAREST)
        self.valid = cv2.erode(valid, np.ones((3, 3), np.uint8)) > 0

    # ---------- 1) BEV + 빨간 테이프 마스크 + 테이프 폭 가로 평균 ----------
    def features(self, frame):
        bev = cv2.warpPerspective(frame, self.M, self.size, flags=cv2.INTER_LINEAR)
        self.white = self._white_side(bev)
        m = tape_mask_hsv(bev)
        m[~self.valid] = 0
        # 테이프는 흰 우드락 가장자리에 붙어 있으므로, 흰 판에서 테이프 폭 2배 안에 있는 빨간색만 인정
        # 판에서 떨어진 빨간 물체는 제외
        if config.TAPE_COLOR.get("near_board", True):
            hsv = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV)
            board = ((hsv[..., 1] <= config.BOARD_COLOR["s_max"]) & (hsv[..., 2] >= config.BOARD_COLOR["v_min"])).astype(np.uint8)
            board = cv2.morphologyEx(board, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))   # 흰 판은 넓은 면
            k = max(3, 2 * int(round(2 * config.TAPE_WIDTH / self.r)) + 1)
            m[cv2.dilate(board, np.ones((k, k), np.uint8)) == 0] = 0
        # 폭 2픽셀인 세로 차선이 3×3 열림 연산으로 사라지지 않도록 한다.
        kernel_width = 1 if self.kw < 3 else 3
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, kernel_width), np.uint8))
        score = cv2.blur(m.astype(np.float32) / 255.0, (self.kw, 1))  # 0~1, 테이프 중심에서 최대
        return bev, m, score

    def _white_side(self, bev):
        """테이프에서 1.5~6.5 cm 떨어진 곳의 흰색 비율, 오른쪽 - 왼쪽. 왼쪽 테이프는 오른쪽이, 오른쪽 테이프는 왼쪽이 흰 판이다."""
        hsv, c = cv2.cvtColor(bev, cv2.COLOR_BGR2HSV), config.SIDE_COLOR
        white = ((hsv[..., 1] <= c["s_max"]) & (hsv[..., 2] >= c["v_min"])).astype(np.float32)
        n, off = int(round(0.05 / self.r)), int(round(0.04 / self.r))
        pad = np.pad(cv2.blur(white, (n, 3), borderType=cv2.BORDER_CONSTANT), ((0, 0), (off, off)))
        return pad[:, 2 * off:] - pad[:, :-2 * off]

    # ---------- 2) 예측선 주변에서 행마다 테이프 중심 ----------
    def _points(self, score, poly, margin):
        h, w = score.shape
        mpx = max(2, int(margin / self.r))
        cpred = np.round((np.polyval(poly, self.row_y) - self.b["x_min"]) / self.r).astype(int)
        offs = np.arange(-mpx, mpx + 1)
        cols = np.clip(cpred[:, None] + offs[None, :], 0, w - 1)
        s = score[np.arange(h)[:, None], cols]
        j = s.argmax(1)
        # 같은 최대값이 여러 칸이면 그 가운데를 쓴다 (테이프보다 넓게 보일 때 대비)
        best = s[np.arange(h), j]
        eq = s >= best[:, None] - 1e-6
        jc = np.array([np.flatnonzero(r).mean() if r.any() else 0 for r in eq])
        col = np.clip(np.round(cpred + offs[0] + jc).astype(int), 0, w - 1)
        ok = (best >= config.TAPE_COLOR["min_cover"]) & self.valid[np.arange(h), col]
        return self.col_x[col[ok]], self.row_y[ok]

    def _fit(self, xs, ys):
        f = config.LANE_FIT
        deg = f["degree"]
        near = ys <= f.get("fit_y_max", 99)                          # 가까운 쪽만 (우드락 휨 영향 줄임)
        if near.sum() >= f["min_rows"]:
            xs, ys = xs[near], ys[near]
        if xs.size < f["min_rows"] or (ys.max() - ys.min()) < 0.3:
            return self._fit_short(xs, ys)
        poly = np.polyfit(ys, xs, deg)
        res = np.abs(np.polyval(poly, ys) - xs)                      # 이상점 제거 후 재피팅
        keep = res < max(0.015, 2.5 * np.median(res))
        if keep.sum() >= f["min_rows"]:
            xs, ys = xs[keep], ys[keep]
            poly = np.polyfit(ys, xs, deg)
        kmax = np.tan(np.radians(f.get("psi_max_deg", 90)))
        if deg == 1 and abs(poly[0]) > kmax:                         # ψ 한계 밖 → 기울기를 한계값으로 고정하고 위치만 맞춤
            k = float(np.sign(poly[0]) * kmax)
            poly = np.array([k, float(np.median(xs - k * ys))])
        return poly

    def _fit_short(self, xs, ys):
        """라바콘이 그 너머를 가려 라인이 짧게만 보일 때 (실차: 라바콘 옆에서 라인을 놓쳐 멈춤)."""
        f = config.LANE_FIT
        if f["degree"] != 1:
            return None
        if xs.size >= f["short_rows"] and np.ptp(ys) >= 0.15:
            poly = np.polyfit(ys, xs, 1)
            if abs(poly[0]) <= np.tan(np.radians(f["psi_max_deg"])):
                return poly
        # 더 짧으면 기울기는 못 믿으므로, 직전 기울기를 0으로 줄여 가며 옆 위치만 잼. 보던 라인을 이어서 볼 때만
        if self.prev is None or not self.prev.ok or xs.size < 10 or ys.mean() > 0.7:
            return None
        k = 0.8 * self.prev.center[0]
        return np.array([k, np.median(xs - k * ys)])

    def _track_side(self, score, guess):
        f = config.LANE_FIT
        xs, ys = self._points(score, guess, f["margin_wide"])
        poly = self._fit(xs, ys)
        if poly is None:
            return None, xs, ys
        xs, ys = self._points(score, poly, f["margin_tight"])         # 좁혀서 한 번 더
        poly2 = self._fit(xs, ys)
        return (poly2 if poly2 is not None else poly), xs, ys

    # ---------- 3) 전체 (+ 소실점으로 pitch 흔들림 보정) ----------
    def detect(self, frame):
        """한 프레임 처리. PITCH_COMP가 켜져 있으면, 두 테이프가 평행하다는 사실로 카메라 pitch 흔들림을 추정해
        H를 보정한 뒤 한 번 더 계산한다. (낮은 카메라는 0.3°만 흔들려도 2 m 앞 y가 수십 cm 틀어짐)"""
        pc = config.PITCH_COMP
        prev0 = self.prev
        res = self._detect_once(frame)
        if pc["enable"] and res.mode == "both" and config.LANE_FIT["degree"] == 1:
            vpv = self._vanishing_v(res)
            if vpv is not None and abs(vpv - self.v_h0) < pc["max_dv"]:
                new = (1 - pc["alpha"]) * self.dv + pc["alpha"] * (vpv - self.v_h0)
                if abs(new - self.dv) > 0.05:
                    old_dv, old_res, old_prev = self.dv, res, self.prev
                    self.dv = new
                    T = np.array([[1, 0, 0], [0, 1, -self.dv], [0, 0, 1]], np.float64)
                    self._set_H(self.H0 @ T)
                    self.prev = prev0
                    res = self._detect_once(frame)
                    # 자체 검증: 보정 후 측정 차선 폭이 실제 폭에서 더 멀어지면(우드락 휨 등) 보정을 버린다
                    W = config.LANE_WIDTH
                    if res.width is None or abs(res.width - W) > abs(old_res.width - W) + 0.005:
                        self.dv = old_dv
                        T = np.array([[1, 0, 0], [0, 1, -self.dv], [0, 0, 1]], np.float64)
                        self._set_H(self.H0 @ T)
                        self.prev, res = old_prev, old_res
        res.dv = self.dv
        return res

    def _vanishing_v(self, res):
        """검출한 두 테이프 직선을 원본 영상으로 되돌려 교점(소실점)의 세로 좌표를 구한다."""
        Hi = np.linalg.inv(self.H)
        lines = []
        if res.raw_left is None or res.raw_right is None:
            return None
        for poly in (res.raw_left, res.raw_right):                    # 평활 전 실제 검출선 (평활값은 강제로 평행이라 안 됨)
            p = [Hi @ np.array([np.polyval(poly, y), y, 1.0]) for y in (0.5, 2.0)]
            lines.append(np.cross(p[0], p[1]))
        vp = np.cross(lines[0], lines[1])
        if abs(vp[2]) < 1e-9:
            return None
        return float(vp[1] / vp[2])

    def _detect_once(self, frame):
        res = self._find(frame)
        if self._wrong_side(res):                                    # 이어서 보던 것이 반대쪽 테이프였음 → 처음부터 다시 찾음
            self.prev = None
            res = self._find(frame)
            if self._wrong_side(res):
                self.prev, res = None, LaneResult(bev=res.bev, mask=res.mask)
        return res

    def _wrong_side(self, res):
        """테이프 하나만 보고 정한 왼쪽/오른쪽이 흰 판의 위치와 반대인지 (실차: 왼쪽을 오른쪽으로 착각해 판 밖으로 나감)."""
        if res.mode not in ("left_only", "right_only"):
            return False
        left = res.mode == "left_only"
        p = res.pts_left if left else res.pts_right
        c = np.clip(np.round((p[:, 0] - self.b["x_min"]) / self.r).astype(int), 0, self.white.shape[1] - 1)
        rows = np.clip(np.round((self.b["y_max"] - p[:, 1]) / self.r).astype(int), 0, self.white.shape[0] - 1)
        return len(p) > 0 and np.mean(self.white[rows, c] * (1 if left else -1) < -0.5) > 0.5

    def _find(self, frame):
        bev, mask, score = self.features(frame)
        W = config.LANE_WIDTH
        if self.prev is not None and self.prev.ok:                   # 이전 결과 주변에서 찾기
            gl, gr = self.prev.left, self.prev.right
        else:
            gl, gr = self._init_guess(mask)
        L, xl, yl = self._track_side(score, gl)
        R, xr, yr = self._track_side(score, gr)

        res = LaneResult(n_left=len(xl), n_right=len(xr), bev=bev, mask=mask, raw_left=L, raw_right=R,
                         pts_left=np.stack([xl, yl], 1), pts_right=np.stack([xr, yr], 1))
        ysamp = np.linspace(self.b["y_min"], min(self.b["y_max"], 1.5), 8)
        if L is not None and R is not None:
            res.width = float(np.mean(np.polyval(R, ysamp) - np.polyval(L, ysamp)))
            fy = config.LANE_FIT.get("fit_y_max", 99)
            nl, nr = int((yl <= fy).sum()), int((yr <= fy).sum())       # 가까운 쪽 점 수 (먼 쪽만 보이면 휨 영향이 큼)
            mr = config.LANE_FIT["min_rows"]
            if abs(res.width - W) <= config.LANE_FIT["width_tol"] * W and (min(nl, nr) >= mr or max(nl, nr) < mr):
                res.mode = "both"
            elif nl >= nr:
                R = None
            else:
                L = None
        if res.mode != "both":
            if L is not None:
                R = L.copy(); R[-1] += W; res.mode = "left_only"
            elif R is not None:
                L = R.copy(); L[-1] -= W; res.mode = "right_only"
            else:
                self.prev = None
                return res

        center = (L + R) / 2
        a = config.LANE_FIT["smooth"]
        if self.prev is not None and self.prev.ok and a > 0:
            center = a * self.prev.center + (1 - a) * center
            L = center.copy(); L[-1] -= W / 2                         # 다음 프레임 탐색 기준도 평활값으로
            R = center.copy(); R[-1] += W / 2
        res.left, res.right, res.center, res.ok = L, R, center, True
        deg = config.LANE_FIT["degree"]
        res.psi = float(np.arctan(np.polyval(np.polyder(center), 0.0))) if deg >= 1 else 0.0
        res.e = float(-np.polyval(center, 0.0) * np.cos(res.psi))
        self.prev = res
        return res

    def _init_guess(self, mask):
        """BEV 전체의 빨간 픽셀로 '폭 W만큼 떨어진 평행한 두 직선' x = ±W/2 + s + k·y 를 찾는다 (s: 이동, k: 기울기).
        로봇이 차선 중앙에서 크게 벗어나 있거나 차선에 대해 ψ 한계(±10°)까지 틀어져 있어도 첫 프레임에 잡힌다."""
        deg = config.LANE_FIT["degree"]
        rr, cc = np.nonzero(mask)
        W = config.LANE_WIDTH
        if len(rr) < 10:
            k_best, s_best = 0.0, 0.0
        else:
            xs, ys, side = self.col_x[cc], self.row_y[rr], self.white[rr, cc]
            nb = len(self.col_x)
            best = (-1.0, 0.0, 0.0)
            reach = config.LANE_FIT["side_reach"]
            shifts = np.arange(-reach, reach + 1e-9, self.r)
            kmax = np.tan(np.radians(config.LANE_FIT.get("psi_max_deg", 20) + 3))
            for k in np.arange(-kmax, kmax + 1e-9, 0.01):            # 기울기 tan(±(ψ한계 + 3°))
                col = np.round((xs - k * ys - self.b["x_min"]) / self.r).astype(int)      # 기울기만큼 펴서 세로선으로
                sc = -0.01 * np.abs(shifts)                           # 비기면 차선 가운데에 가까운 쪽
                for x0, use in ((-W / 2, side > -0.5), (W / 2, side < 0.5)):       # 흰 판이 반대쪽에 있는 점은 뺌
                    ok = use & (col >= 0) & (col < nb)
                    hist = np.convolve(np.bincount(col[ok], minlength=nb), np.ones(self.kw + 2), "same")
                    i = np.round((x0 + shifts - self.b["x_min"]) / self.r).astype(int)
                    sc = sc + np.where((i >= 0) & (i < nb), hist[np.clip(i, 0, nb - 1)], 0)
                m = int(np.argmax(sc))
                if sc[m] > best[0]:
                    best = (sc[m], k, shifts[m])
            _, k_best, s_best = best
        out = []
        for x0 in (-W / 2 + s_best, W / 2 + s_best):
            p = np.zeros(deg + 1); p[-1] = x0
            if deg >= 1:
                p[-2] = k_best
            out.append(p)
        return out

# ---------- 디버그 그리기 ----------
def _poly_pts(poly, b):
    ys = np.linspace(b["y_min"], b["y_max"], 40)
    return np.stack([(np.polyval(poly, ys) - b["x_min"]) / b["res"], (b["y_max"] - ys) / b["res"]], 1).astype(np.int32)


def draw_bev(res, b=config.BEV):
    if res.bev is None:
        return None
    vis = res.bev.copy()
    if res.mask is not None:
        vis[res.mask > 0] = (0.5 * vis[res.mask > 0] + (0, 128, 0)).astype(np.uint8)   # 빨간 테이프 마스크 = 초록 덧칠
    r = b["res"]
    for pts, col in ((res.pts_left, (255, 120, 0)), (res.pts_right, (0, 200, 255))):
        if pts is not None:
            for x, y in pts:
                cv2.circle(vis, (int((x - b["x_min"]) / r), int((b["y_max"] - y) / r)), 1, col, -1)
    if res.ok:
        for poly, col in ((res.left, (255, 0, 255)), (res.right, (255, 0, 255)), (res.center, (0, 0, 255))):
            cv2.polylines(vis, [_poly_pts(poly, b)], False, col, 1)
    c0 = int((0 - b["x_min"]) / r)
    cv2.line(vis, (c0, vis.shape[0] - 12), (c0, vis.shape[0]), (0, 255, 0), 2)   # 로봇 위치 x_v = 0
    return vis


def draw_on_image(frame, res, H, *, lane_debug=False):
    if not res.ok:
        return frame
    Hinv = np.linalg.inv(H)
    ys = np.linspace(config.BEV["y_min"], config.BEV["y_max"], 30)
    for poly, col in ((res.left, (255, 0, 255)), (res.right, (255, 0, 255)), (res.center, (0, 0, 255))):
        w = np.stack([np.polyval(poly, ys), ys], 1).reshape(-1, 1, 2)
        p = cv2.perspectiveTransform(w, Hinv).reshape(-1, 2).astype(np.int32)
        cv2.polylines(frame, [p], False, col, 2)
    if lane_debug:
        # 폭 검사에서 제외된 후보도 표시하되, 점이 있는 거리 구간으로 제한한다.
        for poly, pts in ((res.raw_left, res.pts_left), (res.raw_right, res.pts_right)):
            if poly is None or pts is None or not len(pts):
                continue
            depths = np.linspace(pts[:, 1].min(), pts[:, 1].max(), 64)
            xy = np.column_stack((np.polyval(poly, depths), depths))
            pixels = cv2.perspectiveTransform(xy.reshape(-1, 1, 2), Hinv).reshape(-1, 2)
            for a, b in zip(pixels[::2], pixels[1::2]):
                cv2.line(frame, tuple(a.astype(int)), tuple(b.astype(int)), (255, 255, 0), 2)
    return frame


def lane_debug_text(lane):
    """평활 및 폭 검사 전의 후보 간격과 설정값을 비교한다."""
    raw = "--" if lane.width is None else f"{100 * lane.width:.1f}"
    return f"{lane.mode}  raw={raw} cm  ref={100 * config.LANE_WIDTH:.1f} cm"


# ====================================================================================================
# 좌표 변환
# ====================================================================================================
def img_to_vehicle(H, u, v):
    p = cv2.perspectiveTransform(np.array([[[u, v]]], np.float64), H)[0, 0]
    return float(p[0]), float(p[1])


def vehicle_to_img(H, xv, yv):
    p = cv2.perspectiveTransform(np.array([[[xv, yv]]], np.float64), np.linalg.inv(H))[0, 0]
    return float(p[0]), float(p[1])


def vehicle_to_lane(xv, yv, lane, last_e=None):
    """로봇 좌표 → 차선 좌표. x = 차선 중앙선까지 수직 거리(오른쪽 +), y = 차선 방향으로 잰 로봇부터의 거리.
    로봇이 차선과 나란하면(ψ = 0) x = x_v − c(y_v), y = y_v 와 같다."""
    if lane is not None and lane.ok:
        c, s = np.cos(lane.psi), np.sin(lane.psi)
        return (xv - lane.c(yv)) * c, xv * s + yv * c
    if last_e is not None:
        return xv + last_e, yv
    return None, yv


def lane_to_vehicle(x, y, lane, last_e=None):
    if lane is not None and lane.ok:
        c, s = np.cos(lane.psi), np.sin(lane.psi)
        c0 = lane.c(0.0)
        a = x + c0 * c
        return c * a + s * y, -s * a + c * y
    if last_e is not None:
        return x - last_e, y
    return None, y


def image_to_lane(H, u, v, lane, last_e=None):
    xv, yv = img_to_vehicle(H, u, v)
    x, y = vehicle_to_lane(xv, yv, lane, last_e)
    return dict(u=u, v=v, xv=xv, yv=yv, x=x, y=y)


# ====================================================================================================
# 작업자 추적
# ====================================================================================================
class KalmanTrack:
    def __init__(self, x, y, q_acc=1.0, r_x=(0.03, 0.02), r_y=(0.05, 0.06), gate_chi2=13.8, max_lost=1.5,
                 v_max=2.5, reinit_after=3, **_):
        self.q, self.r_x, self.r_y = q_acc, r_x, r_y
        self.gate, self.max_lost, self.v_max, self.reinit_after = gate_chi2, max_lost, v_max, reinit_after
        self._init(x, y)
        self.last_meas = None
        self.updated = True

    def _R(self, y):
        y = max(0.2, abs(y))
        sx = self.r_x[0] + self.r_x[1] * y
        sy = self.r_y[0] + self.r_y[1] * y * y
        return np.diag([sx * sx, sy * sy])

    def _init(self, x, y):
        R = self._R(y)
        self.x = np.array([x, y, 0, 0], float)
        self.P = np.diag([R[0, 0], R[1, 1], 0.5, 0.5])
        self.lost, self.rejects = 0.0, 0

    @property
    def alive(self):
        return self.lost <= self.max_lost

    def predict(self, dt):
        F = np.array([[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]], float)
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * self.q ** 2
        self.lost += dt
        self.updated = False

    def mahalanobis(self, x, y):
        Hm = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], float)
        innov = np.array([x, y]) - Hm @ self.x
        S = Hm @ self.P @ Hm.T + self._R(y)
        return float(innov @ np.linalg.solve(S, innov))

    def update(self, x, y):
        Hm = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], float)
        innov = np.array([x, y]) - Hm @ self.x
        S = Hm @ self.P @ Hm.T + self._R(y)
        if innov @ np.linalg.solve(S, innov) > self.gate:
            self.rejects += 1
            if self.rejects >= self.reinit_after:
                self._init(x, y)
                self.updated = True
            return
        K = self.P @ Hm.T @ np.linalg.inv(S)
        self.x = self.x + K @ innov
        self.P = (np.eye(4) - K @ Hm) @ self.P
        v = np.hypot(self.x[2], self.x[3])
        if v > self.v_max:
            self.x[2:] *= self.v_max / v
        self.lost, self.rejects = 0.0, 0
        self.updated = True

    def state(self):
        return dict(x=float(self.x[0]), y=float(self.x[1]), vx=float(self.x[2]), vy=float(self.x[3]), lost=self.lost)


class MultiTracker:
    def __init__(self, assoc_dist=0.8, **params):
        self.params = params
        self.assoc_dist = assoc_dist
        self.tracks = {}                     # id -> KalmanTrack
        self._ids = itertools.count(1000)    # 우리 쪽에서 새로 붙이는 id (tracing id와 안 겹치게 큰 수)

    def predict(self, dt):
        for t in self.tracks.values():
            t.predict(dt)
        self.tracks = {k: t for k, t in self.tracks.items() if t.alive}

    def update(self, meas):
        """meas: [{'id': tracing id 또는 None, 'x':.., 'y':.., ...}, ...] → 각 meas에 'tid'(최종 트랙 id)를 채워 돌려줌"""
        free = set(self.tracks)
        out = []
        # 1) tracing id가 있는 것은 그 id로
        for m in meas:
            tid = m.get("id")
            if tid is None:
                continue
            if tid in self.tracks:
                self.tracks[tid].update(m["x"], m["y"])
            else:
                self.tracks[tid] = KalmanTrack(m["x"], m["y"], **self.params)
            free.discard(tid)
            m["tid"] = tid
            out.append(m)
        # 2) id가 없는 것은 가장 가까운 남은 트랙(마할라노비스 게이트 + 거리 한계)에 붙임
        for m in (m for m in meas if m.get("id") is None):
            best, bd = None, None
            for tid in free:
                t = self.tracks[tid]
                d = np.hypot(t.x[0] - m["x"], t.x[1] - m["y"])
                if d < self.assoc_dist and (bd is None or d < bd):
                    best, bd = tid, d
            if best is None:
                best = next(self._ids)
                self.tracks[best] = KalmanTrack(m["x"], m["y"], **self.params)
            else:
                self.tracks[best].update(m["x"], m["y"])
                free.discard(best)
            m["tid"] = best
            out.append(m)
        return out


# ====================================================================================================
# 메인 API: tracing 박스 + 프레임 → 차선 기준 좌표
# ====================================================================================================
@dataclass
class Detection:
    x1: float
    y1: float
    x2: float
    y2: float
    score: float = 1.0
    cls: int = 0
    track_id: int = None

    def foot(self):
        """발이 바닥에 닿는 점 = 박스 아래 중앙 (u, v)"""
        return (self.x1 + self.x2) / 2, self.y2

    @staticmethod
    def from_any(d):
        if isinstance(d, Detection):
            return d
        if isinstance(d, dict):
            b = d.get("bbox", d.get("xyxy", d.get("box")))
            tid = d.get("id", d.get("track_id"))
            return Detection(*map(float, b[:4]), float(d.get("score", d.get("conf", 1.0))),
                             int(d.get("cls", d.get("class", 0))), None if tid is None else int(tid))
        d = list(d)
        tid = d[6] if len(d) > 6 and d[6] is not None else None
        return Detection(*map(float, d[:4]), float(d[4]) if len(d) > 4 else 1.0,
                         int(d[5]) if len(d) > 5 else 0, None if tid is None else int(tid))


def from_ultralytics(result):
    """ultralytics YOLO 결과 한 장(results[0])을 Detection 리스트로. model.track()을 쓰면 id도 같이 옴."""
    b = result.boxes
    xyxy = b.xyxy.cpu().numpy()
    conf = b.conf.cpu().numpy()
    cls = b.cls.cpu().numpy().astype(int)
    ids = b.id.cpu().numpy().astype(int) if getattr(b, "id", None) is not None else [None] * len(xyxy)
    return [Detection(*map(float, xyxy[i]), float(conf[i]), int(cls[i]), ids[i]) for i in range(len(xyxy))]


@dataclass
class Worker:
    id: int
    x: float              # 정면 거리 [m] (로봇 0, 차선 방향 전방 +)
    y: float              # 횡 거리 [m] (차선 중앙 0, 왼쪽 +)
    vx: float             # 전방 속도 [m/s]
    vy: float             # 횡 속도 [m/s] (왼쪽 +)
    src: str              # "meas" = 이번 프레임 탐지로 갱신, "pred" = 예측만
    in_lane: bool
    x_robot: float = None # 순수 로봇 좌표: 로봇 정면 [m]
    y_robot: float = None #                로봇 왼쪽 + [m]
    u: float = None       # 이번 프레임 발 위치 픽셀 (meas일 때)
    v: float = None
    score: float = None


@dataclass
class CoordinateResult:
    t: float
    robot: dict           # {"ok", "y" (차선 중앙 기준 로봇 횡위치, 왼쪽 +), "psi_deg" (왼쪽 +), "lane_width", "lane_mode", "pitch_dv_px"}
    workers: list
    primary: Worker = None
    lane: LaneResult = field(default=None, repr=False)

    def to_dict(self):
        r = lambda v: None if v is None else round(float(v), 3)
        w2d = lambda w: None if w is None else {k: (r(v) if isinstance(v, float) else v) for k, v in asdict(w).items()}
        return {"t": r(self.t), "robot": {k: (r(v) if isinstance(v, float) else v) for k, v in self.robot.items()},
                "primary": w2d(self.primary), "workers": [w2d(w) for w in self.workers]}


class CoordinateProcessor:
    REAR_X = 0.16    # 전방 카메라에서 후면 카메라까지 앞뒤 거리 [m] (임시값 — 로봇에서 재서 고칠 것)

    def __init__(self, calib=None, H=None, img_size=None, mq=None, rear=False):
        self.mq = mq                         # 넘기면 process()마다 좌표를 ZeroMQ로 보냄
        self.rear = rear                     # 후면 카메라면 True → LANE, WORKERS 대신 REAR_WORKERS를 보냄
        self.to_worker = np.eye(3)           # 바닥 위치 → 작업자 위치 (따로 없으면 그대로)
        if H is None:
            H, img_size = load_calib(calib)
            d = np.load(calib or config.CALIB_FILE)
            if "H_worker" in d:              # 작업자 발 높이용 행렬이 따로 있는 파일 (calib_rear.npz)
                self.to_worker = d["H_worker"] @ np.linalg.inv(H)
        self.img_size = tuple(img_size)
        self.lane_det = LaneDetector(H, self.img_size)
        self.tracks = MultiTracker(**config.TRACK)
        self.last_t = None
        self.last_e = None

    @property
    def H(self):
        """지금 쓰는(pitch 보정된) 호모그래피 — 그림 그릴 때 사용"""
        return self.lane_det.H

    def process(self, frame, detections=None, t=None):
        t = time.monotonic() if t is None else float(t)
        dt = 1 / 15 if self.last_t is None else float(np.clip(t - self.last_t, 1e-3, 0.5))
        self.last_t = t

        # 캘리브레이션 해상도와 다르면 맞춤 (박스 좌표도 같은 비율로)
        fh, fw = frame.shape[:2]
        sx, sy = self.img_size[0] / fw, self.img_size[1] / fh
        if (fw, fh) != self.img_size:
            frame = cv2.resize(frame, self.img_size)

        lane = self.lane_det.detect(frame)
        if lane.ok:
            self.last_e = lane.e
        self.tracks.predict(dt)

        meas_by_tid = {}
        if detections is not None:
            p = config.INPUT
            meas = []
            for d in map(Detection.from_any, detections):
                if p["person_classes"] is not None and d.cls not in p["person_classes"]:
                    continue
                if d.score < p["min_score"] or (d.y2 - d.y1) * sy < p["min_box_h"]:
                    continue
                u, v = d.foot()
                u, v = u * sx, v * sy
                if v >= self.img_size[1] - 1 - p["edge_margin"]:      # 발이 화면 아래로 잘림 → 바닥 좌표 못 믿음
                    continue
                m = image_to_lane(self.to_worker @ self.H, u, v, lane, self.last_e)
                if m["x"] is None or m["yv"] <= 0.05:
                    continue
                m.update(id=d.track_id, score=d.score)
                meas.append(m)
            for m in self.tracks.update(meas):
                meas_by_tid[m["tid"]] = m

        half = config.LANE_WIDTH / 2 + config.PRIMARY["lane_margin"]
        workers = []
        for tid, trk in self.tracks.tracks.items():
            s = trk.state()                      # 내부: x = 가로(오른쪽 +), y = 앞
            m = meas_by_tid.get(tid) if trk.updated else None
            xv, yv = lane_to_vehicle(s["x"], s["y"], lane, self.last_e)
            workers.append(Worker(id=int(tid), x=s["y"], y=-s["x"], vx=s["vy"], vy=-s["vx"],      # → 출력 규약 (x 정면, y 왼쪽 +)
                                  src="meas" if m else "pred", in_lane=bool(abs(s["x"]) < half),
                                  x_robot=yv, y_robot=None if xv is None else -xv,
                                  u=m["u"] if m else None, v=m["v"] if m else None, score=m["score"] if m else None))
        ahead = [w for w in workers if w.in_lane and w.x > -1.0]
        primary = min(ahead, key=lambda w: w.x) if ahead else (min(workers, key=lambda w: np.hypot(w.x, w.y)) if workers else None)
        robot = {"ok": lane.ok, "y": None if lane.e is None else -lane.e,
                 "psi_deg": None if lane.psi is None else float(np.degrees(lane.psi)),
                 "lane_width": lane.width, "lane_mode": lane.mode, "pitch_dv_px": float(self.lane_det.dv)}
        if self.mq is not None:
            self._send(robot, workers if detections is not None else None)
        return CoordinateResult(t=t, robot=robot, workers=workers, primary=primary, lane=lane)

    def _send(self, robot, workers):
        """perception.lane은 매 화면, perception.workers는 사람을 새로 찾은 화면에서만 보냄 (workers None = 새로 안 찾음)."""
        from communication.interface import send
        from communication.topics import LANE, REAR_WORKERS, WORKERS
        if self.rear:                        # 뒤를 보므로 앞뒤와 좌우가 모두 반대
            if workers is not None:
                send(self.mq, REAR_WORKERS, lane_detected=bool(robot["ok"]),
                     workers=[dict(id=w.id, x=-float(w.x) - self.REAR_X, y=-float(w.y)) for w in workers if w.src == "meas"])
            return
        y = float(robot["y"]) if robot["ok"] and robot["y"] is not None else None
        send(self.mq, LANE, robot_y=y, robot_d=None if y is None else config.LANE_WIDTH / 2 - y,      # 왼쪽 테이프까지
             lane_detected=y is not None)
        if workers is not None:              # 이번 화면에 실제로 보인 사람만 (예측만 한 사람은 뺌)
            send(self.mq, WORKERS, workers=[dict(id=w.id, x=float(w.x), y=float(w.y)) for w in workers if w.src == "meas"])


# ====================================================================================================
# 카메라 (단독 실행 명령용)
# ====================================================================================================
class Camera:
    def __init__(self, source=0, width=640, height=480):
        self.picam = None
        self.cap = None
        self.still = None
        if source == "picam":
            from picamera2 import Picamera2  # 라즈베리파이에서만 필요
            self.picam = Picamera2()
            cfg = self.picam.create_preview_configuration(main={"size": (width, height), "format": "RGB888"})
            self.picam.configure(cfg)
            self.picam.start()
            # 노출/화이트밸런스를 고정하면 빨간 테이프 색 임계값이 안정적 (필요하면 값 조정)
            # self.picam.set_controls({"AeEnable": False, "AwbEnable": False, "ExposureTime": 8000})
        elif isinstance(source, str) and source.lower().endswith((".png", ".jpg", ".jpeg", ".bmp")):
            self.still = cv2.imread(source)
            if self.still is None:
                raise FileNotFoundError(source)
        else:
            src = int(source) if isinstance(source, str) and source.isdigit() else source
            self.cap = cv2.VideoCapture(src)
            if isinstance(src, int):
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            if not self.cap.isOpened():
                raise RuntimeError(f"카메라를 열 수 없음: {source}")

    def read(self):
        """BGR 프레임 반환, 끝나면 None."""
        if self.still is not None:
            return self.still.copy()
        if self.picam is not None:
            rgb = self.picam.capture_array()
            return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        ok, frame = self.cap.read()
        return frame if ok else None

    def release(self):
        if self.cap is not None:
            self.cap.release()
        if self.picam is not None:
            self.picam.stop()


# ====================================================================================================
# 명령: calibrate (4점 클릭 캘리브레이션 — 로봇이 차선 중앙·나란하지 않아도 됨)
# ====================================================================================================
_ORDER = ["L-near", "R-near", "R-far", "L-far"]   # 왼쪽-가까운, 오른쪽-가까운, 오른쪽-먼, 왼쪽-먼


def vehicle_H_from_lane_H(H_lane, img_size):
    """차선 좌표 기준 H(이미지 → 차선 x·y)를 로봇 좌표 기준 H(이미지 → x_v·y_v)로 바꾼다.
    영상 가운데 세로줄(u = 폭/2)은 바닥에서 카메라 광축 방향 직선이다. 그 방향에서 카메라 장착 각도
    (CAMERA["mount_yaw_deg"])를 빼면 로봇 yaw ψ, 카메라 위치(y = 0)에서의 x가 로봇 횡위치 e 이다.
    (주점 = 영상 중앙, roll ≈ 0 가정)"""
    w, h = img_size
    pt = lambda u, v: (lambda p: p[:2] / p[2])(H_lane @ np.array([u, v, 1.0]))
    a, b = pt(w / 2, h - 10), pt(w / 2, h * 0.62)
    d = (b - a) / np.linalg.norm(b - a)
    psi = float(np.arctan2(-d[0], d[1]))                 # 카메라 광축 방향 (왼쪽으로 틀면 +)
    psi -= np.radians(config.CAMERA.get("mount_yaw_deg", 0.0))   # 카메라 장착 각도를 빼면 로봇 정면 방향
    e = float(a[0] - a[1] * d[0] / d[1])                 # 정면 직선이 y = 0 을 지나는 x
    c, s_ = np.cos(psi), np.sin(psi)
    # 차선 좌표 → 로봇 좌표: x_v = c(x−e) + s y,  y_v = −s(x−e) + c y
    T = np.array([[c, s_, -c * e], [-s_, c, s_ * e], [0, 0, 1.0]])
    Hv = T @ H_lane
    return Hv / Hv[2, 2], e, psi


def calibrate_from_clicks(img_pts, y1, y2, img_size, aligned=False):
    """img_pts: 빨간 테이프 '바깥쪽 끝' 위 4점 (왼-가까운, 오-가까운, 오-먼, 왼-먼), y1·y2: 카메라에서 정면 거리 [m] (명령의 --x1·--x2)
    → (로봇 좌표 H, 그때 로봇 e, ψ)"""
    lane_pts = [(-OUTER_X, y1), (OUTER_X, y1), (OUTER_X, y2), (-OUTER_X, y2)]
    H_lane = compute_homography(img_pts, lane_pts)
    if aligned:
        return H_lane, 0.0, 0.0
    return vehicle_H_from_lane_H(H_lane, img_size)


def preview_bev(frame, H):
    M, size = bev_matrix(H)
    bev = cv2.warpPerspective(frame, M, size)
    r, b = config.BEV["res"], config.BEV
    for x in np.arange(np.ceil(b["x_min"] * 10) / 10, b["x_max"], 0.1):      # 10 cm 격자
        c = int((x - b["x_min"]) / r)
        cv2.line(bev, (c, 0), (c, size[1]), (0, 0, 255) if abs(x) < 1e-6 else (80, 80, 80), 1)
    for y in np.arange(np.ceil(b["y_min"] * 2) / 2, b["y_max"], 0.5):        # 50 cm 격자
        rr = int((b["y_max"] - y) / r)
        cv2.line(bev, (0, rr), (size[0], rr), (80, 80, 80), 1)
        cv2.putText(bev, f"{y:.1f}m", (2, rr - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)
    return bev


def cmd_calibrate(argv=None):
    ap = argparse.ArgumentParser(prog="coordinate.py calibrate", description=(
        "빨간 테이프 바깥쪽 끝 4점을 왼-가까운 → 오-가까운 → 오-먼 → 왼-먼 순서로 클릭. "
        "x1·x2 = 카메라에서 그 점들까지 정면 거리[m]. 로봇이 차선 중앙·나란하지 않아도 자동으로 보정."))
    ap.add_argument("--source", default=str(config.CAMERA["source"]))
    ap.add_argument("--x1", "--y1", dest="y1", type=float, default=0.75, help="가까운 두 점까지 정면 거리 x [m]")
    ap.add_argument("--x2", "--y2", dest="y2", type=float, default=1.65, help="먼 두 점까지 정면 거리 x [m] (예: 우드락 끝)")
    ap.add_argument("--points", default=None, help='화면 없이: "u,v u,v u,v u,v" (클릭 순서와 같음)')
    ap.add_argument("--aligned", action="store_true", help="로봇이 차선 중앙에 나란히 있다고 보고 자세 보정 안 함")
    ap.add_argument("--out", default=config.CALIB_FILE)   # 기본: 이 파일 옆 calib_front.npz
    a = ap.parse_args(argv)

    cam = Camera(a.source, config.CAMERA["width"], config.CAMERA["height"])

    def solve(pts, size):
        H, e, psi = calibrate_from_clicks(pts, a.y1, a.y2, size, a.aligned)
        print(f"캘리브레이션 때 로봇: 횡위치 e = {e:+.3f} m, yaw ψ = {np.degrees(psi):+.2f}° (참고용)")
        return H

    if a.points:                                   # 화면 없는 라즈베리파이에서
        frame = cam.read()
        pts = [tuple(map(float, p.split(","))) for p in a.points.split()]
        H = solve(pts, (frame.shape[1], frame.shape[0]))
        save_calib(a.out, H, (frame.shape[1], frame.shape[0]))
        cv2.imwrite(os.path.splitext(a.out)[0] + "_bev.png", preview_bev(frame, H))
        print("저장:", a.out)
        cam.release()
        return

    img_pts, frozen, H = [], None, None

    def on_mouse(ev, x, y, *_):
        nonlocal H
        if ev != cv2.EVENT_LBUTTONDOWN or frozen is None or len(img_pts) >= 4:
            return
        img_pts.append((x, y))
        if len(img_pts) == 4:
            H = solve(img_pts, (frozen.shape[1], frozen.shape[0]))

    cv2.namedWindow("calib")
    cv2.setMouseCallback("calib", on_mouse)
    while True:
        frame = frozen if frozen is not None else cam.read()
        if frame is None:
            break
        view = frame.copy()
        for i, (x, y) in enumerate(img_pts):
            cv2.circle(view, (x, y), 5, (0, 0, 255), -1)
            cv2.putText(view, str(i + 1), (x + 6, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        msg = "SPACE: freeze" if frozen is None else (
            f"click {len(img_pts) + 1}: {_ORDER[len(img_pts)]} (tape OUTER edge)" if H is None else "s: save  r: redo")
        cv2.putText(view, msg, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow("calib", view)
        if H is not None:
            cv2.imshow("bev preview (tapes should be straight & parallel)", preview_bev(frame, H))
        k = cv2.waitKey(30) & 0xFF
        if k == ord(" "):
            frozen = None if frozen is not None else frame.copy()
        elif k == ord("r"):
            img_pts.clear(); H = None
        elif k == ord("s") and H is not None:
            save_calib(a.out, H, (frame.shape[1], frame.shape[0]))
            print("저장:", a.out)
        elif k == ord("q"):
            break
    cam.release()
    _close_windows()


# ====================================================================================================
# 명령: tune (빨간 테이프 색 맞추기)
# ====================================================================================================
_KEYS = [("h_lo", 179), ("h_hi", 179), ("s_min", 255), ("v_min", 255), ("v_max", 255)]


def cmd_tune(argv=None):
    ap = argparse.ArgumentParser(prog="coordinate.py tune")
    ap.add_argument("--source", default=str(config.CAMERA["source"]))
    a = ap.parse_args(argv)
    cam = Camera(a.source, config.CAMERA["width"], config.CAMERA["height"])
    cv2.namedWindow("tune")
    for k, mx in _KEYS:
        cv2.createTrackbar(k, "tune", config.TAPE_COLOR[k], mx, lambda *_: None)
    while True:
        frame = cam.read()
        if frame is None:
            break
        t = {k: cv2.getTrackbarPos(k, "tune") for k, _ in _KEYS}
        m = tape_mask_hsv(frame, t)
        vis = frame.copy()
        vis[m > 0] = (0, 255, 0)
        cv2.imshow("tune", np.hstack([frame, vis]))
        k = cv2.waitKey(30) & 0xFF
        if k == ord("p"):
            print("TAPE_COLOR =", dict(t, min_cover=config.TAPE_COLOR["min_cover"]))
        elif k == ord("q"):
            print("TAPE_COLOR =", dict(t, min_cover=config.TAPE_COLOR["min_cover"]))
            break
    cam.release()
    _close_windows()



# ====================================================================================================
# 간단 사용: 모듈 함수 하나로
# ====================================================================================================
_default_proc = None


def process(frame, detections=None, t=None, calib=None):
    """CoordinateProcessor를 하나 만들어 두고 계속 쓰는 간단 함수."""
    global _default_proc
    if _default_proc is None:
        _default_proc = CoordinateProcessor(calib)
    return _default_proc.process(frame, detections, t)


def reset():
    """추적·차선 상태 초기화 (예: 로봇을 다른 자리로 옮겼을 때)."""
    global _default_proc
    _default_proc = None


# ====================================================================================================
# 명령: run (카메라로 차선·좌표 확인, JSON 한 줄씩 출력)
# ====================================================================================================
def _load_tracing(spec):
    if not spec:
        return None
    mod, fn = spec.split(":")
    sys.path.insert(0, os.getcwd())
    return getattr(importlib.import_module(mod), fn)


def cmd_run(argv=None):
    ap = argparse.ArgumentParser(prog="coordinate.py run")
    ap.add_argument("--source", default=str(CAMERA["source"]))
    ap.add_argument("--calib", default=None)
    ap.add_argument("--tracing", default=None, help='"모듈:함수" (frame → 사람 박스 리스트). 없으면 차선만')
    ap.add_argument("--every", type=int, default=3, help="N 프레임마다 tracing 호출")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--lane-debug", action="store_true", help="--show 화면에 폭 검사 전 차선 후보와 평균 간격 표시")
    a = ap.parse_args(argv)
    proc = CoordinateProcessor(a.calib)
    cam = Camera(a.source, *proc.img_size)
    tracing = _load_tracing(a.tracing)
    n, dets = 0, []
    while True:
        frame = cam.read()
        if frame is None:
            break
        if (frame.shape[1], frame.shape[0]) != proc.img_size:
            frame = cv2.resize(frame, proc.img_size)
        new = None
        if tracing is not None and n % max(1, a.every) == 0:
            dets = new = tracing(frame)
        res = proc.process(frame, new if tracing is not None else None)
        print(json.dumps(res.to_dict(), ensure_ascii=False), flush=True)
        if a.show:
            vis = draw_on_image(frame.copy(), res.lane, proc.H, lane_debug=a.lane_debug)
            for d in map(Detection.from_any, dets or []):
                cv2.rectangle(vis, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), (255, 0, 255), 2)
            r = res.robot
            txt = f"robot y={r['y']:+.3f} psi={r['psi_deg']:+.1f} {r['lane_mode']}" if r["ok"] else "lane: none"
            cv2.putText(vis, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            if res.primary:
                p = res.primary
                cv2.putText(vis, f"worker #{p.id} x={p.x:.2f} y={p.y:+.2f} [{p.src}]", (8, 44),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 255), 2)
            if a.lane_debug:
                cv2.putText(vis, lane_debug_text(res.lane), (8, 68), cv2.FONT_HERSHEY_SIMPLEX,
                            0.55, (255, 255, 0), 2)
            cv2.imshow("coordinate", vis)
            b = draw_bev(res.lane)
            if b is not None:
                cv2.imshow("bev", cv2.resize(b, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST))
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        if cam.still is not None and not a.show:
            break
        n += 1
    cam.release()
    _close_windows()


if __name__ == "__main__" and not _IN_NOTEBOOK:
    cmds = {"calibrate": cmd_calibrate, "tune": cmd_tune, "run": cmd_run}
    if len(sys.argv) < 2 or sys.argv[1] not in cmds:
        print("사용법: python coordinate.py {calibrate|tune|run} [옵션]   (자세한 옵션: ... -h)")
        sys.exit(1)
    cmds[sys.argv[1]](sys.argv[2:])