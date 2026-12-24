"""화면의 한 점이 바닥의 어디인지 계산한다.

Ground: 카메라의 위치, 방향, 화각(config.yaml)으로 구한다. 가상 카메라와 후방 카메라용.
CalibGround: 실물에서 잰 보정값(calib.npz의 H)으로 구한다. 실물 전방 카메라용.
"""
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
HORIZON_MARGIN = 5      # px, 지평선에 이보다 가까운 점은 거리를 믿을 수 없어 버린다


def make_ground(cfg, camera, width, height, virtual):
    """이 카메라에 맞는 계산기. virtual이면 시뮬레이터의 가상 카메라다."""
    path = cfg["DETECTOR"]["FRONT_CALIB"]
    if camera == "front" and not virtual and path:
        return CalibGround(cfg, ROOT / path, width, height)
    return Ground(cfg, camera, width, height)


class CalibGround:
    """H @ (u, v, 1) = (오른쪽 m, 앞 m, 1). 원점은 렌즈 바로 아래 바닥이고 앞은 로봇 정면이다."""

    def __init__(self, cfg, path, width, height):
        try:
            with np.load(path) as f:
                H, size = np.array(f["H"], float), (int(f["img_w"]), int(f["img_h"]))
        except (OSError, KeyError, ValueError) as e:
            raise RuntimeError(f"전방 카메라 보정 파일을 읽을 수 없습니다: {path}\n({e})\n"
                               "config.yaml의 DETECTOR: FRONT_CALIB를 확인하세요.") from e
        if H.shape != (3, 3) or not np.isfinite(H).all():
            raise RuntimeError(f"전방 카메라 보정 파일의 H가 3x3 숫자 행렬이 아닙니다: {path}")
        self.x = cfg["FRONT_CAM_X"]
        H = H @ np.diag([size[0] / width, size[1] / height, 1])      # 영상 크기가 달라도 맞게
        below = H[2] @ (width / 2, height, 1)       # 영상 맨 아래는 바닥이다. 여기와 부호가 다르면 지평선 위
        self.H = H * math.copysign(1, below) / math.hypot(*H[2, :2])     # 셋째 값 = 지평선에서 내려온 px

    def locate(self, u, v):
        """픽셀 (u, v)에 보이는 바닥의 로봇 좌표 (x, y) m. 지평선 위면 None."""
        right, ahead, below = (float(n) for n in self.H @ (u, v, 1))
        if below < HORIZON_MARGIN:
            return None
        return self.x + ahead / below, -right / below


class Ground:
    def __init__(self, cfg, camera, width, height):
        name = camera.upper()
        self.x, self.z = cfg[name + "_CAM_X"], cfg[name + "_CAM_Z"]
        self.side = 1 if camera == "front" else -1
        self.focal = width / 2 / math.tan(math.radians(cfg[name + "_FOV_DEG"] / 2))
        self.center = width / 2, height / 2
        pitch = math.radians(cfg[name + "_CAM_PITCH_DEG"])      # 위로 들면 +
        self.c, self.s = math.cos(pitch), math.sin(pitch)
        roll = math.radians(cfg.get(name + "_CAM_ROLL_DEG", 0))     # 영상의 오른쪽이 위로 가면 +
        self.roll_c, self.roll_s = math.cos(roll), math.sin(roll)
        yaw = math.radians(cfg.get(name + "_CAM_YAW_DEG", 0))   # 왼쪽으로 틀어져 달렸으면 +
        self.yaw_c, self.yaw_s = math.cos(yaw), math.sin(yaw)

    def locate(self, u, v):
        """픽셀 (u, v)에 보이는 바닥의 로봇 좌표 (x, y) m. 지평선 위면 None."""
        right, up = (u - self.center[0]) / self.focal, (self.center[1] - v) / self.focal
        right, up = right * self.roll_c - up * self.roll_s, right * self.roll_s + up * self.roll_c
        ahead, rise = self.c - up * self.s, self.s + up * self.c
        if rise > -0.01:
            return None
        k = self.z / -rise
        x, y = k * ahead, -k * right
        return (self.x + self.side * (x * self.yaw_c - y * self.yaw_s),
                self.side * (x * self.yaw_s + y * self.yaw_c))
