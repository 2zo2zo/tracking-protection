"""화면의 한 점이 바닥의 어디인지 계산한다.

Ground: 카메라의 위치, 방향, 화각(config.yaml)으로 구한다. 가상 카메라용.
CalibGround: 실물에서 잰 보정값(npz의 H)으로 구한다. 실물 카메라용.
"""
import math
from pathlib import Path

import numpy as np

from config import blank_rows

ROOT = Path(__file__).resolve().parent.parent
HORIZON_MARGIN = 5      # px, 지평선에 이보다 가까운 점은 거리를 믿을 수 없어 버린다


def make_ground(cfg, camera, width, height, virtual):
    """이 카메라에 맞는 계산기. virtual이면 시뮬레이터의 가상 카메라다."""
    if not virtual and cfg["DETECTOR"][camera.upper() + "_CALIB"]:
        return CalibGround(cfg, camera, width, height)
    c = cfg["CAMERA"]
    return Ground(cfg, camera, width, height, blank_rows(c, camera) * height / c["HEIGHT"])


class CalibGround:
    """H @ (u, v, 1) = (오른쪽 m, 앞 m, 1). 앞은 전방이면 로봇 정면, 후방이면 로봇 뒤쪽이다.

    원점은 렌즈 바로 아래 바닥이다. 아니면 *_CALIB_LENS에 원점에서 본 렌즈의 (앞, 오른쪽)을 적는다.
    파일에 H_worker(작업자 받침 높이의 평면)가 있으면 사람은 그것으로 구한다.
    """

    def __init__(self, cfg, camera, width, height):
        name, label = camera.upper(), "전방" if camera == "front" else "후방"
        path = ROOT / cfg["DETECTOR"][name + "_CALIB"]
        try:
            with np.load(path) as f:
                size = int(f["img_w"]), int(f["img_h"])
                maps = {cls: np.array(f[key], float) for cls, key in ((None, "H"), ("person", "H_worker")) if key in f}
                maps[None]
        except (OSError, KeyError, ValueError) as e:
            raise RuntimeError(f"{label} 카메라 보정 파일을 읽을 수 없습니다: {path}\n({e})\n"
                               f"config.yaml의 DETECTOR: {name}_CALIB를 확인하세요.") from e
        if any(H.shape != (3, 3) or not np.isfinite(H).all() for H in maps.values()):
            raise RuntimeError(f"{label} 카메라 보정 파일의 H가 3x3 숫자 행렬이 아닙니다: {path}")
        self.x, self.side = cfg[name + "_CAM_X"], 1 if camera == "front" else -1
        self.lens = cfg["DETECTOR"].get(name + "_CALIB_LENS", (0.0, 0.0))
        # 받은 영상의 픽셀 -> 보정한 영상의 픽셀. 비율이 다르면 아래쪽에 붙인 영상이다 (camera의 upright)
        k = size[0] / width
        fit = np.array([[k, 0, 0], [0, k, size[1] - k * height], [0, 0, 1]])
        self.maps = {cls: self._scaled(H @ fit, width, height) for cls, H in maps.items()}

    @staticmethod
    def _scaled(H, width, height):
        below = H[2] @ (width / 2, height, 1)       # 영상 맨 아래는 바닥이다. 여기와 부호가 다르면 지평선 위
        return H * math.copysign(1, below) / math.hypot(*H[2, :2])     # 셋째 값 = 지평선에서 내려온 px

    def locate(self, u, v, cls=None):
        """픽셀 (u, v)에 보이는 바닥의 로봇 좌표 (x, y) m. 지평선 위면 None. cls = 그 자리에 선 물체의 종류."""
        right, ahead, below = (float(n) for n in self.maps.get(cls, self.maps[None]) @ (u, v, 1))
        if below < HORIZON_MARGIN:
            return None
        return self.x + self.side * (ahead / below - self.lens[0]), -self.side * (right / below - self.lens[1])


class Ground:
    def __init__(self, cfg, camera, width, height, blank=0):
        """blank = 영상 위쪽의 검은 줄 수. 렌즈의 가운데는 나머지 영상의 가운데다."""
        name = camera.upper()
        self.x, self.z = cfg[name + "_CAM_X"], cfg[name + "_CAM_Z"]
        self.side = 1 if camera == "front" else -1
        self.focal = width / 2 / math.tan(math.radians(cfg[name + "_FOV_DEG"] / 2))
        self.center = width / 2, (height + blank) / 2
        pitch = math.radians(cfg[name + "_CAM_PITCH_DEG"])      # 위로 들면 +
        self.c, self.s = math.cos(pitch), math.sin(pitch)
        roll = math.radians(cfg.get(name + "_CAM_ROLL_DEG", 0))     # 영상의 오른쪽이 위로 가면 +
        self.roll_c, self.roll_s = math.cos(roll), math.sin(roll)
        yaw = math.radians(cfg.get(name + "_CAM_YAW_DEG", 0))   # 왼쪽으로 틀어져 달렸으면 +
        self.yaw_c, self.yaw_s = math.cos(yaw), math.sin(yaw)

    def locate(self, u, v, cls=None):
        """픽셀 (u, v)에 보이는 바닥의 로봇 좌표 (x, y) m. 지평선 위면 None. 물체의 종류(cls)는 쓰지 않는다."""
        right, up = (u - self.center[0]) / self.focal, (self.center[1] - v) / self.focal
        right, up = right * self.roll_c - up * self.roll_s, right * self.roll_s + up * self.roll_c
        ahead, rise = self.c - up * self.s, self.s + up * self.c
        if rise > -0.01:
            return None
        k = self.z / -rise
        x, y = k * ahead, -k * right
        return (self.x + self.side * (x * self.yaw_c - y * self.yaw_s),
                self.side * (x * self.yaw_s + y * self.yaw_c))
