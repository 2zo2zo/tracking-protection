"""가상 카메라의 보정값: 영상의 점(px)을 바닥 위치(m)로 바꾸는 3x3 행렬 H.

실물은 바닥의 점을 클릭해서 구하지만, 가상 카메라는 위치와 각도를 정확히 알므로 계산한다.
팀의 coordinate.py가 읽는 calib.npz와 같은 형식이다: H, img_w, img_h.
후방에는 실물처럼 H_worker(작업자 받침 높이의 평면)도 있다. 가상 작업자는 받침이 없어 H와 같다.
후방은 실물 보정값처럼 바로 세운 1280x720 영상(config.yaml의 CAMERA: REAR_SIZE)이 기준이다.
"""
import io
import math
from pathlib import Path

import numpy as np

from config import load_config


def image_size(cfg, name):
    """보정값이 기준으로 삼는 영상의 (폭, 높이)."""
    c = cfg["CAMERA"]
    return tuple(c["REAR_SIZE"]) if name == "rear" else (c["WIDTH"], c["HEIGHT"])


def homography(cfg, name):
    """H @ (u, v, 1) = (오른쪽 m, 앞 m, 1). 로봇 정면 기준이다.

    카메라 바로 아래 바닥이 원점이고, 후방 카메라는 뒤쪽이 앞이다.
    """
    key, (w, h) = name.upper(), image_size(cfg, name)
    f = w / 2 / math.tan(math.radians(cfg[key + "_FOV_DEG"]) / 2)
    pitch, height = math.radians(cfg[key + "_CAM_PITCH_DEG"]), cfg[key + "_CAM_Z"]
    c, s, cx, cy = math.cos(pitch), math.sin(pitch), (w - 1) / 2, (h - 1) / 2
    H = np.array([[height, 0, -height * cx],
                  [0, height * s, height * (f * c - cy * s)],
                  [0, c, -f * s - cy * c]])
    roll = math.radians(cfg.get(key + "_CAM_ROLL_DEG", 0))      # 영상의 오른쪽이 위로 가면 +
    c, s = math.cos(roll), math.sin(roll)
    H = H @ np.array([[c, s, cx - c * cx - s * cy], [-s, c, cy + s * cx - c * cy], [0, 0, 1]])      # 영상 가운데를 중심으로 돌린다
    yaw = math.radians(cfg.get(key + "_CAM_YAW_DEG", 0))     # 왼쪽으로 틀어져 달린 각도
    c, s = math.cos(yaw), math.sin(yaw)
    H = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ H
    return H / H[2, 2]


def install():
    """이 프로그램이 calib.npz를 읽으면 가상 카메라의 보정값을 준다. 저장은 막는다 (로봇용 파일 보호)."""
    cfg = load_config()
    names, load, savez = cfg["SIM"]["PARTS"]["CALIB_FILES"], np.load, np.savez
    told = set()

    def camera_of(file):
        return names.get(Path(file).name) if isinstance(file, (str, Path)) else None

    def tell(text):
        if text not in told:
            told.add(text)
            print("[시뮬레이터] " + text, flush=True)

    def sim_load(file, *args, **kw):
        name = camera_of(file)
        if not name:
            return load(file, *args, **kw)
        tell(f"{Path(file).name} 대신 가상 {'전방' if name == 'front' else '후방'} 카메라의 보정값을 씁니다.")
        data = io.BytesIO()
        w, h = image_size(cfg, name)
        H = homography(cfg, name)
        savez(data, H=H, **({"H_worker": H} if name == "rear" else {}), img_w=w, img_h=h)
        data.seek(0)
        return load(data)

    def sim_savez(file, *args, **kw):
        if not camera_of(file):
            return savez(file, *args, **kw)
        tell(f"{Path(file).name}을(를) 저장하지 않았습니다. 로봇용 파일을 가상 카메라 값으로 덮어쓰지 않기 위해서입니다.")
    np.load, np.savez = sim_load, sim_savez
