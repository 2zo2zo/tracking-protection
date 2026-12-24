"""실물 전방 카메라의 보정값과 바닥 위치 계산."""
import math

import numpy as np
import pytest

from config import load_config
from detector.ground import ROOT, CalibGround, Ground, make_ground
from sim.board import parts_env


ORIGIN = 0.132, -0.012      # 렌즈 바로 아래에서 본 보정값의 원점 (앞, 왼쪽) m. 행렬에서 거꾸로 구한 추정값


@pytest.fixture
def cfg():
    return load_config()


@pytest.fixture
def H(cfg):
    with np.load(ROOT / cfg["DETECTOR"]["FRONT_CALIB"]) as f:
        return f["H"]


def spot(H, u, v):
    right, ahead, k = H @ (u, v, 1)
    return right / k, ahead / k


def test_robot_uses_calibration_and_sim_does_not(cfg):
    assert isinstance(make_ground(cfg, "front", 640, 480, virtual=False), CalibGround)
    for camera, virtual in (("front", True), ("rear", False), ("rear", True)):
        assert type(make_ground(cfg, camera, 640, 480, virtual)) is Ground
    assert parts_env({})["VIRTUAL_CAMERA"]      # 시뮬레이터가 켜는 프로그램


def test_calibrated_spot_is_from_robot_center(cfg, H):
    g = make_ground(cfg, "front", 640, 480, False)
    small = make_ground(cfg, "front", 320, 240, False)
    for u, v in ((320, 470), (50, 400), (600, 350)):
        right, ahead = spot(H, u, v)
        assert g.locate(u, v) == pytest.approx((cfg["FRONT_CAM_X"] + ahead, -right))
        assert small.locate(u / 2, v / 2) == pytest.approx(g.locate(u, v))


def test_calibrated_horizon(cfg):
    """지평선 위는 None이고, 아래에서는 위로 갈수록 멀어진다."""
    g = make_ground(cfg, "front", 640, 480, False)
    for u in (0, 320, 639):
        got = [g.locate(u, v) for v in range(479, -1, -1)]
        floor = [p for p in got if p]
        assert 300 < len(floor) < 400 and not any(got[len(floor):])
        far = [p[0] for p in floor]
        assert far == sorted(far) and far[0] > cfg["FRONT_CAM_X"]


@pytest.mark.parametrize("low, high, most", [(0.3, 1.2, 0.03), (1.2, 1.7, 0.06)])
def test_virtual_camera_is_close_to_real(cfg, low, high, most):
    """같은 픽셀을 가상 카메라 값과 실물 보정값으로 바꾼 바닥 위치의 차이. 보정값의 원점은 렌즈보다 앞이라 옮겨서 비교한다."""
    grounds = [make_ground(cfg, "front", 640, 480, virtual) for virtual in (True, False)]
    errors = []
    for v in range(100, 480, 2):
        for u in range(0, 640, 8):
            spots = [g.locate(u, v) for g in grounds]
            if not all(spots):
                continue
            spots[1] = spots[1][0] + ORIGIN[0], spots[1][1] + ORIGIN[1]
            if any(low <= x - cfg["FRONT_CAM_X"] <= high and abs(y) <= 0.45 for x, y in spots):
                errors.append(math.dist(*spots))
    assert len(errors) > 200 and max(errors) < most


def test_missing_or_broken_file_is_explained(cfg, tmp_path):
    cfg["DETECTOR"]["FRONT_CALIB"] = str(tmp_path / "none.npz")
    with pytest.raises(RuntimeError, match="보정 파일"):
        make_ground(cfg, "front", 640, 480, False)
    np.savez(tmp_path / "none.npz", H=np.eye(2), img_w=640, img_h=480)
    with pytest.raises(RuntimeError, match="3x3"):
        make_ground(cfg, "front", 640, 480, False)
