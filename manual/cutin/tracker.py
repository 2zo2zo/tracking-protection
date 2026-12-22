# 작업자 추적: 끼어들기 대상 id 고정 + 축별 칼만 필터 + 걸러내기 (카메라 x·y, 방호 중 초음파 y)

from .command import valid
from .config import (KF_Q_ACC, KF_CAM_R_LAT, KF_CAM_R_FWD, SIDE_NOISE, GATE_CAM, GATE_SIDE, KF_MAX_DT,
                     SIDE_OFFSET, GUARD_SIDE_D)
from .kalman import Kalman1D


def _id(worker_id):
    """추적 id로 쓸 수 있는 값만 (int, True/False 제외), 아니면 None."""
    return worker_id if isinstance(worker_id, int) and not isinstance(worker_id, bool) else None


class WorkerTracker:
    def __init__(self):
        self.target_id = None       # 끼어들기 시작 때 고정한 작업자 id
        self._kx = self._ky = None  # 칼만 필터 (x 앞, y 옆)
        self._t = None              # 마지막 프레임 시간 [s]

    def clear(self):
        """고정 id·필터 지움 (복귀·해제·끼어들기 시작 직전). 차선 유실 때는 부르지 않음."""
        self.target_id = None
        self._kx = self._ky = None

    @property
    def est(self):
        """추정값 (x, y, vx, vy) 또는 None."""
        if self._kx is None:
            return None
        return self._kx.p, self._ky.p, self._kx.v, self._ky.v

    def tick(self, t):
        """프레임 시간: 앞으로 갔을 때만 예측 (None·NaN·거꾸로 → 건너뜀), 너무 오래 비었으면 필터 지움."""
        if not valid(t):
            return
        if self._t is not None and t > self._t and self._kx is not None:
            dt = t - self._t
            if dt > KF_MAX_DT:                   # 예측을 못 믿음 → 카메라로 다시 시작
                self._kx = self._ky = None
            else:
                self._kx.predict(dt, KF_Q_ACC)
                self._ky.predict(dt, KF_Q_ACC)
        if self._t is None or t > self._t:
            self._t = t

    def check(self, cam, beside, robot_d, worker_x, worker_y, side_d, worker_id, tracking):
        """id 검사 → 추적 끊김 중 초음파 불신 → 걸러내기. 믿을 수 있는 (cam, beside) 반환.
        tracking = CUTIN·GUARD 중인지."""
        if cam and self.target_id is not None and _id(worker_id) != self.target_id:
            cam = False                          # 고정한 작업자가 아님 (id 없음 포함)
        if self._kx is None:
            if tracking:
                beside = False                   # 추적이 끊긴 동안 초음파는 누구인지 모름
            return cam, beside
        if cam:
            rx, ry = self._cam_r(worker_x)
            ex, sx = self._kx.innov(worker_x, rx)
            ey, sy = self._ky.innov(worker_y, ry)
            if ex * ex / sx + ey * ey / sy > GATE_CAM:
                cam = False
        if beside:
            e, S = self._ky.innov(self._side_y(robot_d, side_d), SIDE_NOISE ** 2)
            if e * e / S > GATE_SIDE:
                beside = False
        return cam, beside

    def update(self, cam, side_ok, robot_d, worker_x, worker_y, side_d, worker_id):
        """카메라 → x·y 갱신(필터 없으면 시작·id 고정), side_ok(방호 중 초음파) → y만 갱신."""
        if cam:
            rx, ry = self._cam_r(worker_x)
            if self._kx is None:
                self._kx, self._ky = Kalman1D(worker_x, rx), Kalman1D(worker_y, ry)
                self.target_id = _id(worker_id)
            else:
                self._kx.update(worker_x, rx)
                self._ky.update(worker_y, ry)
        if side_ok and self._ky is not None:
            self._ky.update(self._side_y(robot_d, side_d), SIDE_NOISE ** 2)

    @staticmethod
    def _cam_r(wx):
        """카메라 측정 분산 (앞 x, 옆 y)."""
        d = max(0.2, wx)
        return (KF_CAM_R_FWD[0] + KF_CAM_R_FWD[1] * d * d) ** 2, (KF_CAM_R_LAT[0] + KF_CAM_R_LAT[1] * d) ** 2

    @staticmethod
    def _side_y(robot_d, side_d):
        """초음파 거리로 본 작업자 y (목표 위치에서 초음파 = GUARD_SIDE_D인 관계)."""
        return -robot_d - side_d - (SIDE_OFFSET - GUARD_SIDE_D)
