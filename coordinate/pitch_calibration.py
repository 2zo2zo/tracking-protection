"""전방 카메라 시작 시 좌우 빨간 테이프로 Pitch 보정량을 고정한다.

팀 저장소의 coordinate/coordinate.py 옆에 camera_pose.py와 함께 둔다.
초기화 예시 (프로젝트 루트에서 실행, 카메라를 여는 프로세스 한 곳에서만 호출)

    from coordinate.camera_pose import initialize_camera_pose
    from coordinate.coordinate import load_calib
    from coordinate.pitch_calibration import StartupProbe

    initialize_camera_pose()  # 팬 90°, 틸트 10°. 이후 카메라를 640×480으로 연다.
    probe = StartupProbe(*load_calib("manual/mode1_team/calib_pan90_tilt10.npz"))

기존 영상 루프에서 매 프레임 아래 순서로 처리한다.

    lane = probe.detect(frame)  # 원본 BGR 영상
    if not probe.locked:
        print(probe.progress)  # 이 구간에서는 정지 유지
        continue
    H_corrected = probe.H_corrected  # 카메라 투영점 기준 (오른쪽, 전방), m

차선은 반환된 lane을 사용한다. 고정 후에도 매 프레임 lane.ok를 확인한다.
작업자 발점도 같은 보정을 한 번만 적용한다. 기존 CalibGround를 사용한다면
초기화 직후 base_H = ground.H.copy()로 정규화된 행렬을 보관하고, 잠금 후
ground.H = probe.corrected_matrix(base_H)로 설정한다. 같은 전방 보정 파일과
같은 해상도를 사용해야 한다. 이미 보정된 행렬에 dv를 다시 적용하지 않는다.
서보를 움직였다면 정지 후 새 StartupProbe로 재수집한다. 원본 npz는 변경하지 않는다.
"""
from collections import deque

import cv2
import numpy as np

if __package__:
    from .coordinate import LaneDetector, LANE_WIDTH, TAPE_COLOR, tape_mask_hsv
else:
    from coordinate import LaneDetector, LANE_WIDTH, TAPE_COLOR, tape_mask_hsv


VP_GAP_PX = 10.0  # 추정 이동량과 적용값의 허용 차이
MAX_SHIFT_PX = 30.0  # 기준 소실점 대비 허용 이동량의 상한 (미만)


class TapeProbe(LaneDetector):
    """정지 측정 전용. 흰 판에 인접한 옅은 빨강도 후보로 사용한다."""

    def features(self, frame):
        bev, mask, _ = super().features(frame)
        faint = tape_mask_hsv(bev, dict(TAPE_COLOR, h_lo=166, h_hi=14, s_min=40, v_min=40))
        white = cv2.inRange(cv2.cvtColor(bev, cv2.COLOR_BGR2HSV), (0, 0, 125), (179, 65, 255))
        white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        faint[~self.valid | (cv2.dilate(white, np.ones((9, 9), np.uint8)) == 0)] = 0
        faint = cv2.morphologyEx(faint, cv2.MORPH_OPEN, np.ones((3, 1), np.uint8))
        mask = cv2.bitwise_or(mask, faint)
        return bev, mask, cv2.blur(mask.astype(np.float32) / 255., (self.kw, 1))

    def _track_side(self, score, guess):
        # 초기 H 오차가 큰 경우에도 실제 빨간 점을 찾고 좁은 범위로 다시 피팅한다.
        xs, ys = self._points(score, guess, .17)
        line = self._fit(xs, ys)
        if line is None:
            return None, xs, ys
        return super()._track_side(score, line)

    def detect(self, frame):
        result = super().detect(frame)
        # 폭 검사에서 탈락한 경우에만 두 실측선으로 소실점을 구해 한 번 재검증한다.
        if result.mode == "both" or result.width is None or self.dv != 0:
            return result
        vp = self._vanishing_v(result)
        if vp is None or not 0.05 < abs(vp - self.v_h0) < MAX_SHIFT_PX:
            return result
        self.dv = vp - self.v_h0
        self._set_H(self.H0 @ np.array([[1, 0, 0], [0, 1, -self.dv], [0, 0, 1]]))
        previous, self.prev = self.prev, None
        retry = self._detect_once(frame)
        if retry.mode == "both" and abs(retry.width - LANE_WIDTH) < abs(result.width - LANE_WIDTH):
            retry.dv = self.dv
            return retry
        self.dv = 0.
        self.prev = previous
        self._set_H(self.H0)
        return result


class StartupProbe(TapeProbe):
    """정지 상태에서만 보정량을 수집하고 확정 후에는 같은 H로 검출한다."""
    sample_count = 30

    def __init__(self, H, img_size):
        H = np.asarray(H, dtype=np.float64)
        if H.shape != (3, 3) or not np.isfinite(H).all() or np.linalg.matrix_rank(H) != 3:
            raise ValueError("전방 보정 행렬을 확인하세요.")
        super().__init__(H, tuple(img_size))
        self.samples = deque(maxlen=self.sample_count)
        self.locked = False
        self.rejected = 0
        self.progress = "COLLECT 0/30"

    @property
    def H_corrected(self):
        """고정된 차선 행렬의 복사본. 수집 중에는 None을 반환한다."""
        return self.H.copy() if self.locked else None

    def corrected_matrix(self, base_H):
        """같은 해상도의 정규화된 원본 행렬에도 확정된 세로 이동을 적용한다."""
        if not self.locked:
            raise RuntimeError("Pitch 보정 수집 중")
        return np.asarray(base_H, dtype=np.float64) @ np.array(
            [[1, 0, 0], [0, 1, -self.dv], [0, 0, 1]])

    def observe(self, sample):
        if self.locked:
            return
        self.samples.append(sample)
        self.progress = f"COLLECT {len(self.samples)}/{self.sample_count}"
        if len(self.samples) < self.sample_count:
            return
        values = np.asarray(self.samples)
        center = np.median(values)
        # 30개 중 24개 이상이 중앙값 ±2px에 모일 때만 고정한다.
        stable = values[np.abs(values - center) <= 2.]
        if len(stable) < 24:
            self.progress = f"UNSTABLE {len(stable)}/30 inliers"
            return
        self.dv = float(np.median(stable))
        self._set_H(self.H0 @ np.array([[1, 0, 0], [0, 1, -self.dv], [0, 0, 1]]))
        self.prev = None
        self.locked = True
        self.progress = f"LOCKED {len(stable)}/30 inliers"
        print(f"{self.progress} dv={self.dv:+.2f}px", flush=True)

    def detect(self, frame):
        if frame is None or frame.shape != (self.img_size[1], self.img_size[0], 3):
            raise ValueError(f"전방 BGR 프레임 크기 확인 필요 {self.img_size}")
        if not self.locked:
            lane = super().detect(frame)
            # 보정이 거부되어 직전 dv만 유지된 프레임은 소실점으로 다시 확인한다.
            vp = self._vanishing_v(lane) if lane.mode == "both" else None
            reason = None
            if lane.mode != "both":
                reason = "BOTH"
            elif lane.width is None or not np.isfinite(lane.width) or abs(lane.width - LANE_WIDTH) > .030001:
                reason = "WIDTH"
            elif (vp is None or not np.isfinite(vp) or abs(vp - self.v_h0) >= MAX_SHIFT_PX
                  or abs(vp - self.v_h0 - self.dv) > VP_GAP_PX):
                reason = "VP"
            if reason:
                self.rejected += 1
                if self.rejected >= 10:
                    self.samples.clear()
                    self.dv = 0.
                    self._set_H(self.H0)
                    self.prev = None
                    self.rejected = 0
                self.progress = f"WAIT {reason} {len(self.samples)}/30"
                return lane
            self.rejected = 0
            self.observe(self.dv)
            if not self.locked:
                return lane
        lane = self._detect_once(frame)
        lane.dv = self.dv
        return lane
