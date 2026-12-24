"""라바콘 추적: 번호와 위치. 서 있는 물체이므로 여러 번 잰 위치를 평균 낸다.

core.py가 부른다. 위치는 모두 트랙 좌표이고, 오차 공분산은 작업자와 같은 값을 쓴다.
"""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Cone:
    pos: np.ndarray             # 트랙 좌표 (x, y)
    P: np.ndarray               # 위치의 오차 공분산
    t: float                    # P를 구한 시각
    last_seen: float            # 마지막으로 탐지된 시각
    last_expected: float        # 마지막으로 탐지됐거나 안 보이는 것이 당연했던 시각
    hits: int = 1
    id: int | None = None       # 충분히 탐지되기 전에는 None. 그동안은 내보내지 않는다


@dataclass
class ConeTracker:
    p: dict                                     # 설정의 WORKER_TRACKER
    lane_width: float
    cones: list = field(default_factory=list)
    next_id: int = 1

    def add(self, points, t):
        """영상 한 장의 탐지. points = [(x, y, 오차 공분산, 온전히 보이는지)], t = 촬영 시각.

        옆이 잘린 탐지는 위치가 틀리고 다른 물체일 때가 많아, 이미 있는 라바콘이 그대로 있다는 확인에만 쓴다.
        """
        for cone in self.cones:
            cone.P = cone.P + np.eye(2) * self.p["CONE_DRIFT"] ** 2 * max(0.0, t - cone.t)
            cone.t = max(cone.t, t)
        near = []
        for i, cone in enumerate(self.cones):
            for j, (x, y, R, _) in enumerate(points):
                d = np.array([x, y]) - cone.pos
                far = math.hypot(*d)
                if far <= self.p["CONE_BASE"] or (far <= self.p["CONE_MATCH_MAX"]
                                                  and d @ np.linalg.solve(cone.P + R, d) <= self.p["GATE_CHI2"]):
                    near.append((cone.id is None, far, i, j))       # 번호가 있는 라바콘이 먼저 고른다
        used_i, used_j = set(), set()
        for _, _, i, j in sorted(near):
            if i not in used_i and j not in used_j:
                used_i.add(i)
                used_j.add(j)
                self._update(self.cones[i], *points[j], t)
        self.cones += [Cone(np.array([x, y]), R, t, t, t) for j, (x, y, R, whole) in enumerate(points)
                       if whole and j not in used_j and -self.lane_width <= y <= self.p["CONE_BASE"]]      # 라인 위까지. 옆 차로의 것은 버린다

    def _update(self, cone, x, y, R, whole, t):
        cone.last_seen = max(cone.last_seen, t)
        cone.last_expected = max(cone.last_expected, t)
        if not whole:
            return
        K = cone.P @ np.linalg.inv(cone.P + R)
        cone.pos = cone.pos + K @ (np.array([x, y]) - cone.pos)
        cone.P = (np.eye(2) - K) @ cone.P
        cone.hits += 1
        if cone.id is None and cone.hits >= self.p["CONE_MIN_HITS"]:
            cone.id, self.next_id = self.next_id, self.next_id + 1

    def prune(self, t, in_view):
        """보여야 하는데 CONE_LOST_MAX 동안 안 보이면 지운다. 화각 밖이나 가려진 곳의 위치는 계속 기억한다.

        in_view(cone) = 지금 카메라에 보여야 하는가. 번호가 없는 것은 어디에 있든 LOST_MAX까지만 기다린다.
        """
        keep = []
        for cone in self.cones:
            if cone.id is not None and not in_view(cone):
                cone.last_expected = max(cone.last_expected, t)
            if t - cone.last_expected <= self.p["LOST_MAX" if cone.id is None else "CONE_LOST_MAX"]:
                keep.append(cone)
        self.cones = keep

    def numbered(self):
        return [cone for cone in self.cones if cone.id is not None]
