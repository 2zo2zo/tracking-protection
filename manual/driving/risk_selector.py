"""왼쪽 위험 차선 기준 작업자 선정. 추종 대상, 모터, 제어권을 변경하지 않는다."""
from dataclasses import dataclass
from math import cos, isfinite, sin


def numeric(*values):
    return all(type(v) in (float, int) and isfinite(v) for v in values)


@dataclass(frozen=True)
class RiskTarget:
    t: float
    id: int
    x: float             # 전방 카메라 투영점 기준, 앞 + [m]
    y: float             # 로봇 중심선 기준, 왼쪽 + [m]
    dist_to_line: float  # 추적기가 보낸 절댓값 [m]
    robot_y: float       # 차선 기준 로봇 중심, 작업 구역 안쪽 음수 [m]
    worker_y: float      # 같은 차선 기준 작업자 위치 [m]
    zone: str
    enter_prob: float | None

    @property
    def crossed(self):
        return self.worker_y > 0

    def priority(self):
        # 높은 값 우선. block의 enter_prob는 항상 1이다.
        if self.zone == "block":
            return (2 if self.crossed else 1, self.worker_y, 0, -self.id)
        prob = self.enter_prob if self.enter_prob is not None else -1.
        return (0, prob, -self.dist_to_line, -self.id)


class RiskSelector:
    def __init__(self, *, half_width, camera_x, max_age=.25):
        self.half_width = half_width
        self.camera_x = camera_x
        self.max_age = max_age
        self.last_t = float("-inf")
        self.status = "NO DATA"

    def update(self, workers, line, *, now):
        """t와 now는 동일한 Unix 시각 단위. 유효한 후보가 없으면 None."""
        self.status = "NO DATA"
        if not isinstance(workers, dict) or not isinstance(line, dict):
            return None
        t, lt = workers.get("t"), line.get("t")
        if not numeric(t, now) or t <= self.last_t or not 0 <= now - t < self.max_age:
            self.status = "STALE"
            return None
        self.last_t = t
        angle, offset = line.get("angle"), line.get("offset")
        if (line.get("valid") is not True or not numeric(lt, angle, offset)
                or not 0 <= now - lt < self.max_age):
            self.status = "NO LANE"
            return None
        people = workers.get("workers")
        if not isinstance(people, list):
            return None
        c, s = cos(angle), sin(angle)
        robot_y = -offset - self.half_width * c
        best = None
        self.status = "NO VISIBLE"
        for w in people:
            if not isinstance(w, dict) or w.get("visible") is not True:
                continue
            i, x, y = w.get("id"), w.get("x"), w.get("y")
            d, zone, p = w.get("dist_to_line"), w.get("zone"), w.get("enter_prob")
            if type(i) is not int or not numeric(x, y, d) or d < 0:
                continue
            if zone == "observe":
                self.status = "OBSERVE"
                continue
            if zone not in ("block", "approach"):
                continue
            if not numeric(p) or not 0 <= p <= 1:
                p = None
            # dist_to_line은 차선을 넘어도 양수다. 차선 좌표로 회전해 부호를 구한다.
            projected_y = robot_y + (x + self.camera_x) * s + y * c
            worker_y = d if projected_y > 0 and zone == "block" else -d
            candidate = RiskTarget(t, i, x, y, d, robot_y, worker_y, zone, p)
            if best is None or candidate.priority() > best.priority():
                best = candidate
        if best is not None:
            self.status = "CROSSED" if best.crossed else best.zone.upper()
        return best
