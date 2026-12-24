"""Mode 1 worker following. Body velocity requests only, never motor commands."""
from dataclasses import dataclass
from math import cos, sin, radians, hypot, isfinite
from typing import Literal


def finite(*values):
    return all(type(v) in (int, float) and isfinite(v) for v in values)


@dataclass(frozen=True)
class Config:
    # Simulation defaults, SI units. Tune on the test track before integration.
    gap: float = 0.50
    danger_width: float = 0.20
    hysteresis: float = 0.05
    margin: float = 0.10
    kp_x: float = 1.6
    kd_x: float = 0.3
    kp_y: float = 1.6
    max_speed: float = 0.40
    max_age: float = 0.25
    max_heading_deg: float = 15.0
    warmup: int = 4

    def __post_init__(self):
        if (not finite(*vars(self).values()) or min(vars(self).values()) < 0
                or min(self.gap, self.max_age, self.max_speed, self.danger_width,
                       self.hysteresis, self.margin) <= 0
                or self.max_heading_deg >= 90 or type(self.warmup) is not int):
            raise ValueError("Invalid Mode 1 settings")


@dataclass(frozen=True)
class Result:
    state: Literal["STOP", "FOLLOW", "HANDOVER", "CUT_IN"]
    reason: str
    vx: float = 0.0
    vy: float = 0.0
    request_id: int | None = None
    entry_eta: float | None = None

    @property
    def cutin_request(self):
        return self.state == "HANDOVER"


def target_distance(config: Config) -> float:
    """Fixed gap until an independent ego-speed measurement is available."""
    return config.gap


class Mode1Controller:
    """Keep one instance per session. Pass capture time and now on the same clock."""

    def __init__(self, config=Config()):
        self.cfg = config
        self.worker_id = None
        self.last_t = None
        self.samples = 0
        self.sequence = 0
        self.pending = None
        self.accepted = False
        self.completed = False

    def _stop(self, reason):
        self.samples = 0
        # Preserve ownership across missing frames. Never silently resume following.
        return Result("STOP", reason, request_id=self.pending)

    def update(self, data, *, now, ack_id=None, done_id=None) -> Result:
        """Call every control tick, including when the camera stalls.

        ack_id accepts a handover. done_id reports completion of that same request.
        A STOP overrides both controllers. Only FOLLOW supplies a motion request.
        """
        cfg = self.cfg
        if self.pending is not None:
            if type(ack_id) is int and ack_id == self.pending:
                self.accepted = True
            if self.accepted and type(done_id) is int and done_id == self.pending:
                self.completed = True

        if not isinstance(data, dict):
            return self._stop("no_frame")
        t = data.get("t")
        if not finite(t, now) or not 0 <= now - t <= cfg.max_age:
            return self._stop("invalid_time")
        if self.last_t is not None:
            if t < self.last_t:
                return self._stop("out_of_order")
            if t - self.last_t > cfg.max_age:
                self.samples = 0
        fresh = t != self.last_t
        self.last_t = t

        robot, worker = data.get("robot"), data.get("primary")
        if not isinstance(robot, dict) or robot.get("ok") is not True:
            return self._stop("lane_lost")
        if not isinstance(worker, dict) or worker.get("src") != "meas":
            return self._stop("no_measurement")
        tid = worker.get("id")
        if type(tid) is not int or self.worker_id not in (None, tid):
            return self._stop("check_worker_id")

        e, width, psi = (robot.get(k) for k in ("y", "lane_width", "psi_deg"))
        x, y, rel_vx, lane_vy = (worker.get(k) for k in ("x", "y", "vx", "vy"))
        if not finite(e, width, psi, x, y, rel_vx, lane_vy):
            return self._stop("invalid_coordinates")
        edge = width / 2 - cfg.danger_width
        if width <= cfg.danger_width + max(2 * cfg.margin, cfg.hysteresis):
            return self._stop("invalid_lane_width")
        if x <= 0 or abs(psi) > cfg.max_heading_deg:
            return self._stop("check_pose")

        self.worker_id = tid
        if fresh:
            self.samples += 1

        # Use lane coordinates, including workers already across the left line.
        if y >= edge - 1e-9 and self.pending is None:
            self.sequence += 1
            self.pending = self.sequence
            self.accepted = self.completed = False

        if self.pending is not None:
            if not self.accepted:
                return Result("HANDOVER", "danger", request_id=self.pending)
            if not self.completed:
                return Result("CUT_IN", "external_control", request_id=self.pending)
            if y > edge - cfg.hysteresis + 1e-9:
                return self._stop("await_return")
            self.pending = None
            self.samples = 0

        low, high = -width / 2 + cfg.margin, edge - cfg.margin
        if not low <= e <= high:
            return self._stop("outside_follow_area")

        # Ignore initial Kalman velocity estimates, but check danger immediately.
        ready = self.samples > cfg.warmup
        eta = (edge - y) / lane_vy if ready and lane_vy > 0 else None
        forward = cfg.kp_x * (x - target_distance(cfg))
        left = cfg.kp_y * (y - e)
        if ready:
            forward += cfg.kd_x * rel_vx
            left += lane_vy
        # No automatic reverse. Bound lateral motion even with feedforward.
        forward = max(0.0, forward)
        left = min(cfg.kp_y * (high - e), max(cfg.kp_y * (low - e), left))
        scale = max(1.0, hypot(forward, left) / cfg.max_speed)
        # Assume positive heading is counterclockwise from the lane direction.
        a = radians(psi)
        vx = (forward * cos(a) + left * sin(a)) / scale
        vy = (left * cos(a) - forward * sin(a)) / scale
        if not finite(vx, vy) or vx < -1e-9:
            return self._stop("check_velocity")
        return Result("FOLLOW", "tracking", max(0.0, vx), vy, entry_eta=eta)
