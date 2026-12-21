# 신승훈 : 측면 추돌방지(예측 : 외부)
"""Offline prediction and guard-target prototype. No motor control.
All positions are in a common fixed road frame (metres), timestamps in seconds.
Python 3.10+, NumPy.
"""
from dataclasses import dataclass
import numpy as np

if __package__:
    from .target_position import calculate_target
else:
    from target_position import calculate_target


class VelocityEstimator:
    def __init__(self, sigma_pos=0.03, sigma_accel=0.7):
        self.R = np.eye(2) * sigma_pos**2
        self.sigma_accel = sigma_accel
        self.H = np.eye(2, 4)
        self.reset()

    def reset(self):
        self.x = None
        self.P = None
        self.last_position = None

    def start(self, position):
        self.x = np.r_[position, 0., 0.]
        self.P = np.diag([*np.diag(self.R), 1., 1.])
        self.last_position = position.copy()

    def update(self, position, dt):
        A = np.eye(4)
        A[:2, 2:] = dt * np.eye(2)
        G = np.vstack((0.5 * dt**2 * np.eye(2), dt * np.eye(2)))
        Q = self.sigma_accel**2 * (G @ G.T)
        xp = A @ self.x
        pp = A @ self.P @ A.T + Q
        e = position - self.H @ xp
        S = self.H @ pp @ self.H.T + self.R
        if float(e @ np.linalg.solve(S, e)) > 13.82:
            self.start(position)
            return None
        K = np.linalg.solve(S, self.H @ pp).T
        self.x = xp + K @ e
        J = np.eye(4) - K @ self.H
        self.P = J @ pp @ J.T + K @ self.R @ K.T
        raw = (position - self.last_position) / dt
        self.last_position = position.copy()
        return self.x[:2].copy(), self.x[2:].copy(), raw

def predict_position(position, velocity, horizon):
    return np.asarray(position) + np.asarray(velocity) * horizon

def assess(position, velocity, line_point, inward_normal,
           warning_tlc=3.0, danger_tlc=1.0, warning_distance=0.35,
           min_closing=0.05):
    # Unit normal points INTO safe region (away from traffic).
    n = np.asarray(inward_normal, dtype=float)
    n = n / np.linalg.norm(n)
    d = float(n @ (np.asarray(position) - np.asarray(line_point)))
    closing = float(-n @ np.asarray(velocity))
    if d <= 0:
        return "DANGER", d, closing, 0.0
    tlc = d / closing if closing > min_closing else float("inf")
    if tlc <= danger_tlc:
        level = "DANGER"
    elif tlc <= warning_tlc or d <= warning_distance:
        level = "WARNING"
    else:
        level = "NORMAL"
    return level, d, closing, tlc


@dataclass(frozen=True)
class PredictionResult:
    valid: bool
    reason: str
    risk_level: str
    cutin_request: bool
    clear_confirmed: bool
    stop_request: bool
    distance: float | None = None
    closing_speed: float | None = None
    tlc: float | None = None
    worker_position: tuple | None = None
    worker_velocity: tuple | None = None
    predicted_pos: tuple | None = None
    raw_velocity: tuple | None = None
    target_position: tuple | None = None

    @property
    def mode_request(self) -> str:
        """Intent only: the downstream cut-in controller decides actual mode."""
        if self.stop_request:
            return "STOP"
        if self.cutin_request:
            return "CUT_IN"
        if self.clear_confirmed:
            return "RELEASE_ALLOWED"
        return "NO_REQUEST"


class PredictionSide:
    def __init__(self, line_point=(0., 2.), inward_normal=(0., -1.),
                 horizon=2., max_gap=.5, max_age=.25, min_samples=4,
                 clear_distance=.6, clear_hold=.5, guard_offset=.65):
        self.line = np.asarray(line_point, dtype=float)
        n = np.asarray(inward_normal, dtype=float)
        if (self.line.shape != (2,) or n.shape != (2,) or
                not np.isfinite(np.r_[self.line,n]).all() or np.linalg.norm(n)<1e-9):
            raise ValueError("Invalid warning boundary")
        self.normal = n / np.linalg.norm(n)
        self.horizon, self.max_gap, self.max_age = horizon, max_gap, max_age
        self.min_samples, self.clear_distance, self.clear_hold = min_samples, clear_distance, clear_hold
        if not np.isfinite(guard_offset) or guard_offset <= 0:
            raise ValueError("guard_offset must be positive")
        self.guard_offset = float(guard_offset)
        self.filter = VelocityEstimator()
        self.reset()

    def reset(self):
        self.filter.reset()
        self.last_t = None
        self.worker_id = None
        self.count = 0
        self.clear_start = None

    def invalid(self, reason, distance=None):
        self.clear_start = None
        # A detected boundary crossing during warmup is still flagged.
        level = "DANGER" if distance is not None and distance <= 0 else "UNKNOWN"
        return PredictionResult(False, reason, level, False, False, True, distance=distance)

    def guard_target(self, measured, predicted):
        """Candidate point on the traffic-facing guard line, not a safe path.

        At the default Y=2 boundary, target is
        (measured_x + .15*(predicted_x-measured_x), 2.65).
        """
        return calculate_target(measured, predicted, self.line,
                                self.normal, self.guard_offset)

    def update(self, worker_pos, timestamp, worker_id, now_ts, *, detected=True):
        """Process one frame. Pass detected=False or None for missing detection."""
        if not detected:
            self.reset()
            return self.invalid("detection_lost")
        try:
            p = np.asarray(worker_pos, dtype=float)
            t, now = float(timestamp), float(now_ts)
            if (p.shape != (2,) or not np.isfinite(np.r_[p,t,now]).all()
                    or worker_id is None or t > now or now-t > self.max_age):
                raise ValueError
        except (ValueError, TypeError, OverflowError):
            self.reset()
            return self.invalid("missing_invalid_or_stale")
        d_raw = float(self.normal @ (p-self.line))
        if self.last_t is not None and t <= self.last_t:
            self.reset()
            return self.invalid("non_increasing_timestamp", d_raw)
        if (self.last_t is None or worker_id != self.worker_id or
                t-self.last_t > self.max_gap):
            self.reset()
            self.filter.start(p)
            self.worker_id, self.last_t, self.count = worker_id, t, 1
            return self.invalid("warmup", d_raw)
        result = self.filter.update(p, t-self.last_t)
        self.last_t = t
        if result is None:
            self.count = 1
            return self.invalid("outlier_reset", d_raw)
        self.count += 1
        if self.count < self.min_samples:
            return self.invalid("warmup", d_raw)
        pos, vel, raw = result
        # Use the more conservative of measured/estimated signed distance.
        level, d, closing, tlc = assess(pos, vel, self.line, self.normal)
        if d_raw < d:
            level, d, closing, tlc = assess(p, vel, self.line, self.normal)
        pred = predict_position(pos, vel, self.horizon)
        request = level != "NORMAL"
        if level == "NORMAL" and d >= self.clear_distance and closing <= .05:
            if self.clear_start is None:
                self.clear_start = t
        else:
            self.clear_start = None
        clear = self.clear_start is not None and t-self.clear_start >= self.clear_hold-1e-9
        target = tuple(self.guard_target(p, pred)) if request else None
        return PredictionResult(True, "ok", level, request, clear, False, d,
                                closing, tlc, tuple(pos), tuple(vel), tuple(pred),
                                tuple(raw), target)


# 12.17 최초 생성
