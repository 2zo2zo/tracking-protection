"""Predictive fixed-heading guard path, discrete measured-PWM model.
Offline only: no motor output or validated braking model.
"""
from dataclasses import dataclass
import math
from heapq import heappush, heappop
from itertools import count

import config as cfg
from target_position import calculate_target
from prediction_side import CUTIN_DISTANCE


@dataclass(frozen=True)
class CutinResult:
    mode: str
    cmd: tuple[int, int, int]
    target: tuple | None
    alarm: bool
    reason: str
    takeover: bool
    nominal_speed: float = 0.0
    nominal_eta: float | None = None


def select_pwm(table, speed_reference, limit):
    """Use only measured, nonzero samples at/below nominal speed reference."""
    eligible = [
        (pwm, speed) for pwm, speed in table
        if 0 < pwm <= limit and 0 < speed <= speed_reference + 1e-9
    ]
    if not eligible:
        return None
    return max(eligible, key=lambda pair: (pair[1], -pair[0]))


def swept_intersects(a, b, worker, half_x, half_y):
    """Segment vs expanded fixed-heading rectangle, conservative geometry."""
    lo, hi = 0., 1.
    for p, q, w, h in zip(a, b, worker, (half_x, half_y)):
        v = q - p
        if abs(v) < 1e-12:
            if abs(p - w) > h:
                return False
        else:
            s, t = sorted(((w - h - p) / v, (w + h - p) / v))
            lo, hi = max(lo, s), min(hi, t)
            if lo > hi:
                return False
    return True


class CutinSide:
    def __init__(
        self, *, line_y, road_side, robot_length, robot_width,
        worker_radius, margin, allowance,
        command_limit=cfg.MOTOR_COMMAND_LIMIT,
        speed_reference=cfg.GUARD_SPEED_REFERENCE,
        tolerance=cfg.MAX_TRACKING_ERROR, dt=cfg.DT
    ):
        values = (
            line_y, robot_length, robot_width, worker_radius,
            margin, allowance, speed_reference, tolerance, dt
        )
        if (
            road_side not in (-1, 1)
            or any(v is None for v in values)
            or not all(map(math.isfinite, values))
            or min(robot_length, robot_width, speed_reference, tolerance, dt) <= 0
            or min(worker_radius, margin, allowance) < 0
            or not isinstance(command_limit, int)
            or not 1 <= command_limit <= cfg.MOTOR_COMMAND_LIMIT
        ):
            raise ValueError("missing or invalid configuration")
        self.line, self.side = line_y, road_side
        self.length, self.width = robot_length, robot_width
        self.radius, self.margin, self.allowance = worker_radius, margin, allowance
        self.limit, self.speed_reference = command_limit, speed_reference
        self.tolerance = tolerance
        self.dt = dt
        self.active = self.fault = False

    def reset(self):
        """Explicit supervised reset only."""
        self.active = self.fault = False

    def _guard_geometry(self, worker):
        """Use the 20 cm design envelope for guard geometry, not a worker-motion forecast.

        If the worker is already closer, use the actual measured distance.
        Keep the target near the road while the active risk is being cleared.
        """
        x, y = map(float, worker)
        if not all(map(math.isfinite, (x, y))):
            raise ValueError("invalid worker position")
        depth = min(self.side * (self.line - y), CUTIN_DISTANCE)
        projected = (x, self.line - self.side * depth)
        target = calculate_target(
            projected, self.line, self.side, self.width,
            self.radius, self.margin, self.allowance
        )
        return target, projected

    def _actions(self, axis):
        """Only calibrated nonzero commands within the speed reference."""
        tables = (
            (cfg.FORWARD_SPEED_CALIBRATION, cfg.BACKWARD_SPEED_CALIBRATION)
            if axis == 0 else
            (cfg.LEFT_SPEED_CALIBRATION, cfg.RIGHT_SPEED_CALIBRATION)
        )
        choices = []
        for direction, table in zip((1, -1), tables):
            for pwm, speed in table:
                if (0 < pwm <= self.limit
                        and 0 < speed <= self.speed_reference + 1e-9):
                    signed = direction * pwm
                    cmd = (signed, 0, 0) if axis == 0 else (0, signed, 0)
                    choices.append((cmd, speed, direction * speed * self.dt))
        return choices

    def _segment_clear(self, a, b, workers):
        depth = self.width / 2 + self.margin + self.allowance
        if min(self.side * (self.line - a[1]),
               self.side * (self.line - b[1])) < depth - 1e-9:
            return False
        pad = self.radius + self.margin + self.allowance
        return not any(swept_intersects(
            a, b, p, self.length / 2 + pad, self.width / 2 + pad
        ) for p in workers)

    def _axis_route(self, start, target, axis, workers):
        """Bounded shortest-step search on calibrated PWM increments.

        Each edge is a full dt command; do not snap onto the target.
        Returns (first command, nominal speed, step count, reached pose).
        """
        origin, goal = start[axis], target[axis]
        eps = self.tolerance / math.sqrt(2)
        if abs(goal - origin) <= eps:
            return None, 0., 0, tuple(start)
        actions = self._actions(axis)
        if not actions:
            return None
        max_step = max(abs(a[2]) for a in actions)
        low = min(origin, goal) - max_step
        high = max(origin, goal) + max_step

        def pose(value):
            q = list(start)
            q[axis] = value
            return tuple(q)

        def heuristic(value):
            return max(0., abs(goal - value) - eps) / max_step

        origin = round(origin, 10)
        serial = count()
        queue = [(heuristic(origin), 0, next(serial), origin, None)]
        best = {origin: 0}
        expanded = 0
        while queue and expanded < 3000:
            _, steps, _, value, first = heappop(queue)
            if best.get(value) != steps:
                continue
            if abs(goal - value) <= eps + 1e-9:
                cmd, speed = first
                return cmd, speed, steps, pose(value)
            if steps >= 200:
                continue
            expanded += 1
            for cmd, speed, delta in sorted(
                actions, key=lambda a: abs(goal - value - a[2])
            ):
                nxt = round(value + delta, 10)
                if not low - 1e-9 <= nxt <= high + 1e-9:
                    continue
                n = steps + 1
                if best.get(nxt, math.inf) <= n:
                    continue
                if not self._segment_clear(pose(value), pose(nxt), workers):
                    continue
                best[nxt] = n
                heappush(queue, (n + heuristic(nxt), n, next(serial), nxt,
                                 first if first is not None else (cmd, speed)))
        return None

    def _path(self, robot, target, worker, projected, other_workers=()):
        """Check both axis orders, including the projected worker position."""
        workers = (worker, projected, *other_workers)
        candidates = []
        # Prefer lateral alignment first when equally fast.
        for order in ((1, 0), (0, 1)):
            current = tuple(robot)
            first = None
            steps = 0
            for axis in order:
                route = self._axis_route(current, target, axis, workers)
                if route is None:
                    break
                cmd, speed, n, current = route
                if n and first is None:
                    first = cmd, speed
                steps += n
            else:
                if first and math.dist(current, target) <= self.tolerance + 1e-9:
                    candidates.append((steps, first))
        if not candidates:
            return None
        steps, (cmd, speed) = min(candidates, key=lambda a: a[0])
        return cmd, speed, steps * self.dt

    def _can_wait_for_forward_step(self, robot, target, worker, projected, other_workers=()):
        """Do not overshoot an uncalibrated reverse axis during slow tracking.

        A wait is CUT_IN, not HOLD; only permitted for small positive X error
        and an already clear lateral position.
        """
        forward = [a[2] for a in self._actions(0) if a[2] > 0]
        if not forward or abs(target[1] - robot[1]) > self.tolerance / math.sqrt(2):
            return False
        return (0 < target[0] - robot[0] < min(forward)
                and self._segment_clear(robot, robot, (worker, projected, *other_workers)))

    def estimate_nominal_eta(self, worker, robot):
        """Offline estimated time based on measured average speeds.
        Returns None if geometry or an axis route is invalid.
        Does not include acceleration, braking, drift or sensing delays.
        """
        try:
            r = tuple(map(float, robot))
            p = tuple(map(float, worker))
            if len(r) != 2 or len(p) != 2 or not all(map(math.isfinite, r + p)):
                return None
            target, projected = self._guard_geometry(p)
            if target is None:
                return None
            if self.side * (self.line - r[1]) < self.width / 2 + self.margin + self.allowance:
                return None
            pad = self.radius + self.margin + self.allowance
            if swept_intersects(r, r, p, self.length / 2 + pad, self.width / 2 + pad):
                return None
            if math.dist(r, target) <= self.tolerance:
                return 0.0 if self._segment_clear(r, r, (p, projected)) else None
            planned = self._path(r, target, p, projected)
            return None if planned is None else planned[2]
        except (TypeError, ValueError, OverflowError):
            return None

    def update(self, prediction, robot, *, robot_valid, area_clear, other_workers=()):
        def result(mode, reason, target=None, cmd=(0, 0, 0),
                   speed=0.0, eta=None):
            return CutinResult(mode, cmd, target,
                               mode in ("CUT_IN", "HOLD", "STOP"),
                               reason, mode != "NORMAL", speed, eta)

        def stop(reason, target=None):
            self.fault = True
            return result("STOP", reason, target)

        if self.fault:
            return result("STOP", "latched_stop")

        try:
            r = tuple(map(float, robot))
            if len(r) != 2 or not all(map(math.isfinite, r)):
                raise ValueError
        except (TypeError, ValueError, OverflowError):
            return stop("invalid_robot_pose")

        if not robot_valid or not area_clear or prediction.stop_request:
            return stop("invalid_or_blocked_input")
        try:
            other_workers = tuple(tuple(map(float,p)) for p in other_workers)
            if any(len(p)!=2 or not all(map(math.isfinite,p)) for p in other_workers):
                raise ValueError
        except (TypeError, ValueError, OverflowError):
            return stop("invalid_other_worker_position")
        pad = self.radius + self.margin + self.allowance
        if any(swept_intersects(r,r,p,self.length/2+pad,self.width/2+pad)
               for p in other_workers):
            return stop("other_worker_clearance_violation")

        if prediction.cutin_request:
            self.active = True

        if self.active and prediction.clear_confirmed and not prediction.cutin_request:
            self.active = False
            return result("RELEASE", "release_to_lkas")

        if not self.active:
            return result("NORMAL", "normal_handoff")

        try:
            p = prediction.worker_position
            target, projected = self._guard_geometry(p)
        except (TypeError, ValueError, OverflowError):
            return stop("invalid_target")
        if target is None:
            return stop("insufficient_guard_space")

        if self.side * (self.line - r[1]) < self.width / 2 + self.margin + self.allowance:
            return stop("road_boundary_clearance", target)

        pad = self.radius + self.margin + self.allowance
        if swept_intersects(r, r, p, self.length / 2 + pad, self.width / 2 + pad):
            return stop("current_clearance_violation", target)

        if math.dist(r, target) <= self.tolerance:
            if not self._segment_clear(r, r, (p, projected, *other_workers)):
                return stop("predicted_clearance_violation", target)
            return result("HOLD", "target_reached", target, eta=0.0)

        if target[0] - r[0] < -self.tolerance / math.sqrt(2) and not cfg.BACKWARD_SPEED_CALIBRATION:
            return stop("backward_speed_unmeasured", target)

        planned = self._path(r, target, p, projected, other_workers)
        if planned is None:
            if self._can_wait_for_forward_step(r, target, p, projected, other_workers):
                return result("CUT_IN", "wait_for_calibrated_step", target)
            return stop("no_calibrated_clear_path", target)

        cmd, speed, eta = planned
        return result("CUT_IN", "guard_move", target, cmd, speed, eta)
