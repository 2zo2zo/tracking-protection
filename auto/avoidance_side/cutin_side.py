"""Predictive fixed-heading guard path, discrete measured-PWM model.
No motor output or validated braking model. Right proximity alarm uses
BCM 23/24 gpiozero sensor readings and optional hardware callbacks.
"""
from dataclasses import dataclass
import math
import time
from heapq import heappush, heappop
from itertools import count

import config as cfg
from target_position import calculate_target
from prediction_side import CUTIN_DISTANCE


# Right ultrasonic distance is expressed in centimetres, not metres.
RIGHT_ALERT_DISTANCE_CM = getattr(cfg, "ULTRASONIC_ALERT_DISTANCE_CM", 5.0)
RIGHT_BUZZER_DURATION_S = 1.5
RIGHT_RED_LED_PERIOD_S = 1.0
RIGHT_RED_LED_ON_S = 0.5

# BCM numbering (not the header pin numbers).
RIGHT_ULTRASONIC_TRIGGER_GPIO = 23 if cfg.ULTRASONIC_TRIG_GPIO is None else cfg.ULTRASONIC_TRIG_GPIO
RIGHT_ULTRASONIC_ECHO_GPIO = 24 if cfg.ULTRASONIC_ECHO_GPIO is None else cfg.ULTRASONIC_ECHO_GPIO
RIGHT_ULTRASONIC_MAX_DISTANCE_M = 4.0
RIGHT_ULTRASONIC_OUT_OF_RANGE_CM = 399.0


class RightUltrasonicSensor:
    """Own the additional right-side sensor; no GPIO access on module import.

    The gpiozero distance property is in metres and may wait for its initial
    measurement queue. Do not call it in a time-critical motor-control loop.
    This adapter cannot guarantee echo freshness from a cached/filtered
    gpiozero value. A 4 m saturation is unknown, not proof of a clear path.
    """

    def __init__(self, *, sensor_factory=None):
        if sensor_factory is None:
            from gpiozero import DistanceSensor
            sensor_factory = DistanceSensor
        self._sensor = sensor_factory(
            echo=RIGHT_ULTRASONIC_ECHO_GPIO,
            trigger=RIGHT_ULTRASONIC_TRIGGER_GPIO,
            max_distance=RIGHT_ULTRASONIC_MAX_DISTANCE_M,
        )

    def read_cm(self):
        """Return a valid finite positive distance in cm, otherwise None."""
        if self._sensor is None:
            return None
        try:
            cm = float(self._sensor.distance) * 100.0
        except (OSError, RuntimeError, TypeError, ValueError, OverflowError):
            return None
        if not math.isfinite(cm) or not 0.0 < cm < RIGHT_ULTRASONIC_OUT_OF_RANGE_CM:
            return None
        return cm

    def close(self):
        if self._sensor is not None:
            sensor, self._sensor = self._sensor, None
            sensor.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()



@dataclass(frozen=True)
class RightWarningResult:
    """Separate proximity-warning output; does not change guard mode or PWM."""
    distance_cm: float | None
    sensor_valid: bool
    proximity_detected: bool  # Last valid near/far state; not human classification.
    buzzer_on: bool
    red_led_on: bool


class RightProximityWarning:
    """Non-blocking 5 cm proximity alert, updated each control cycle.

    Buzzer: 1.5 s once per new near episode (even if target leaves early).
    LED: 0.5 s on, 0.5 s off while near; off after a valid far reading.
    None, NaN, zero and negative sensor values are invalid, not clear.
    If input is invalid, preserve the last valid proximity state; report
    sensor_valid=False so the caller can handle sensor loss independently.
    """

    def __init__(self):
        self._near = False
        self._near_since = None
        self._buzzer_until = None
        self._last_t = None
        self._written_buzzer = None
        self._written_led = None

    def update(self, distance_cm, *, now_ts=None):
        t = time.monotonic() if now_ts is None else float(now_ts)
        if not math.isfinite(t) or (self._last_t is not None and t < self._last_t):
            raise ValueError("invalid ultrasonic warning time")
        self._last_t = t
        try:
            if isinstance(distance_cm, bool):
                raise ValueError("invalid distance")
            d = float(distance_cm)
            valid = math.isfinite(d) and d > 0.0
        except (TypeError, ValueError, OverflowError):
            d, valid = None, False

        if valid:
            near = d <= RIGHT_ALERT_DISTANCE_CM
            if near and not self._near:
                self._near_since = t
                self._buzzer_until = t + RIGHT_BUZZER_DURATION_S
            if not near:
                self._near_since = None
            self._near = near

        buzzer = self._buzzer_until is not None and t < self._buzzer_until
        led = False
        if self._near and self._near_since is not None:
            phase = (t - self._near_since) % RIGHT_RED_LED_PERIOD_S
            led = phase < RIGHT_RED_LED_ON_S
        return RightWarningResult(d if valid else None, valid, self._near,
                                  buzzer, led)

    def apply(self, result, *, set_buzzer, set_red_led):
        """Write boolean levels on changes only; use verified hardware APIs.

        Callbacks must implement ON/OFF, not toggle. Do not pass a blocking
        1.5-second buzzer function. The control loop owns the output timing.
        A shared alarm output must be arbitrated by behavior_manager.
        """
        if not callable(set_buzzer) or not callable(set_red_led):
            raise TypeError("both warning output callbacks must be callable")
        if result.buzzer_on != self._written_buzzer:
            set_buzzer(result.buzzer_on)
            self._written_buzzer = result.buzzer_on
        if result.red_led_on != self._written_led:
            set_red_led(result.red_led_on)
            self._written_led = result.red_led_on

    def shutdown(self, *, set_buzzer, set_red_led):
        """Request both outputs OFF on orderly shutdown."""
        try:
            set_buzzer(False)
            self._written_buzzer = False
        finally:
            set_red_led(False)
            self._written_led = False
            self._near = False
            self._near_since = self._buzzer_until = self._last_t = None


def right_distance_from_message(message, *, now_ts, max_age):
    """MQ distance in explicit cm or m, with source timestamp. No GPIO access."""
    try:
        if not isinstance(message,dict) or message.get("valid") is not True:
            return None
        # An explicitly configured right-sensor topic can omit the side.
        if message.get("side","right") != "right":
            return None
        now,t,age=map(float,(now_ts,message.get("t",message.get("timestamp")),max_age))
        if not all(map(math.isfinite,(now,t,age))) or age<=0 or not 0<=now-t<=age+1e-9:
            return None
        units = {"cm": 1.0, "m": 100.0, "mm": 0.1}
        if "distance_cm" in message:
            raw, factor = message["distance_cm"], 1.0
        elif "side_d" in message:
            # Team sensor.ultrasonics field; current schema defines metres.
            unit = message.get("unit", cfg.MQ_SIDE_D_UNIT)
            if unit not in units:
                return None
            raw, factor = message["side_d"], units[unit]
        elif message.get("unit") in units:
            raw, factor = message["distance"], units[message["unit"]]
        else:
            return None
        if isinstance(raw, bool):
            return None
        d = float(raw) * factor
        return d if math.isfinite(d) and 0<d<RIGHT_ULTRASONIC_OUT_OF_RANGE_CM else None
    except (TypeError,ValueError,KeyError,OverflowError):
        return None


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


def guard_warning_led(mode, now_ts, proximity=False, *, worker_clear=False):
    """One-second blink cycle; no GPIO access. Use the caller's LED callback."""
    now = float(now_ts)
    if not math.isfinite(now):
        return False
    return bool((proximity or (mode in ("CUT_IN", "HOLD", "STOP")
                               and not worker_clear))
                and now % RIGHT_RED_LED_PERIOD_S < RIGHT_RED_LED_ON_S)


def _exceeds_lateral_tolerance(y, reference_y):
    # Subtracting metre coordinates can turn exactly 10 mm into 0.010000000000000009 m.
    return abs(y - reference_y) > cfg.GUARD_Y_TOLERANCE + 1e-12


class CutinSide:
    def __init__(
        self, *, line_y, road_side, robot_length, robot_width,
        worker_radius, margin, allowance,
        command_limit=cfg.MOTOR_COMMAND_LIMIT,
        speed_reference=cfg.GUARD_SPEED_REFERENCE,
        tolerance=cfg.MAX_TRACKING_ERROR, dt=cfg.DT, pass_beside=False
    ):
        values = (
            line_y, robot_length, robot_width, worker_radius,
            margin, allowance, speed_reference, tolerance, dt,
            cfg.GUARD_LONGITUDINAL_CLEARANCE
        )
        if (
            road_side not in (-1, 1)
            or any(v is None for v in values)
            or not all(map(math.isfinite, values))
            or min(robot_length, robot_width, speed_reference, tolerance, dt) <= 0
            or min(worker_radius, margin, allowance) < 0
            or cfg.GUARD_LONGITUDINAL_CLEARANCE <= 0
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
        self.pass_beside = pass_beside      # True = 옆 간격이 10cm보다 좁아도 작업자 옆으로 감 (SideGuard)
        self.active = self.fault = False
        self.guard_y = None
        self._longitudinal_standoff = False
        self.goal_y = None         # 전진하면서 맞출 자리 (guard_y는 지금 가는 줄)
        self._line_side = False    # 작업자가 차선에 가까워 옆에 틈이 없음 → 차선 안쪽에 붙어서 감 (작업자가 비켜서야 함)
        self._lateral_aligned = False
        self._expected_y = None
        self._clear_slide()
        self.right_warning = RightProximityWarning()

    def update_right_warning(self, distance_cm, *, now_ts=None,
                             set_buzzer=None, set_red_led=None):
        """Call independently each control tick, also during NORMAL/STOP.

        Without callbacks this returns a pure warning decision.
        Physical GPIO/buzzer/LED access belongs to the verified hardware layer.
        """
        if (set_buzzer is None) != (set_red_led is None):
            raise ValueError("provide both warning callbacks or neither")
        result = self.right_warning.update(distance_cm, now_ts=now_ts)
        if set_buzzer is not None:
            self.right_warning.apply(result, set_buzzer=set_buzzer,
                                     set_red_led=set_red_led)
        return result

    def update_right_warning_from_message(self, message, *, now_ts):
        """Consume upstream right ultrasonic reading; no duplicate GPIO owner."""
        distance=right_distance_from_message(message,now_ts=now_ts,
            max_age=getattr(cfg,"MQ_ULTRASONIC_MAX_AGE",cfg.MAX_AGE))
        return self.update_right_warning(distance,now_ts=now_ts)

    def reset(self):
        """Explicit supervised reset only."""
        self.active = self.fault = False
        self.guard_y = None
        self._longitudinal_standoff = False
        self._line_side = False
        self._lateral_aligned = False
        self._expected_y = None

    def _clear_slide(self):
        self._worker = None        # 마지막으로 받은 작업자 위치
        self._sideways = False     # 옆걸음 중
        self._slide_y = None       # 옆걸음을 멈추고 미끄러짐이 끝나기를 기다리는 중 마지막 y (None = 안 기다림)
        self._still = self._waited = self._slides = 0      # 가만히 있던 화면 수, 기다린 화면 수, 옆걸음 횟수

    def _fits(self, y):
        """이 y로 가도 되는지: 작업자 옆을 지나갈 틈이 있음 (작업자 뒤에 설 때는 어디든 됨, 차선에 붙을 때는 차선 근처)."""
        if self._longitudinal_standoff:
            return True
        if self._line_side:
            return self._depth(y) <= cfg.GUARD_LINE_GAP + 2*cfg.GUARD_Y_TOLERANCE
        return self._worker is not None and self._depth(y) <= self._max_depth(self._worker)

    def _depth(self, y):
        """차선에서 안쪽으로 떨어진 거리."""
        return self.side*(self.line - y)

    def _max_depth(self, worker):
        """작업자와 안 닿으려면 로봇 중심이 차선에서 이 거리 이내에 있어야 함."""
        return self._depth(worker[1]) - self.radius - self.width/2 - self.margin - self.allowance - cfg.GUARD_Y_TOLERANCE

    def _keep_near_line(self, y):
        """로봇이 정한 자리보다 이미 차선에 가까우면 그 줄을 유지함 (몸이 차선을 넘지 않는 데까지)."""
        if self._depth(y) < self._depth(self.goal_y):
            self.guard_y = self.goal_y = self.line - self.side*max(self.width/2, self._depth(y))

    def _no_room(self, worker, y=None):
        """작업자가 차선 안에 있는데 (0cm 초과) 로봇이 차선과 작업자 사이로 못 들어감. y = 정해 둔 자리 (None = 처음)."""
        if not self.pass_beside or self._depth(worker[1]) <= 0:
            return False
        if y is not None:
            return self._depth(y) > self._max_depth(worker)
        return calculate_target(
            worker, self.line, self.side, self.width, self.radius, self.margin, self.allowance,
            worker_clearance=2*cfg.GUARD_Y_TOLERANCE) is None

    def _go_line_side(self, y):
        """차선 안쪽에 붙는 자리로 바꿈."""
        worker = self._worker
        self._clear_slide()
        self._worker, self._line_side = worker, True
        self.guard_y = self.goal_y = self.line - self.side*cfg.GUARD_LINE_GAP
        self._keep_near_line(y)
        self._lateral_aligned = self._fits(y)
        if self._lateral_aligned:
            self.guard_y = y

    def _settle(self, y):
        """옆걸음을 목표 조금 앞에서 멈추고, 완전히 설 때까지 기다림. 기다리는 중이면 True."""
        if self._sideways and (abs(self.guard_y - y) <= cfg.GUARD_SLIDE or (self.guard_y - y)*(self.guard_y - self._lateral_from) <= 0):
            self._sideways, self._slide_y, self._still, self._waited = False, y, 0, 0
            self._slides += 1
        if self._slide_y is None:
            return False
        self._still = self._still + 1 if abs(y - self._slide_y) <= 0.003 else 0
        self._slide_y, self._waited = y, self._waited + 1
        if self._still < 3 and self._waited < 20:
            return True
        self._slide_y = None
        if not self._fits(y) and abs(y - self.goal_y) <= cfg.GUARD_RESTEP:      # 조금 모자람 → 전진하면서 맞춤
            self.guard_y, self._lateral_aligned, self._slides = self.goal_y, True, 0
        elif self._slides >= 4 or self._fits(y):                                # 선 자리에 여유가 있거나 네 번 해도 못 맞추면 그 줄로 전진
            self.guard_y, self._lateral_aligned, self._slides = y, True, 0
        return False

    def _guard_geometry(self, worker, fixed_y=None, robot_x=0.0,
                        fallback_y=None, direction=1):
        """Choose a safe Y between the worker and line, keeping it fixed.

        Check both current clearance and the 20 cm design envelope if
        geometrically possible. If the hull cannot fit in 20 cm, use the
        actual clearance. If there is no lateral room, stop 10 cm short of
        the worker along X at the current or previously selected Y.
        """
        x, y = map(float, worker)
        robot_x = float(robot_x)
        if fixed_y is not None:
            fixed_y = float(fixed_y)
        if fallback_y is not None:
            fallback_y = float(fallback_y)
        values = (x, y, robot_x, fixed_y, fallback_y)
        if (direction not in (-1, 1)
                or not all(v is None or math.isfinite(v) for v in values)):
            raise ValueError("invalid worker or robot position")
        if self.pass_beside and fixed_y is not None and not self._longitudinal_standoff:
            return (x, fixed_y), (x, y)                  # 자리는 update()에서 이미 확인함
        if self._line_side:
            return (x, self.line - self.side*cfg.GUARD_LINE_GAP), (x, y)
        if self._longitudinal_standoff:
            target, projected = None, (x, y)
        else:
            depth = min(self.side * (self.line-y), CUTIN_DISTANCE)
            projected = (x, self.line-self.side*depth)
            target = calculate_target(
                projected, self.line, self.side, self.width, self.radius,
                self.margin, self.allowance, fixed_y=fixed_y,
                worker_clearance=cfg.GUARD_LONGITUDINAL_CLEARANCE)
            if target is None:
                # The 20cm envelope can be narrower than robot + worker radius.
                # Current measured clearance remains mandatory.
                target = calculate_target(
                    (x, y), self.line, self.side, self.width, self.radius,
                    self.margin, self.allowance, fixed_y=fixed_y,
                    worker_clearance=cfg.GUARD_LONGITUDINAL_CLEARANCE)
                projected = (x, y)
            if target is None and self.pass_beside:
                # 옆 간격 10cm는 안 나와도 MARGIN만 지키면 지나갈 수 있음 → 작업자 옆으로 (작업자가 차선에서 약 25cm 이상)
                # 처음 자리를 정할 때는 옆 이동 오차만큼 더 넓어야 함. 그보다 좁으면 차선 안쪽에 붙어서 감 (_line_side)
                target = calculate_target(
                    (x, y), self.line, self.side, self.width, self.radius,
                    self.margin, self.allowance, worker_clearance=2*cfg.GUARD_Y_TOLERANCE)
                if target is not None:
                    target = (target[0], target[1] - self.side*cfg.GUARD_Y_TOLERANCE)      # 늘린 폭의 가운데 → 실제 틈의 가운데
        if target is None:
            if self.active:
                self._longitudinal_standoff = True
            target_y = fixed_y if fixed_y is not None else fallback_y
            if target_y is None:
                return None, projected
            longitudinal_gap = (
                self.length / 2 + self.radius + self.margin + self.allowance
                + cfg.GUARD_LONGITUDINAL_CLEARANCE + self.tolerance
            )
            target_x = x - direction * longitudinal_gap
            if direction * (target_x - robot_x) < -1e-9:
                return None, projected
            target = (target_x, target_y)
        return target, projected

    def _actions(self, axis, direction=1):
        """Measured fore/aft or lateral commands only. No yaw action exists."""
        if axis == 1:
            tables = ((1, cfg.LEFT_SPEED_CALIBRATION),
                      (-1, cfg.RIGHT_SPEED_CALIBRATION))
        elif axis == 0:
            tables = (
                (direction, cfg.FORWARD_SPEED_CALIBRATION
                 if direction == 1 else cfg.BACKWARD_SPEED_CALIBRATION),
                (-direction, cfg.BACKWARD_SPEED_CALIBRATION
                 if direction == 1 else cfg.FORWARD_SPEED_CALIBRATION),
            )
        else:
            return []
        choices = []
        for direction, table in tables:
            for pwm, speed in table:
                if (0 < pwm <= self.limit
                        and 0 < speed <= self.speed_reference + 1e-9):
                    signed = direction * pwm
                    command = ((0, signed, 0) if axis == 1
                               else (signed, 0, 0))
                    choices.append((command, speed,
                                    direction * speed * self.dt))
        return choices

    def _segment_clear(self, a, b, workers):
        depth = self.width / 2 + self.margin + self.allowance
        if not self.pass_beside and min(self.side * (self.line - a[1]),
               self.side * (self.line - b[1])) < depth - 1e-9:
            return False
        pad = self.radius + self.margin + self.allowance
        return not any(swept_intersects(
            a, b, p, self.length / 2 + pad, self.width / 2 + pad
        ) for p in workers)

    def _axis_route(self, start, target, axis, workers, direction=1):
        """Bounded shortest-step search on calibrated PWM increments.

        Each edge is a full dt command; do not snap onto the target.
        Returns (first command, nominal speed, step count, reached pose).
        """
        origin, goal = start[axis], target[axis]
        tolerance = (cfg.GUARD_Y_TOLERANCE if axis == 1
                     else self.tolerance)
        eps = (tolerance if axis == 1
               else tolerance / math.sqrt(2))
        if abs(goal - origin) <= eps + 1e-9:
            return None, 0., 0, tuple(start)
        actions = self._actions(axis, direction)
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

    def _path(self, robot, target, worker, projected, other_workers=(),
              direction=1):
        """Plan a safe lateral alignment, then a longitudinal approach."""
        workers = (*(() if self._line_side else (worker, projected)), *other_workers)
        lateral = self._axis_route(robot, target, 1, workers, direction)
        if lateral is None:
            return None
        lateral_cmd, lateral_speed, lateral_steps, lateral_end = lateral
        longitudinal = self._axis_route(
            (robot[0], lateral_end[1]), target, 0, workers, direction
        )
        if longitudinal is None:
            return None
        longitudinal_cmd, longitudinal_speed, longitudinal_steps, end = longitudinal
        if abs(end[0]-target[0]) > self.tolerance + 1e-9:
            return None
        if abs(end[1]-target[1]) > cfg.GUARD_Y_TOLERANCE + 1e-9:
            return None
        if lateral_steps:
            return lateral_cmd, lateral_speed, (
                lateral_steps + longitudinal_steps
            ) * self.dt
        if longitudinal_steps:
            return longitudinal_cmd, longitudinal_speed, (
                lateral_steps + longitudinal_steps
            ) * self.dt
        return (None, 0.0, 0.0)

    def _can_wait_for_forward_step(self, robot, target, worker, projected,
                                   other_workers=(), direction=1):
        """Do not overshoot an uncalibrated longitudinal axis.

        A wait is CUT_IN, not HOLD; only permitted for small positive X error
        and an already clear lateral position.
        """
        forward = [
            direction * a[2] for a in self._actions(0, direction)
            if direction * a[2] > 0
        ]
        if (not forward or
                _exceeds_lateral_tolerance(robot[1], target[1])):
            return False
        return (0 < direction * (target[0] - robot[0]) < min(forward)
                and self._segment_clear(robot, robot, (worker, projected, *other_workers)))

    def estimate_nominal_eta(self, worker, robot, direction=1):
        """Offline estimated time based on measured average speeds.
        Returns None if geometry or an axis route is invalid.
        Does not include acceleration, braking, drift or sensing delays.
        """
        try:
            r = tuple(map(float, robot))
            p = tuple(map(float, worker))
            if len(r) != 2 or len(p) != 2 or not all(map(math.isfinite, r + p)):
                return None
            target, projected = self._guard_geometry(
                p, self.guard_y, r[0], fallback_y=r[1],
                direction=direction)
            if target is None:
                return None
            if self.side * (self.line - r[1]) < self.width / 2 + self.margin + self.allowance:
                return None
            pad = self.radius + self.margin + self.allowance
            if swept_intersects(r, r, p, self.length / 2 + pad, self.width / 2 + pad):
                return None
            if (abs(r[0]-target[0]) <= self.tolerance
                    and abs(r[1]-target[1]) <= cfg.GUARD_Y_TOLERANCE):
                return 0.0 if self._segment_clear(r, r, (p, projected)) else None
            planned = self._path(r, target, p, projected,
                                 direction=direction)
            return None if planned is None else planned[2]
        except (TypeError, ValueError, OverflowError):
            return None

    def update(self, prediction, robot, *, robot_valid, area_clear,
               other_workers=(), direction=1):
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
        if isinstance(direction, bool) or direction not in (-1, 1):
            return stop("invalid_motion_direction")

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
        if self.pass_beside:
            other_workers = ()                           # 다른 사람이 있어도 멈추지 않고 막으러 감 (SideGuard)
        pad = self.radius + self.margin + self.allowance
        if any(swept_intersects(r,r,p,self.length/2+pad,self.width/2+pad)
               for p in other_workers):
            return stop("other_worker_clearance_violation")

        if prediction.cutin_request and not self.active:
            self._line_side = self._no_room(tuple(map(float, prediction.worker_position)))
            entry_target, _ = self._guard_geometry(
                prediction.worker_position, robot_x=r[0], fallback_y=r[1],
                direction=direction
            )
            self.guard_y = self.goal_y = r[1] if entry_target is None else entry_target[1]
            if self.pass_beside:
                self._keep_near_line(r[1])               # 테이프 가까이 놓고 시작하면 옆걸음 없이 그대로 전진
            self._lateral_aligned = not _exceeds_lateral_tolerance(
                r[1], self.guard_y
            ) or (self.pass_beside and abs(r[1] - self.goal_y) <= cfg.GUARD_RESTEP      # 조금 벗어난 것은 전진하면서 맞춤
                  and self._depth(r[1]) <= self._max_depth(tuple(map(float, prediction.worker_position))))
            self._expected_y = None
            self._clear_slide()
            if self._line_side:
                self._go_line_side(r[1])
            self.active = True

        if self.active and prediction.clear_confirmed and not prediction.cutin_request:
            self.active = False
            self.guard_y = None
            self._longitudinal_standoff = self._line_side = False
            self._lateral_aligned = False
            self._expected_y = None
            return result("RELEASE", "risk_cleared_stop_no_return")

        if not self.active:
            return result("NORMAL", "normal_handoff")

        if self._depth(r[1]) < (0 if self.pass_beside else self.width / 2 + self.margin + self.allowance):
            return stop("road_boundary_clearance")
        if prediction.worker_position is not None:
            self._worker = tuple(map(float, prediction.worker_position))
            if (self.guard_y is not None and not self._line_side and not self._longitudinal_standoff
                    and self._no_room(self._worker, self.guard_y)):
                self._go_line_side(r[1])                 # 작업자가 다가와 옆에 틈이 없어짐
        if self.guard_y is None or not self.lateral_pose_valid(r[1]):
            return stop("lateral_drift_stop")
        if self.pass_beside and self._settle(r[1]):
            return result("CUT_IN", "wait_side_stop")
        if not _exceeds_lateral_tolerance(r[1], self.guard_y):
            self._lateral_aligned = True
        try:
            p = prediction.worker_position
            target, projected = self._guard_geometry(
                p, self.guard_y, r[0], direction=direction)
        except (TypeError, ValueError, OverflowError):
            return stop("invalid_target")
        pad = self.radius + self.margin + self.allowance
        if not self._line_side and swept_intersects(r, r, p, self.length / 2 + pad, self.width / 2 + pad):
            return stop("current_clearance_violation", target)
        if target is None:
            return stop("insufficient_guard_space")
        if self.pass_beside and self._lateral_aligned:
            r = (r[0], self.guard_y)                     # 옆으로 조금 벗어난 것은 guard.py가 전진하면서 맞춤

        if (abs(r[0]-target[0]) <= self.tolerance
                and self._lateral_aligned):
            if not self._segment_clear(r, r, (*(() if self._line_side else (p, projected)), *other_workers)):
                return stop("predicted_clearance_violation", target)
            return result("HOLD", "target_reached", target, eta=0.0)

        if (direction == 1
                and target[0] - r[0] < -self.tolerance / math.sqrt(2)
                and not cfg.BACKWARD_SPEED_CALIBRATION):
            # A small backward error (e.g. a discrete step or vision jitter)
            # must never cause an unmeasured reverse pulse. Wait in place
            # if it fits within one forward sample and the strip is clear.
            steps = [a[2] for a in self._actions(0, direction) if a[2] > 0]
            if (self._lateral_aligned and steps
                    and r[0]-target[0] <= min(steps)
                    and self._segment_clear(r, r, (p, projected, *other_workers))):
                return result("CUT_IN", "wait_reverse_unmeasured", target)
            return stop("backward_speed_unmeasured", target)

        planned = self._path(
            r, target, p, projected, other_workers, direction)
        if planned is None:
            if self._can_wait_for_forward_step(
                    r, target, p, projected, other_workers, direction):
                return result("CUT_IN", "wait_for_calibrated_step", target)
            return stop("no_calibrated_clear_path", target)

        cmd, speed, eta = planned
        if cmd is None:
            if not self._segment_clear(r, r, (*(() if self._line_side else (p, projected)), *other_workers)):
                return stop("predicted_clearance_violation", target)
            return result("HOLD", "target_reached", target, eta=0.0)
        if cmd[1]:
            if not self._sideways:
                self._sideways, self._lateral_from = True, r[1]
            self._expected_y = (
                r[1] + math.copysign(speed, cmd[1]) * self.dt
            )
        return result("CUT_IN", "guard_move", target, cmd, speed, eta)

    def lateral_pose_valid(self, robot_y):
        """Check each commanded lateral step, then hold within the final tolerance."""
        y = float(robot_y)
        if not math.isfinite(y):
            return False
        if self.pass_beside:                             # 옆으로 밀려도 멈추지 않음 (SideGuard)
            self._expected_y = None
            if self._lateral_aligned and _exceeds_lateral_tolerance(y, self.guard_y):
                ok = self._fits(y) and self._depth(y) >= self.width/2      # 작업자와 안 닿고 몸이 차선 안
                if ok:
                    self.guard_y = y                     # 밀린 줄로 계속
                elif abs(y - self.goal_y) > cfg.GUARD_RESTEP:
                    self.guard_y, self._lateral_aligned = self.goal_y, False      # 옆걸음으로 되돌아감
            return True
        if self._expected_y is not None:
            if _exceeds_lateral_tolerance(y, self._expected_y):
                return False
            self._expected_y = None
        if (self._lateral_aligned and self.guard_y is not None
                and _exceeds_lateral_tolerance(y, self.guard_y)):
            return False
        return True

def test_right_ultrasonic():
    """Standalone Raspberry Pi test: sensor + printed warnings, no motors/outputs."""
    warning = RightProximityWarning()
    print("RIGHT ULTRASONIC: TRIG BCM 23, ECHO BCM 24 (Ctrl+C to quit)")
    print("Diagnostic only: buzzer/LED levels are printed, not physically driven.")
    try:
        with RightUltrasonicSensor() as sensor:
            while True:
                result = warning.update(sensor.read_cm())
                distance = ("UNKNOWN / OUT OF RANGE" if not result.sensor_valid
                            else f"{result.distance_cm:.2f} cm")
                print(f"distance={distance} | near={result.proximity_detected} "
                      f"| buzzer={'ON' if result.buzzer_on else 'OFF'} "
                      f"| red_led={'ON' if result.red_led_on else 'OFF'}",
                      flush=True)
                time.sleep(0.1)
    except KeyboardInterrupt:
        print("\nUltrasonic test stopped.")
    return 0


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Side protection diagnostics (no motor output)")
    parser.add_argument("--ultrasonic-test", action="store_true",
                        help="Read BCM 23/24 and print warning outputs")
    args = parser.parse_args()
    if args.ultrasonic_test:
        raise SystemExit(test_right_ultrasonic())
    parser.print_help()
