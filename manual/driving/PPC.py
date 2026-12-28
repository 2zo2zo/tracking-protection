# 설선환 · 모드 1 작업자 추종 및 제어권 전환
"""모드 1 추종 제어. 차선 좌표 입력은 요구 속도, 실차 시험은 제한된 모터 명령을 반환한다."""
from abc import ABC, abstractmethod
from dataclasses import dataclass
from math import cos, dist, hypot, isfinite, radians, sin
from typing import Literal


def finite(*values):
    return all(type(v) in (int, float) and isfinite(v) for v in values)


@dataclass(frozen=True)
class Config:
    # Simulation defaults, SI units. Tune on the test track before integration.
    gap: float = 0.50  # 전방 카메라 기준 작업자 거리 [m]
    danger_width: float = 0.10
    hysteresis: float = 0.05
    margin: float = 0.165 / 2 + 0.03  # 차체 반폭 + 임시 여유 [m]
    kp_x: float = 1.6
    kd_x: float = 0.3
    kp_y: float = 1.6
    max_speed: float = 0.40
    max_age: float = 0.25
    max_heading_deg: float = 15.0
    warmup: int = 4
    single_lane_speed: float = 0.10  # 한쪽 차선만 관측될 때의 임시 상한 [m/s]
    gap_deadband: float = 0.05  # 목표 추종 거리 허용 오차 [m]
    lateral_deadband: float = 0.03  # 좌우 정렬 허용 오차 [m]

    def __post_init__(self):
        values = vars(self).values()
        if (not finite(*values) or min(values) < 0
                or min(self.gap, self.max_age, self.max_speed, self.danger_width,
                       self.hysteresis, self.margin) == 0
                or self.gap_deadband >= self.gap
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


def _follow_axes(cfg, x, dy, rel_vx=0.0, lane_vy=0.0):
    hold_x = x <= cfg.gap + cfg.gap_deadband + 1e-9
    forward = 0.0 if hold_x else max(0.0, cfg.kp_x * (x - cfg.gap) + cfg.kd_x * rel_vx)
    left = 0.0 if abs(dy) <= cfg.lateral_deadband + 1e-9 else cfg.kp_y * dy + lane_vy
    return forward, left, hold_x


def floor_preview(position, *, captured_at, now, cfg=Config(), lateral_only=False, allow_reverse=False) -> Result:
    """차선 없는 바닥 실험용. 매 프레임 기체 상대좌표만 사용한다."""
    if not finite(captured_at, now) or not 0 <= now - captured_at <= cfg.max_age:
        return Result("STOP", "invalid_time")
    if position is None:
        return Result("STOP", "no_measurement")
    x, y = position
    if not finite(x, y) or x <= 0:
        return Result("STOP", "invalid_coordinates")
    vx, vy, _ = _follow_axes(cfg, x, y)
    if allow_reverse and not lateral_only and x < cfg.gap - cfg.gap_deadband - 1e-9:
        # 근거리에서는 횡이동 없이 직선으로만 거리를 확보한다.
        vx, vy = cfg.kp_x * (x - cfg.gap), 0.0
    if lateral_only:
        vx = 0.0  # 속도 제한과 모터 변환 전에 종방향 성분을 제거한다.
    scale = max(1.0, hypot(vx, vy) / cfg.max_speed)
    if not finite(scale):
        return Result("STOP", "check_velocity")
    return Result("FOLLOW", "floor", vx / scale, vy / scale)


class Mode1Controller:
    """Keep one instance per session. Pass capture time and now on the same clock."""

    @staticmethod
    def for_floor(motor=None, **options):
        """실차와 모터 없는 시험용 세션. 한 번 생성하고 종료 시 close()를 호출한다."""
        # 하드웨어 감시 스레드는 실차 경로를 선택한 경우에만 불러온다.
        if __package__:
            from .floor_trial import FloorTrial
        else:
            from floor_trial import FloorTrial
        return FloorTrial(motor, **options)

    def __init__(self, config=Config()):
        self.cfg = config
        self.worker_id = None
        self.last_t = None
        self.last_both = None
        self.samples = 0
        self.sequence = 0
        self.pending = None
        self.phase: Literal["FOLLOW", "HANDOVER", "CUT_IN", "RETURN"] = "FOLLOW"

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
        # Process acknowledgements even if the current frame is missing.
        if self.phase == "HANDOVER" and type(ack_id) is int and ack_id == self.pending:
            self.phase = "CUT_IN"
        if self.phase == "CUT_IN" and type(done_id) is int and done_id == self.pending:
            self.phase = "RETURN"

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
            self.last_both = None
            return self._stop("lane_lost")
        mode = robot.get("lane_mode", "both")
        single = mode in ("left_only", "right_only")
        width = robot.get("lane_width")
        if single:
            # A rejected pair can leave a non-null but unreliable width.
            if self.last_both is None or now - self.last_both[0] > cfg.max_age:
                return self._stop("single_lane_unconfirmed")
            width = self.last_both[1]
        elif mode != "both":
            self.last_both = None
            return self._stop("lane_lost")
        if not isinstance(worker, dict) or worker.get("src") != "meas":
            return self._stop("no_measurement")
        tid = worker.get("id")
        if type(tid) is not int or self.worker_id not in (None, tid):
            return self._stop("check_worker_id")

        e, psi = robot.get("y"), robot.get("psi_deg")
        x, y, rel_vx, lane_vy = (worker.get(k) for k in ("x", "y", "vx", "vy"))
        if not finite(e, width, psi, x, y, rel_vx, lane_vy):
            return self._stop("invalid_coordinates")
        edge = width / 2 - cfg.danger_width
        if width <= cfg.danger_width + max(2 * cfg.margin, cfg.hysteresis):
            return self._stop("invalid_lane_width")
        if x <= 0 or abs(psi) > cfg.max_heading_deg:
            return self._stop("check_pose")

        if not single:
            self.last_both = (t, width)
        self.worker_id = tid
        if fresh:
            self.samples += 1

        handover = self._handover(y, edge)
        if handover is not None:
            return handover

        low, high = -width / 2 + cfg.margin, edge - cfg.margin
        if not low - 1e-9 <= e <= high + 1e-9:
            return self._stop("outside_follow_area")

        # Ignore initial Kalman velocity estimates, but check danger immediately.
        ready = self.samples > cfg.warmup
        eta = (edge - y) / lane_vy if ready and lane_vy > 0 else None
        forward, left, hold_x = _follow_axes(
            cfg, x, y - e, rel_vx if ready else 0.0, lane_vy if ready else 0.0)
        # Bound lateral motion even with feedforward.
        left = min(cfg.kp_y * (high - e), max(cfg.kp_y * (low - e), left))
        limit = min(cfg.max_speed, cfg.single_lane_speed) if single else cfg.max_speed
        if limit == 0:
            return self._stop("single_lane_disabled")
        scale = max(1.0, hypot(forward, left) / limit)
        # Assume positive heading is counterclockwise from the lane direction.
        a = radians(psi)
        c, s = cos(a), sin(a)
        # Heading compensation must not reintroduce body vx while holding.
        vx = 0.0 if hold_x else (forward * c + left * s) / scale
        vy = (left * c - forward * s) / scale
        if not finite(vx, vy) or vx < -1e-9:
            return self._stop("check_velocity")
        return Result("FOLLOW", "single_lane" if single else "tracking", max(0.0, vx), vy, entry_eta=eta)

    def _handover(self, y, edge) -> Result | None:
        # Use lane coordinates, including workers already across the left line.
        if y >= edge - 1e-9 and self.phase == "FOLLOW":
            self.sequence += 1
            self.pending = self.sequence
            self.phase = "HANDOVER"

        if self.phase == "HANDOVER":
            return Result("HANDOVER", "danger", request_id=self.pending)
        if self.phase == "CUT_IN":
            return Result("CUT_IN", "external_control", request_id=self.pending)
        if self.phase == "RETURN":
            if y > edge - self.cfg.hysteresis + 1e-9:
                return self._stop("await_return")
            self.phase = "FOLLOW"
            self.pending = None
            self.samples = 0
        return None


def overlaps(previous, current):
    """연속 프레임에서 사람 박스가 완전히 다른 곳으로 바뀌는지 확인한다."""
    return (max(previous[0], current[0]) < min(previous[2], current[2])
            and max(previous[1], current[1]) < min(previous[3], current[3]))


def _box_iou(a, b):
    """발이 화면 밖으로 잘려도 박스의 겹치는 면적으로 기존 후보를 찾는다."""
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return intersection / (area_a + area_b - intersection)


def select_worker(candidates, previous=None, *, rechecking=False):
    """(검출 박스, 기체 기준 좌표 또는 None) 목록에서 최후방 작업자를 선택한다."""
    matched = None
    if previous is not None:
        # 접점이 없는 박스까지 포함해야 가려진 대상 대신 다른 사람을 고르지 않는다.
        matches = [c for c in candidates if overlaps(previous, c[0]["bbox"])]
        if not matches:
            return None, None, False
        matched = max(matches, key=lambda c: _box_iou(previous, c[0]["bbox"]))
        if matched[1] is None:
            return None, None, False
        if rechecking:
            return matched[0], matched[1], False

    valid = [c for c in candidates if c[1] is not None]
    if not valid:
        return None, None, False
    selected = min(valid, key=lambda c: (c[1][0], c is not matched, abs(c[1][1]), c[1][1]))
    return selected[0], selected[1], previous is not None and selected is not matched


def yaw_command(error_deg):
    """왼쪽으로 틀어진 차체에는 오른쪽 회전을 준다. 단위는 모터 명령값."""
    if abs(error_deg) <= 2:
        return 0
    return max(-6, min(6, round(-error_deg)))


class FloorControl(ABC):
    """실차 시험 상태와 제어 연산. 시간 감시와 모터 출력은 FloorTrial에서 담당한다."""

    def __init__(self, *, retry_once=False, seconds=None,
                 continuous=False, auto_resume=False, allow_reverse=False,
                 lane_yaw=False):
        if lane_yaw and not continuous:
            raise ValueError("차선 회전 보정에는 연속 시험이 필요합니다.")
        self.lane_yaw = lane_yaw
        if allow_reverse and not continuous:
            raise ValueError("후진은 연속 시험에서만 가능합니다.")
        self.allow_reverse = allow_reverse
        self.reverse_pending = False
        self.reverse_remaining = 1.0  # 남은 후진 허용 시간 [s]
        if auto_resume and (not continuous or retry_once):
            raise ValueError("반복 재출발은 연속 시험에서 1회 재출발과 별도로 사용하세요.")
        self.auto_resume = auto_resume
        if continuous and seconds is not None:
            raise ValueError("연속 추종에는 전체 시험 시간을 지정하지 않습니다.")
        if seconds is None:
            seconds = 1
        if type(seconds) is not int or seconds not in (1, 2, 5):
            raise ValueError("시험 시간은 1초, 2초 또는 5초만 가능합니다.")
        self.continuous = continuous
        self.cfg = Config(gap_deadband=.06, lateral_deadband=.04) if continuous else Config()
        self.seconds = None if continuous else seconds
        self.retry_once = retry_once
        self.extra_miss = False
        self.started = False
        self.switching = False
        self.best_abs_y = None
        self.drift_frames = 0
        self.armed = False
        self.command = (0, 0, 0)
        self.status = "SPACE to arm"

    def in_follow_range(self, x, y):
        return (.30 if self.allow_reverse else .40) <= x <= 1.0 and abs(y) <= .25

    @property
    def rechecking(self):
        return self.started and self.count < 3 and not self.switching

    def next_box(self, previous, target, position, switched, state):
        # 범위 밖에서도 기존 대상의 박스를 연결해 복귀 시 재확인한다.
        keep_box = (self.auto_resume and self.started and state == "LOST/RANGE"
                    and previous is not None and not switched)
        if self.armed and position is not None and (self.count or keep_box):
            return target["bbox"]
        return previous if self.started else None

    def _begin(self, now):
        self.last_capture = now
        self.end = self.last_capture + 3.0  # 검출 대기 제한
        self.count = 0
        self.armed = True
        self.status = "WAIT 0/3"
        self.wait_reason = "NO FRAME"

    def _stop(self, reason):
        self.armed = False
        self.status = reason
        self.command = (0, 0, 0)
        self._brake()

    def _pause(self, reason):
        """자동 모드에서만 정지 후 새 좌표 3개를 기다린다."""
        if not self.auto_resume:
            self._stop(reason)
            return
        if self.command != (0, 0, 0):
            self._brake()
        self.command = (0, 0, 0)
        self.status = reason
        self.count = 0
        self.switching = False
        self.reverse_pending = False

    def _expire(self, now):
        if not self.armed:
            return
        if self.started:
            if self.end is not None and now >= self.end:
                self._stop(f"DONE {self.seconds}s")
            elif self.command[0] < 0 and now - self.last_update_at >= self.reverse_remaining:
                self.reverse_remaining = 0.0
                self._pause("REVERSE LIMIT")
            elif now - self.last_update_at >= .25 and (self.count or not self.auto_resume):
                if self.command[0] < 0:
                    self.reverse_remaining -= now - self.last_update_at
                self._pause("FRAME TIMEOUT")
        elif not self.auto_resume and now >= self.end:
            self._stop("WAIT TIMEOUT " + self.wait_reason)

    def _step(self, position, captured_at, command, now, *, missed, switched, yaw_error):
        self._expire(now)
        if not self.armed:
            return self.status, self.command

        if self.command[0] < 0:
            self.reverse_remaining -= now - self.last_update_at
        tracking = self.status in ("RUN", "HOLD", "REV WAIT", "REVERSE")
        x, y = position if position is not None else (0, 0)
        near = self.allow_reverse and x < self.cfg.gap - self.cfg.gap_deadband - 1e-9
        reason = None
        if not self.last_capture < captured_at <= now or now - captured_at >= .25:
            reason = "STALE"
        elif position is None:
            reason = "NO TARGET"
        elif not self.in_follow_range(x, y):
            reason = "RANGE"
        elif self.lane_yaw and (yaw_error is None or not isfinite(yaw_error)):
            reason = "NO LANE"
        elif command is None:
            reason = "INVALID"

        elif command[0] < 0 and (not near or command[1:] != (0, 0)):
            reason = "INVALID REVERSE"
        elif near and command[0] >= 0:
            reason = "INVALID CLOSE"

        elif near and self.reverse_remaining <= 0:
            reason = "REVERSE LIMIT"

        if reason:
            self.reverse_pending = False

        # 미검출 중에는 정지한 채 유효 프레임만 기다린다. 시험 종료 시각은 유지한다.
        can_retry = (tracking and self.retry_once) or self.extra_miss
        if self.started and missed and reason == "NO TARGET" and can_retry:
            self.extra_miss = tracking and self.retry_once and self.continuous
            if tracking:
                self.retry_once = False
                self.command = (0, 0, 0)
                self._brake()
            # 검출 유실로 정지한 구간과 재출발 후의 횡오차를 이어서 세지 않는다.
            if self.continuous:
                self.best_abs_y = None
                self.drift_frames = 0
            self.switching = False
            self.status = "RECHECK 0/3"
            self.count = 0
            self.last_capture = captured_at
            self.last_update_at = now
            return self.status, self.command

        self.extra_miss = False
        # 자동 재출발 중에도 ID가 바뀌면 새 위치에서 3프레임 확인을 다시 시작한다.
        if switched and not reason:
            if self.started and not tracking and not self.switching and not self.auto_resume:
                reason = "TARGET SHIFT"
            else:
                if tracking:
                    self._brake()
                self.command = (0, 0, 0)
                self.reverse_pending = False
                self.best_abs_y = None
                self.drift_frames = 0
                self.count = 0
                tracking = False
                self.switching = self.started
                self.last_position = position

        if self.started and not tracking and not reason:
            if dist(position, self.last_position) > .10:
                if self.auto_resume:
                    # 기존 박스와 연결된 대상이 이동했으면 새 위치부터 다시 확인한다.
                    self.last_position = position
                    self.count = 0
                else:
                    reason = "TARGET SHIFT"
            elif not self.continuous and command == (0, 0, 0):
                reason = "HOLD"

        if reason:
            if self.started:
                if reason in ("STALE", "NO LANE", "NO TARGET", "RANGE", "TARGET SHIFT", "REVERSE LIMIT"):
                    if reason in ("NO TARGET", "RANGE"):
                        reason = "RECHECK 0/3" if self.auto_resume and missed else "LOST/RANGE"
                    self._pause(reason)
                else:
                    self._stop(reason)
            else:
                self.count = 0
                self.wait_reason = reason
                self.status = "WAIT " + reason
            return self.status, self.command

        if not tracking:
            if captured_at - self.last_capture >= .25:
                self.count = 0
            self.count += 1
            self.wait_reason = f"{self.count}/3"
            prefix = "SWITCH " if self.switching else ("RECHECK " if self.started else "WAIT ")
            self.status = prefix + self.wait_reason
            if self.started:
                self.last_update_at = now
        self.last_capture = captured_at
        if self.count < 3:
            return self.status, self.command

        self.switching = False
        if self.auto_resume and self.reverse_remaining <= 0 and not near:
            # 후진 제한 이후에는 44cm 이상에서 3프레임 확인한 뒤에만 다시 허용한다.
            self.reverse_remaining = 1.0
        # 움직이는 작업자도 횡오차가 커질 수 있어 AUTO는 범위 안에서 계속 보정한다.
        vx, vy, _ = command
        if self.continuous and vy == 0:
            self.best_abs_y = None
            self.drift_frames = 0
        elif self.seconds == 5 or (self.continuous and not self.auto_resume):
            error = abs(y)
            if self.best_abs_y is None or error < self.best_abs_y:
                self.best_abs_y = error
            if error >= self.best_abs_y + .03 - 1e-9 and error > .03:
                self.drift_frames += 1
            else:
                self.drift_frames = 0
            if self.drift_frames >= 2:
                self._stop("Y DRIFT")
                return self.status, self.command

        if not self.continuous and vx == 0 and vy == 0:
            self._stop("HOLD")
            return self.status, self.command

        self.last_position = position
        if not self.started:
            self.started = True
            self.end = None if self.continuous else now + self.seconds
        self.last_update_at = now
        # 방향 전환 직전에는 정지하고 다음 프레임에서 근접 여부를 재확인한다.
        if vx < 0 and self.command[0] >= 0 and not self.reverse_pending:
            self.reverse_pending = True
            self.command = (0, 0, 0)
            self.status = "REV WAIT"
            self._brake()
            return self.status, self.command
        self.reverse_pending = False
        if vx == 0 and vy == 0:
            if self.status != "HOLD":
                self._brake()
            self.command = (0, 0, 0)
            self.status = "HOLD"
        else:
            # 회전 여유를 먼저 확보하고 네 바퀴 모두 절댓값 20 이내로 제한한다.
            wz = yaw_command(yaw_error) if self.lane_yaw and vx >= 0 else 0
            scale = max(1, (abs(vx) + abs(vy)) / (20 - abs(wz)))
            self.command = (int(vx / scale), int(vy / scale), wz)
            self.status = "REVERSE" if vx < 0 else "RUN"
            self._drive()
        return self.status, self.command

    @abstractmethod
    def _brake(self):
        """모터 정지 요청."""

    @abstractmethod
    def _drive(self):
        """제한한 self.command를 모터에 전달."""
