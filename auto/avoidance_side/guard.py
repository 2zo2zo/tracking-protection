# 모드 2 방호 연결: 카메라 좌표 결과 → prediction_side·cutin_side(판단) → 모터값. main/control.py의 AUTO가 씀

# 12.28 최초 생성

# 쓰는 법 : guard = SideGuard(set_led, set_buzzer)  →  매 프레임 guard.step(...)  →  None이면 라인 추적, 아니면 (모터값 4개, (앞 속도, 왼쪽 속도))
# 우측 근접은 일시 정지. 해제 시 차선 추적기가 현재 진행 방향으로 다시 운전한다.
# 좌표 : x = 로봇 중심에서 앞 +, y = 차선 가운데가 0, 왼쪽 + (팀원 코드와 같음). 차선 = 왼쪽 테이프 바깥쪽 끝
import math
import sys
import time
from pathlib import Path

_DIR = str(Path(__file__).resolve().parent)
_ROOT = str(Path(__file__).resolve().parents[2])
_other = sys.modules.get("config")
_local_import = _DIR in sys.path
# Share the local config with the runner and controller. Temporarily
# shadow a different project's config only for these imports.
if _other is not None and Path(getattr(_other, "__file__", "") or "").resolve() != Path(_DIR)/"config.py":
    sys.modules.pop("config", None)
sys.path.insert(0, _DIR)
sys.path.insert(0, _ROOT)
try:
    import config as cfg
    from cutin_side import (CutinSide, guard_warning_led, RIGHT_ALERT_DISTANCE_CM,
                            RIGHT_ULTRASONIC_OUT_OF_RANGE_CM, swept_intersects, select_pwm)
    from coordinate_transform import (tracking_payload_preview, CoordinateResultBridge,
                                      MQGuardAdapter)
    from prediction_side import (
        CUTIN_DISTANCE, PredictionResult, PredictionSide, select_most_dangerous
    )
finally:
    sys.path.remove(_ROOT)
    sys.path.remove(_DIR)
    if _other is not None:
        sys.modules["config"] = _other
    elif not _local_import:
        sys.modules.pop("config", None)

# ---- 임시값 (로봇에서 시험하며 조정) ----
WORKER_RADIUS = 0.04    # 작업자 모형 반경 [m]
REAR_ID = 100000        # 후방 카메라가 본 사람은 번호에 이만큼 더함 (전방 번호와 안 겹치게)
MARGIN = 0.01           # 로봇과 작업자, 로봇과 차선 사이 여유 [m]
FORECAST = 1.0          # 지금 속도로 이 시간 안에 20cm 안으로 들어오면 미리 끼어듦 [s]
MAX_AGE = 0.5           # 이보다 오래된 사람 찾기 결과는 쓰지 않음 [s]


class _RightPause:
    """Keep a right-side proximity stop separate from a latched safety fault.

    Distances at both adapter inputs are metres. A missing echo can never
    release an existing stop. The caller must also validate the new scene.
    """
    def __init__(self):
        self.direction = None
        self.stop_t = None
        self.last_sample = None
        self.near_seen = False

    @property
    def pending(self):
        return self.direction is not None

    def check(self, cut, metres, now, sample_t, direction, max_age):
        reason = None
        cm = None
        try:
            if isinstance(sample_t, bool) or not math.isfinite(sample_t) or not (
                    0 <= now - sample_t <= max_age) or (
                    self.last_sample is not None and sample_t < self.last_sample):
                reason = "stale_right_sensor"
            else:
                self.last_sample = sample_t
                if metres is not None:
                    if isinstance(metres, bool) or not math.isfinite(metres) or not (
                            0 < metres * 100 < RIGHT_ULTRASONIC_OUT_OF_RANGE_CM):
                        reason = "invalid_right_sensor"
                    else:
                        cm = metres * 100
        except (ValueError, TypeError, OverflowError):
            reason = "invalid_right_sensor"
        warn = cut.update_right_warning(cm, now_ts=now)
        if cm is not None and cm <= RIGHT_ALERT_DISTANCE_CM:
            self.near_seen = True
            reason = "right_5cm" if RIGHT_ALERT_DISTANCE_CM == 5 else "right_proximity"
        if reason:
            if not self.pending:
                self.direction = direction
            self.stop_t = self.last_sample if self.last_sample is not None else now
        elif self.pending:
            if cm is None or sample_t <= self.stop_t:
                reason = "waiting_for_right_clear"
            elif direction != self.direction:
                reason = "waiting_for_original_direction"
        return warn, reason

    def resume(self):
        self.direction = self.stop_t = None
        self.near_seen = False


class SideGuard:
    def __init__(self, set_led=lambda on: None, set_buzzer=lambda on: None):
        self._set = {"led": set_led, "buzzer": set_buzzer}
        self._on = {"led": False, "buzzer": False}
        self.risk_level = None     # 뒤차 위험 단계 (None = 끊김). main이 넣어 줌. 받기만 함: 방호는 이 값으로 바뀌지 않음
        self.reset()

    def reset(self):
        """AUTO가 아닐 때 호출. 처음부터 다시 판단하고 LED와 부저를 끔."""
        line, side = cfg.LEFT_TAPE_OUTER_Y, 1
        self.pred = PredictionSide(
            line, side, cfg.GUARD_CLEAR_DISTANCE, cfg.CLEAR_HOLD, MAX_AGE,
            approach_distance=cfg.APPROACH_DISTANCE,
            activation_distance=cfg.GUARD_TRIGGER_DISTANCE
        )
        self.cut = CutinSide(line_y=line, road_side=side, robot_length=cfg.ROBOT_LENGTH, robot_width=cfg.ROBOT_WIDTH,
                             worker_radius=cfg.WORKER_RADIUS if cfg.WORKER_RADIUS is not None else WORKER_RADIUS,
                             margin=cfg.MIN_MARGIN if cfg.MIN_MARGIN is not None else MARGIN,
                             allowance=cfg.PATH_ALLOWANCE if cfg.PATH_ALLOWANCE is not None else 0.0, straight=True)
        self.why = ""              # 화면에 보일 이유 ("" = 방호 안 함)
        self._held = False         # 방호가 바퀴를 가지고 있는지
        self._at_target = False
        self._blind = False        # 막던 작업자가 카메라에서 사라져, 초음파에 잡힐 때까지 전진하는 중
        self._lane_lost = False    # 테이프를 놓쳐서 멈춰 있는 중
        self._beside = False       # 초음파로 작업자 옆에 선 것을 확인하고 막는 중
        self._gone_since = None    # 막는 중 초음파에서 작업자가 사라진 시각
        self._target_worker_id = None
        self._last_target_prediction = None
        self._last_target_seen_t = None
        self._worker_loss_since = None
        self._worker_loss_direction = None
        self._worker_loss_travel = 0.0
        self._worker_loss_lateral_travel = 0.0
        self._worker_loss_path_length = 0.0
        self._worker_clear_since = None
        self._worker_clear_confirmed = False
        self._last_guard_speed = 0.0
        self._last_guard_lateral_speed = 0.0
        self._last_step_t = None
        self._right = _RightPause()
        self.mode = "NORMAL"
        self._out = self._key = None
        self._write(False, False)

    def step(self, front, rear, direction, side_d, *, side_t=None, lane_step=None):
        """front, rear = 카메라별 좌표 결과 dict (main에서는 작업자만 worker_tracker 값으로 바뀌어 들어옴: auto/driving/receive.py). direction = 라인 추적의 진행 방향 (+1 앞, -1 뒤).
        side_d = 오른쪽 초음파 [m]. side_t = 측정한 monotonic 시각 [s].
        시각 생략 시 매번 새로 읽은 값을 전달한다. None 반환 시 차선 추적 명령을 사용한다.
        선택 사항인 lane_step(direction)은 차선 추적기가 이번 주기에 계산한 명령을 반환한다."""
        now = time.monotonic()
        if self._worker_loss_since is not None and self._last_step_t is not None:
            dt = max(0.0, now - self._last_step_t)
            self._worker_loss_travel += self._last_guard_speed * dt
            self._worker_loss_lateral_travel += (
                self._last_guard_lateral_speed * dt
            )
            self._worker_loss_path_length += (
                abs(self._last_guard_speed) +
                abs(self._last_guard_lateral_speed)
            ) * dt
        warn, pause = self._right.check(self.cut, side_d, now, now if side_t is None else side_t,
                                        direction, cfg.MQ_ULTRASONIC_MAX_AGE)
        try:
            front, rear = (d if d is not None and 0 <= now - d["t"] <= MAX_AGE else None for d in (front, rear))
            if self.mode == "CUT_IN":
                front, rear = self._fill_lane(front, rear, direction)
            view = front if direction == 1 else rear
            key = (view and view["t"], direction)        # 반대쪽 카메라만 새 화면이면 직전 판단을 유지 (같은 화면을 두 번 판단하면 오류로 멈춤)
            if key != self._key:
                if (view is None or isinstance(direction, bool)
                        or direction not in (-1, 1)
                        or (direction == -1
                            and not self._rear_coordinate_verified())):
                    self._worker_clear_since = None
                    self._worker_clear_confirmed = False
                else:
                    robot = view["robot"]
                    pose_valid = (
                        robot.get("ok") is True
                        and robot.get("y") is not None
                        and robot.get("psi_deg") is not None
                        and math.isfinite(float(robot["y"]))
                        and math.isfinite(float(robot["psi_deg"]))
                    )
                    self._update_worker_clear(
                        view, direction, pose_valid, now
                    )
            if isinstance(direction, bool) or direction not in (-1, 1):
                self._out, self._key = self._stop("invalid_direction"), None
            elif self.cut.fault:
                self._out, self._key = self._stop("latched_stop"), key
            elif pause:
                self._out, self._key = self._stop(pause, latch=False), None
            elif (self._blind or self._beside) and not self._right.pending and self._beside_worker(view, side_d, direction):
                self._out, self._key = self._hold_beside(side_d, now), None
            elif view is None:
                self._out, self._key = self._stop("no_person_data", latch=self._held and not self._right.pending), None
            elif self._right.pending and view["t"] <= self._right.stop_t:
                self._out, self._key = self._stop("waiting_for_new_frame", latch=False), None
            elif key != self._key:
                self._key, self._out = key, self._judge(front, rear, direction, now)
        except (TypeError, ValueError, KeyError, OverflowError, AttributeError) as exc:
            self._out, self._key = self._stop("invalid_input: " + str(exc)), None
        if (self._worker_loss_since is not None and not self._blind and not self._beside and self.why != "no_lane"
                and (now - self._last_target_seen_t > cfg.GUARD_WORKER_LOSS_GRACE
                     or self._worker_loss_path_length
                     > cfg.GUARD_WORKER_LOSS_MAX_TRAVEL)):
            self._out, self._key = self._stop("worker_lost"), None
        # Guard mode and proximity both drive the red warning callback.
        self._write(
            guard_warning_led(
                self.mode, now, warn.proximity_detected,
                worker_clear=self._worker_clear_confirmed,
            ),
            warn.buzzer_on,
        )
        # Keep the existing None handoff for main/control.py. A standalone
        # caller can also supply its normal lane controller explicitly.
        if self._out is None and self.mode == "NORMAL" and lane_step is not None:
            output = lane_step(direction)
        else:
            output = self._straighten(self._out, front if direction == 1 else rear, self.cut.guard_y, direction)
        self._last_guard_speed = (
            output[1][0] if isinstance(output, tuple) and len(output) == 2
            and isinstance(output[1], tuple) else 0.0
        )
        self._last_guard_lateral_speed = (
            output[1][1] if isinstance(output, tuple) and len(output) == 2
            and isinstance(output[1], tuple) else 0.0
        )
        self._last_step_t = now
        return output

    @staticmethod
    def _straighten(out, view, goal_y=None, direction=1):
        """막으러 직진하는 중에 한쪽 바퀴를 늦춰 차선과 나란하게 바로잡음 (각도: 왼쪽 +). 가던 줄(goal_y)에서 벗어났으면 그쪽으로 조금 틂.
        view = 진행 방향 카메라의 좌표. 후진(direction -1)이면 view의 y는 좌우가 반대이고, 왼쪽으로 가려면 오른쪽으로 틀어야 함."""
        if out is None or direction * out[1][0] <= 0 or not view or view["robot"]["ok"] is not True:
            return out
        psi = float(view["robot"].get("psi_deg") or 0.0)
        if goal_y is not None:
            psi -= direction * max(-cfg.GUARD_STEER_MAX, min(cfg.GUARD_STEER_MAX, cfg.GUARD_STEER * (goal_y - direction * view["robot"]["y"])))
        slow = min(cfg.GUARD_TURN_MAX, round(cfg.GUARD_TURN * abs(psi))) if math.isfinite(psi) else 0
        left, right = (0, slow) if psi * direction > 0 else (slow, 0)      # 왼쪽으로 틀어짐 → 전진이면 오른쪽, 후진이면 왼쪽 바퀴를 늦춤
        return [direction * max(0, abs(v) - s) for v, s in zip(out[0], (left, left, right, right))], out[1]

    @staticmethod
    def make_tracking_adapter(mq, cache):
        """Explicit MQ integration; caller owns the subscribed MQ and cache.

        Independent of the legacy camera step. Requires the verified physical
        parameters in config.py; from_team never publishes motor requests.
        Keep one adapter for the full AUTO session, not one per frame.
        """
        bridge = CoordinateResultBridge.from_config()
        adapter = MQGuardAdapter.from_team(bridge, mq=mq, cache=cache)
        if adapter.tracking_topics is None:
            raise ValueError("four_tracking_topics_required")
        return adapter

    def tracking_preview(self, states, *, now_ts=None):
        """Review new tracking topics without driving, changing state or GPIO.

        The existing AUTO caller still uses step(front, rear, direction, side_d).
        For a later MQ-based AUTO integration, use MQGuardAdapter with verified
        robot pose, source clock, corridor clearance and ultrasonic freshness.
        """
        now = time.monotonic() if now_ts is None else now_ts
        return tracking_payload_preview(states, now_ts=now,
            line_y=cfg.LEFT_TAPE_OUTER_Y, road_side=1)

    def _judge(self, front, rear, direction, now):
        if direction == -1 and not self._rear_coordinate_verified():
            return self._stop("rear_coordinate_unverified")
        poses = {}
        if front and front["robot"]["ok"] is True:
            poses[+1] = front["robot"]["y"]
        if rear and rear["robot"]["ok"] is True:
            poses[-1] = -rear["robot"]["y"]                  # 뒤를 보면 좌우가 반대
        robot_y = poses.get(direction)
        people = self._people(
            front if direction == 1 and 1 in poses else None,
            rear if direction == -1 and -1 in poses else None
        )
        if robot_y is None:
            self._lane_lost = True
            if self.mode == "CUT_IN" and not self._right.pending:      # 막으러 가는 중: 두 카메라 모두 놓쳐도 가던 대로 직진
                self._start_worker_loss(now, direction)
                out = self._advance_blind()
                if out:
                    return out
            return self._stop("no_lane", latch=False)        # 안 보이는 동안만 정지. 다시 보이면 이어서 막음
        lane_back, self._lane_lost = self._lane_lost, False
        robot_y = float(robot_y)
        pose = (front if direction > 0 else rear)["robot"]
        yaw = math.radians(float(pose.get("psi_deg", 0.)))
        if not math.isfinite(robot_y) or not math.isfinite(yaw):
            return self._stop("outside_work_lane")
        if abs(robot_y) > cfg.BOARD_WIDTH/2:             # 로봇 중심이 테이프를 넘음 (테이프에 가까운 것은 괜찮음: 차선에 붙어서 막음)
            return self._stop("lane_boundary_clearance")
        # Only a confirmed right clearance can finish a side encounter
        # when the worker is now in the camera blind spot. No prior fault
        # may be cleared here. Never replay a command from before the stop.
        resumed = self._right.near_seen
        if self._right.pending:
            if self.cut.active and not self.cut.lateral_pose_valid(robot_y):
                return self._stop("lateral_drift_stop")
            if resumed:
                self._held = self._at_target = False
                self._target_worker_id = None
                self._clear_target_memory()
                self.cut.reset()
                self.pred.reset()
            self._right.resume()
        if not people:
            if self._at_target:
                # At the worker's side the camera can lose sight of them.
                # Remain stationary until a real side encounter clears.
                return self._stop("waiting_for_right_sensor", latch=False)
            if self._held:
                return self._continue_lost_target(now, direction, robot_y)
            self.mode, self.why = "NORMAL", "resume_line_tracking" if resumed else ""
            return None

        t = people[0]["t"]
        best, all_ = select_most_dangerous(
            people, now_ts=now, max_age=MAX_AGE, snapshot_t=t,
            danger_distance=cfg.GUARD_TRIGGER_DISTANCE
        )
        if self._target_worker_id is not None:
            locked = next((worker for worker in all_
                           if worker.id == self._target_worker_id), None)
            if (locked is None and lane_back and not self._blind and not self._right.pending
                    and 0 < best.distance <= cfg.GUARD_TRIGGER_DISTANCE):
                # 테이프를 놓친 사이 작업자 번호가 바뀜 → 지금 보이는 작업자로 처음부터 다시 판단
                self._release()
            elif locked is None:
                if not self._start_worker_loss(now, direction):
                    return self._advance_blind() or self._stop("worker_lost")
                previous = self._last_target_prediction
                expected_x = previous.worker_position[0] - self._worker_loss_travel
                expected_y = (
                    previous.worker_position[1]
                    - self._worker_loss_lateral_travel
                )
                matches = [
                    worker for worker in all_
                    if math.hypot(
                        worker.x - expected_x,
                        worker.y - expected_y
                    ) <= cfg.GUARD_WORKER_REACQUIRE_RADIUS
                ]
                if len(matches) != 1:
                    return self._continue_lost_target(
                        now, direction, robot_y,
                        other_workers=[(worker.x, worker.y)
                                       for worker in all_],
                    )
                best = matches[0]
                self._target_worker_id = best.id
                self.pred.worker_id = best.id
                self._clear_worker_loss()
            else:
                best = locked
                if lane_back or (self.pred.last_t is not None and t - self.pred.last_t > MAX_AGE):
                    self.pred.reset()                    # 끊긴 동안의 기록을 이어 쓰면 오류로 멈춤
        elif not self._held and (best.id != self.pred.worker_id or (self.pred.last_t is not None and t - self.pred.last_t > MAX_AGE)):
            self.pred.reset()
        if self._target_worker_id is None or best.id == self._target_worker_id:
            self._clear_worker_loss()
        q = self.pred.update((best.x, best.y), t, best.id, now, distance=best.distance, will_enter_20cm=best.will_enter_20cm)
        if q.cutin_request and (self._target_worker_id is None
                                or best.id == self._target_worker_id):
            self._last_target_prediction = q
            self._last_target_seen_t = t
        c = self.cut.update(q, (0.0, robot_y), robot_valid=True, area_clear=True,
                            other_workers=[(w.x, w.y) for w in all_ if w.id != best.id],
                            direction=direction)
        if c.mode == "RELEASE":
            return self._release()
        if c.mode == "NORMAL":
            self.mode, self.why = "NORMAL", "resume_line_tracking" if resumed else ""
            return None
        self.mode = c.mode
        self._at_target = c.mode == "HOLD"
        self._held, self.why = True, c.reason
        if c.mode in ("CUT_IN", "HOLD") and self._target_worker_id is None:
            self._target_worker_id = best.id
        x, y, z = c.cmd
        if z or (x and y):
            return self._stop("unsupported_combined_command")
        # Do not bypass physical measurements/verification for AUTO.
        if (x or y) and not self._physical_guard_verified():
            return self._stop("physical_guard_not_verified")
        if x:
            return [x]*4, (math.copysign(c.nominal_speed, x), 0.0)
        if y:
            vy = math.copysign(c.nominal_speed, y)
            return [-y, y, y, -y], (0.0, vy)      # 좌전, 좌후, 우전, 우후
        return [0]*4, (0.0, 0.0)

    @staticmethod
    def _physical_guard_verified():
        return (cfg.HARDWARE_CONTROL_ENABLED is True
                and getattr(cfg, "COORDINATE_FRAME_VERIFIED", False) is True
                and getattr(cfg, "COORDINATE_ORIGIN_VERIFIED", False) is True
                and all(getattr(cfg, k, None) is not None for k in
                        ("STOP_DELAY", "STOP_DISTANCE", "WORKER_RADIUS",
                         "MIN_MARGIN", "PATH_ALLOWANCE"))
                and cfg.ROAD_SIDE == 1 and cfg.ROAD_LINE == cfg.LEFT_TAPE_OUTER_Y
                and cfg.PATH_ALLOWANCE >= cfg.STOP_DISTANCE >= 0)

    def _clear_worker_loss(self):
        self._worker_loss_since = None
        self._worker_loss_direction = None
        self._worker_loss_travel = 0.0
        self._worker_loss_lateral_travel = 0.0
        self._worker_loss_path_length = 0.0
        self._blind = False

    def _advance_blind(self):
        """막던 작업자가 카메라에서 사라짐 → 초음파에 잡힐 때까지 가던 방향으로 직진. 직진할 상황이 아니면 None (worker_lost로 정지).
        작업자가 가는 길에 있으면 부딪힘. 작업자가 차선까지 가면 (0cm) 여기 오기 전에 정지함 (invalid_or_blocked_input)."""
        cut, last, direction = self.cut, self._last_target_prediction, self._worker_loss_direction
        if direction not in (-1, 1) or last is None or not cut.active:
            return None
        x = last.worker_position[0]
        if direction * (x - self._worker_loss_travel) < -cfg.GUARD_BLIND_PASS:
            return self._stop("worker_not_beside")
        if not self._physical_guard_verified():
            return self._stop("physical_guard_not_verified")
        choice = select_pwm(cfg.FORWARD_SPEED_CALIBRATION if direction == 1 else cfg.BACKWARD_SPEED_CALIBRATION,
                            cut.speed_reference, cut.limit)
        if choice is None:
            return None
        pwm, speed = choice
        self._blind = self._held = True
        self.mode, self.why = "CUT_IN", "advance_until_right_sensor"
        return [direction*pwm]*4, (direction*speed, 0.0)

    def _beside_worker(self, view, side_d, direction):
        """초음파로 작업자 옆에 섰는지. 막는 중에는 막던 작업자가 다시 카메라에 보일 때까지 True."""
        if self._beside:
            back = view is not None and any(w["id"] + (REAR_ID if direction == -1 else 0) == self._target_worker_id and w["src"] == "meas" and w["in_lane"] for w in view["workers"])
            if back:                                         # 작업자가 앞서감 → 카메라로 처음부터 다시 판단
                self._release()
            return not back
        self._beside = side_d is not None and side_d <= cfg.GUARD_SIDE_DETECT
        return self._beside

    def _hold_beside(self, side_d, now):
        """작업자 옆에서 정지. 초음파에서 CLEAR_HOLD 동안 사라지면 방호 끝."""
        if side_d is not None and side_d <= cfg.GUARD_SIDE_DETECT:
            self._gone_since = None
        elif self._gone_since is None:
            self._gone_since = now
        elif now - self._gone_since >= cfg.CLEAR_HOLD:
            return self._release()
        self._blind, self._held, self._at_target = False, True, True
        self.mode, self.why = "HOLD", "worker_beside"
        return [0]*4, (0.0, 0.0)

    def _update_worker_clear(self, data, direction, robot_pose_valid, now):
        if not robot_pose_valid:
            self._worker_clear_since = None
            self._worker_clear_confirmed = False
            return
        sign = 1 if direction == 1 else -1
        measured = []
        for worker in data["workers"]:
            if worker["src"] != "meas":
                continue
            y = sign * float(worker["y"])
            vy = float(worker["vy"])
            distance = cfg.LEFT_TAPE_OUTER_Y - y
            if not all(map(math.isfinite, (y, vy, distance))):
                raise ValueError("invalid_worker_clearance")
            entering = distance - sign * vy * FORECAST <= CUTIN_DISTANCE
            measured.append(
                distance >= cfg.GUARD_CLEAR_DISTANCE and not entering
            )
        if not measured:
            if (self._worker_clear_since is not None
                    and now - self._worker_clear_since >= cfg.CLEAR_HOLD):
                self._worker_clear_confirmed = True
            return
        if not all(measured):
            self._worker_clear_since = None
            self._worker_clear_confirmed = False
        elif self._worker_clear_since is None:
            self._worker_clear_since = now
        elif now - self._worker_clear_since >= cfg.CLEAR_HOLD:
            self._worker_clear_confirmed = True

    def _start_worker_loss(self, now, direction):
        if (self._last_target_prediction is None
                or self._last_target_seen_t is None):
            return False
        if self._worker_loss_since is None:
            self._worker_loss_since = now
            self._worker_loss_direction = direction
            elapsed = max(0.0, now - self._last_target_seen_t)
            self._worker_loss_travel = self._last_guard_speed * min(
                elapsed, cfg.GUARD_WORKER_LOSS_GRACE
            )
            self._worker_loss_lateral_travel = (
                self._last_guard_lateral_speed
                * min(elapsed, cfg.GUARD_WORKER_LOSS_GRACE)
            )
            self._worker_loss_path_length = (
                abs(self._last_guard_speed)
                + abs(self._last_guard_lateral_speed)
            ) * min(elapsed, cfg.GUARD_WORKER_LOSS_GRACE)
        age = now - self._last_target_seen_t
        return (
            direction == self._worker_loss_direction
            and 0 <= age <= cfg.GUARD_WORKER_LOSS_GRACE
            and self._worker_loss_path_length
            <= cfg.GUARD_WORKER_LOSS_MAX_TRAVEL
        )

    def _clear_target_memory(self):
        self._last_target_prediction = None
        self._last_target_seen_t = None
        self._beside, self._gone_since = False, None
        self._clear_worker_loss()

    def _continue_lost_target(self, now, direction, robot_y, other_workers=()):
        if (not self._held or self._target_worker_id is None
                or self._last_target_prediction is None
                or self._last_target_seen_t is None):
            return self._stop("worker_lost")
        if self._at_target:
            return self._stop("waiting_for_right_sensor", latch=False)
        if not self._start_worker_loss(now, direction):
            return self._advance_blind() or self._stop("worker_lost")
        age = now - self._last_target_seen_t
        if (age < 0 or age > cfg.GUARD_WORKER_LOSS_GRACE
                or self._worker_loss_path_length
                > cfg.GUARD_WORKER_LOSS_MAX_TRAVEL):
            return self._advance_blind() or self._stop("worker_lost")

        previous = self._last_target_prediction
        x, y = previous.worker_position
        prediction = PredictionResult(
            distance=previous.distance,
            cutin_request=True,
            clear_confirmed=False,
            stop_request=False,
            reason="bounded_worker_dropout",
            worker_position=(
                x - self._worker_loss_travel,
                y - self._worker_loss_lateral_travel
            ),
            worker_id=self._target_worker_id,
        )
        control = self.cut.update(
            prediction, (0.0, robot_y), robot_valid=True, area_clear=True,
            other_workers=other_workers, direction=direction)
        if control.mode == "STOP":
            return self._stop(control.reason)
        if control.mode == "RELEASE":
            return self._release()
        if control.mode not in ("CUT_IN", "HOLD"):
            return self._stop("worker_lost")
        self.mode, self._at_target, self._held = (
            control.mode, control.mode == "HOLD", True
        )
        self.why = "worker_temporarily_unseen"
        x_cmd, y_cmd, z_cmd = control.cmd
        if z_cmd or (x_cmd and y_cmd):
            return self._stop("unsupported_combined_command")
        if x_cmd and not self._physical_guard_verified():
            return self._stop("physical_guard_not_verified")
        if y_cmd and not self._physical_guard_verified():
            return self._stop("physical_guard_not_verified")
        if x_cmd:
            speed = math.copysign(control.nominal_speed, x_cmd)
            return [x_cmd] * 4, (speed, 0.0)
        if y_cmd:
            speed = math.copysign(control.nominal_speed, y_cmd)
            return [-y_cmd, y_cmd, y_cmd, -y_cmd], (0.0, speed)
        return [0] * 4, (0.0, 0.0)

    @staticmethod
    def _rear_coordinate_verified():
        offset_x = cfg.REAR_CAMERA_OFFSET_X
        return (
            cfg.REAR_COORDINATE_FRAME_VERIFIED is True
            and cfg.REAR_CALIBRATION_USES_ROTATED_IMAGE is True
            and isinstance(offset_x, (int, float))
            and not isinstance(offset_x, bool)
            and math.isfinite(offset_x)
            and offset_x < 0
        )

    @staticmethod
    def _fill_lane(front, rear, direction):
        """막으러 가는 중에 가는 쪽 카메라가 차선을 놓치면 반대쪽 카메라가 본 차선 위치로 채움 (좌우가 반대라 y 부호를 바꿈). 가는 방향은 그대로."""
        view, other = (front, rear) if direction == 1 else (rear, front)
        if not view or not other or view["robot"]["ok"] is True or other["robot"]["ok"] is not True:
            return front, rear
        view = {**view, "robot": {**other["robot"], "y": -other["robot"]["y"]}}
        return (view, rear) if direction == 1 else (front, view)

    @staticmethod
    def _people(front, rear):
        """Return measured workers in chassis axes from the active camera."""
        people, t = [], max((d["t"] for d in (front, rear) if d), default=None)
        for data, sign in ((front, 1), (rear, -1)):          # 후방은 앞뒤와 좌우가 모두 반대
            for w in data["workers"] if data else ():
                if w["src"] != "meas" or not w["in_lane"]:
                    continue
                y = sign * w["y"]
                x = (w["x"] + cfg.ROBOT_HALF_LENGTH if sign > 0
                     else cfg.REAR_CAMERA_OFFSET_X - w["x"])
                d = cfg.LEFT_TAPE_OUTER_Y - y
                people.append(dict(t=t, id=w["id"] if sign > 0 else REAR_ID + w["id"], valid=True, src="meas",
                                   x=x, y=y, distance=d,
                                   will_enter_20cm=d - sign * w["vy"] * FORECAST <= CUTIN_DISTANCE))
        return people

    def _stop(self, why, latch=True):
        self.mode, self.why = "STOP", why
        if latch:
            self.cut.fault = True
            self._held = True
        return [0]*4, (0., 0.)

    def _release(self):
        self._at_target = False
        self._held, self.why, self.mode = False, "", "RELEASE"
        self._target_worker_id = None
        self._clear_target_memory()
        self.pred.reset()
        self.cut.reset()
        return [0]*4, (0., 0.)

    def _write(self, led, buzzer):
        for name, on in (("led", led), ("buzzer", buzzer)):
            if on != self._on[name]:                         # 바뀔 때만 보냄
                self._on[name] = on
                self._set[name](on)


# ---------- Virtual-only simulator adapter ----------
# Never instantiate a Raspbot or bypass SideGuard's physical checks here.
def _sim_finite(value):
    v = float(value)
    if not math.isfinite(v):
        raise ValueError("nonfinite simulation input")
    return v


def _virtual_speed(cmd):
    """Map measured axis commands to virtual m/s, not motor output."""
    x, y, z = cmd
    if z or (x and y) or max(abs(x), abs(y)) > cfg.MOTOR_COMMAND_LIMIT:
        raise ValueError("non_axis_aligned_or_excess_pwm")
    if x == 0 and y == 0:
        return 0., 0.
    if x:
        table = (cfg.FORWARD_SPEED_CALIBRATION if x > 0
                 else cfg.BACKWARD_SPEED_CALIBRATION)
        axis_pwm = x
    else:
        table = cfg.LEFT_SPEED_CALIBRATION if y > 0 else cfg.RIGHT_SPEED_CALIBRATION
        axis_pwm = y
    speed = dict(table).get(abs(axis_pwm))
    if speed is None or not 0 < speed <= cfg.GUARD_SPEED_REFERENCE + 1e-9:
        raise ValueError("unmeasured_or_excess_pwm")
    signed_speed = math.copysign(speed, axis_pwm)
    return (signed_speed, 0.) if x else (0., signed_speed)


class TeamSimulationGuard:
    """Adapter for simulation/messages.py, not the physical MQ or GPIO API.

    The simulator measures x from the track origin, y from the shared
    centre boundary. Tracker x is front-camera-relative and its y is
    chassis-relative. Only the adapter reconciles those two conventions.
    """
    def __init__(self, settings):
        self.settings = settings
        self.side = 1 if settings["WORK_LANE"] == 2 else -1
        if settings["WORK_LANE"] not in (1, 2):
            raise ValueError("WORK_LANE must be 1 or 2")
        self.board = _sim_finite(settings["BOARD_WIDTH"])
        self.length = _sim_finite(settings["TRACK_LENGTH"])
        self.cam_x = _sim_finite(settings["FRONT_CAM_X"])
        self.max_age = min(_sim_finite(settings["MSG_MAX_AGE"]), .3)
        if self.max_age <= 0:
            raise ValueError("invalid simulator message age")
        # Virtual test values only: never written to avoidance_side/config.py.
        self.pred = PredictionSide(
            0., self.side, cfg.GUARD_CLEAR_DISTANCE,
            cfg.CLEAR_HOLD, self.max_age,
            approach_distance=cfg.APPROACH_DISTANCE,
            activation_distance=cfg.GUARD_TRIGGER_DISTANCE
        )
        self.cut = CutinSide(
            line_y=0., road_side=self.side,
            robot_length=_sim_finite(settings["ROBOT_LENGTH"]),
            robot_width=_sim_finite(settings["ROBOT_WIDTH"]),
            worker_radius=_sim_finite(settings["SIM"]["WORKER_RADIUS"]),
            margin=.005, allowance=.002, dt=cfg.DT)
        self.fault = False
        self._right = _RightPause()
        self._cruise = False  # begin stationary until a real side-stop cycle
        self._at_target = False
        self._last_drive_frame = None
        self.selected = None
        self.last_distance = None

    def _result(self, mode, reason, *, speed=(0., 0.), target=None, distance=None):
        return dict(mode=mode, reason=reason, speed=speed, target=target,
                    selected_id=self.selected, distance=self.last_distance if distance is None else distance)

    def stop(self, reason, *, latch=False):
        if latch or self.cut.active:
            self.fault = self.cut.fault = True
        return self._result("STOP", reason)

    def _in_bounds(self, x, y, yaw):
        # Outer tape edge: the shared board boundary at y=0; far edge
        # at +/- BOARD_WIDTH. Include the rotated rectangular footprint.
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        pad = self.cut.margin + self.cut.allowance
        hx = c*self.cut.length/2 + s*self.cut.width/2 + pad
        hy = s*self.cut.length/2 + c*self.cut.width/2 + pad
        depth = -self.side*y
        return (hx-1e-9 <= x <= self.length-hx+1e-9 and
                hy-1e-9 <= depth <= self.board-hy+1e-9)

    def _fresh(self, packet, now):
        if not isinstance(packet, dict):
            return False
        age = now-_sim_finite(packet["t"])
        return 0. <= age <= self.max_age

    def _normal(self, t, rx, ry, yaw, front, obstacles):
        """Sim only. Supply ordinary straight-line travel when no LKAS runs.

        This simulator drives along +X. Never start motion from an empty
        detection alone. After a near -> clear transition check the swept
        chassis over the command timeout before every new velocity.
        """
        if not self._cruise:
            return self._result("NORMAL", "waiting_for_risk")
        if self._last_drive_frame is not None and t <= self._last_drive_frame:
            return self._result("NORMAL", "waiting_for_new_workers")
        choice = select_pwm(cfg.FORWARD_SPEED_CALIBRATION, cfg.GUARD_SPEED_REFERENCE,
                            cfg.MOTOR_COMMAND_LIMIT)
        if choice is None:
            return self.stop("no_cruise_speed")
        vx = choice[1]
        horizon = max(cfg.DT, _sim_finite(self.settings["CMD_TIMEOUT"]))
        step = vx * horizon
        c, s = math.cos(yaw), math.sin(yaw)
        if front is not None and front <= .05 + step:
            return self.stop("front_obstacle")
        if not self._in_bounds(rx+c*step, ry+s*step, yaw):
            return self.stop("next_step_outside_work_lane")
        pad = self.cut.radius + self.cut.margin + self.cut.allowance
        hx = abs(c)*self.cut.length/2 + abs(s)*self.cut.width/2 + pad
        hy = abs(c)*self.cut.width/2 + abs(s)*self.cut.length/2 + pad
        if any(swept_intersects((0., ry), (c*step, ry+s*step), p, hx, hy)
               for p in obstacles):
            return self.stop("obstacle_in_path")
        self._last_drive_frame = t
        return self._result("NORMAL", "lane_cruise", speed=(vx, 0.))

    def step(self, packets, now):
        if self.fault or self.cut.fault:
            return self._result("STOP", "latched_stop")
        try:
            # The right sensor stops travel even when the camera sees nobody.
            sonar = packets.get("ultrasonic")
            if not self._fresh(sonar, now) or "right" not in sonar:
                return self.stop("missing_or_stale_ultrasonic")
            _, pause = self._right.check(self.cut, sonar["right"], now, sonar["t"],
                                         1, self.max_age)
            if pause:
                return self._result("STOP", pause)
            for channel in ("workers", "odom", "line_state"):
                if not self._fresh(packets.get(channel), now):
                    return self.stop("missing_or_stale_" + channel)
                if self._right.pending and packets[channel]["t"] <= self._right.stop_t:
                    return self._result("STOP", "waiting_for_new_" + channel)
            if packets["line_state"].get("valid") is not True:
                return self.stop("lane_not_detected")
            wmsg, pose, sonar = (packets[k] for k in ("workers", "odom", "ultrasonic"))
            t = _sim_finite(wmsg["t"])
            if abs(t-_sim_finite(pose["t"])) > self.max_age:
                return self.stop("unsynchronized_odom")
            rx, ry, yaw = (_sim_finite(pose[k]) for k in ("x", "y", "yaw"))
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            # Fixed-heading CutinSide is not a steering controller.
            if abs(yaw) > math.radians(2):
                return self.stop("robot_not_aligned")
            if not self._in_bounds(rx, ry, yaw):
                return self.stop("current_outside_work_lane")
            front = sonar["front"]
            if front is not None and (isinstance(front, bool) or not 0 <= _sim_finite(front)):
                return self.stop("invalid_front_ultrasonic")
            if front is not None:
                front = float(front)

            from prediction_side import select_most_dangerous, entry_time_20cm
            c, s = math.cos(yaw), math.sin(yaw)
            observations, unseen, obstacles = [], [], []
            ids = set()
            for w in wmsg["workers"]:
                wid = w["id"]
                if type(wid) is not int or wid in ids or type(w["visible"]) is not bool:
                    return self.stop("invalid_worker_id_or_visibility")
                ids.add(wid)
                x, y = _sim_finite(w["x"])+self.cam_x, _sim_finite(w["y"])
                lx, ly = c*x-s*y, ry+s*x+c*y
                raw_d = _sim_finite(w["dist_to_line"])
                geometric_d = -self.side*ly
                if raw_d < 0 or abs(abs(geometric_d)-raw_d) > .08:
                    return self.stop("worker_coordinate_mismatch")
                # The tracker reports absolute line distance. Retain its
                # crossing sign from world coordinates; don't hide crossings.
                distance = min(raw_d, geometric_d)
                line_time = w.get("time_to_line")
                if line_time is not None:
                    line_time = _sim_finite(line_time)
                eta = entry_time_20cm(distance, line_time)
                forecast = (
                    (w.get("zone") == "approach" and w.get("move") == "to_line"
                     and distance <= cfg.APPROACH_DISTANCE)
                    or (eta is not None and eta <= 1.0 and distance <= cfg.APPROACH_DISTANCE)
                )
                row = dict(t=t, id=wid, x=lx, y=ly, distance=distance,
                           will_enter_20cm=bool(forecast), valid=True, src="meas")
                if w["visible"]:
                    observations.append(row)
                else:
                    unseen.append(row)
            # An explicit near -> clear measurement transfers control back to
            # ordinary travel. Clear only an interrupted target, never a fault.
            if self._right.pending:
                if self.cut.active and not self.cut.lateral_pose_valid(ry):
                    return self.stop("lateral_drift_stop", latch=True)
                if self._right.near_seen:
                    self._cruise = True
                    self._at_target = False
                    self.pred.reset()
                    self.cut.reset()
                    self.selected = self.last_distance = None
                self._right.resume()
            # Conservatively keep unobserved people as path obstacles; don't
            # start or switch a guard target based only on extrapolated data.
            if self._at_target and not observations:
                return self._result("HOLD", "waiting_for_right_sensor")
            if any((self.cut.active and w["id"] == self.selected)
                   or w["distance"] <= cfg.GUARD_TRIGGER_DISTANCE
                   or w["will_enter_20cm"] for w in unseen):
                return self.stop("dangerous_worker_not_visible")
            obstacles.extend((w["x"], w["y"]) for w in unseen)
            for cone in wmsg.get("cones", ()):
                x, y = _sim_finite(cone["x"])+self.cam_x, _sim_finite(cone["y"])
                obstacles.append((c*x-s*y, ry+s*x+c*y))
            if not observations:
                if self.cut.active:
                    return self.stop("worker_lost")
                self.selected = self.last_distance = None
                return self._normal(t, rx, ry, yaw, front, obstacles)
            best, all_ = select_most_dangerous(
                observations, now_ts=max(t, now), max_age=self.max_age,
                snapshot_t=t, danger_distance=cfg.GUARD_TRIGGER_DISTANCE)
            if self.cut.active and self.selected is not None:
                locked = next((worker for worker in all_
                               if worker.id == self.selected), None)
                if locked is None:
                    return self.stop("active_target_not_visible")
                best = locked
            elif self.selected != best.id:
                self.pred.reset()
            if self.pred.last_t is not None:
                if t <= self.pred.last_t:
                    # Never execute another movement from a duplicate snapshot.
                    return self._result("HOLD" if self.cut.active else "NORMAL", "waiting_for_new_workers", distance=best.distance)
                if t-self.pred.last_t > self.max_age and not self.cut.active:
                    self.pred.reset()
            self.selected = best.id
            self.last_distance = best.distance
            q = self.pred.update((best.x, best.y), t, best.id, max(t, now),
                                 distance=best.distance, will_enter_20cm=best.will_enter_20cm)
            obstacles.extend((w.x, w.y) for w in all_ if w.id != best.id)
            control = self.cut.update(q, (0., ry), robot_valid=True,
                                      area_clear=True, other_workers=obstacles)
            self._at_target = control.mode == "HOLD"
            if control.mode == "STOP":
                return self.stop(control.reason, latch=True)
            if control.mode == "RELEASE":
                self.pred.reset()
                return self._result("RELEASE", "risk_cleared_stop_no_return",
                                    distance=best.distance)
            if control.mode == "NORMAL":
                return self._normal(t, rx, ry, yaw, front, obstacles + [(best.x, best.y)])
            speed = _virtual_speed(control.cmd) if control.mode == "CUT_IN" else (0., 0.)
            target = control.target
            if target is not None and not self._in_bounds(rx+target[0], target[1], yaw):
                return self.stop("target_outside_work_lane")
            vx, vy = speed
            # Include one timeout interval: if the publisher stops, the
            # virtual motor may retain its last command until CMD_TIMEOUT.
            horizon = max(cfg.DT, _sim_finite(self.settings["CMD_TIMEOUT"]))
            if not self._in_bounds(rx+(c*vx-s*vy)*horizon,
                                   ry+(s*vx+c*vy)*horizon, yaw):
                # Virtual cmd is in m/s (not a hardware PWM). Reduce it
                # near an edge instead of allowing a watchdog-sized step
                # outside the board. This is simulation-only saturation.
                lo, hi = 0., 1.
                for _ in range(24):
                    k = (lo+hi)/2
                    if self._in_bounds(rx+(c*vx-s*vy)*horizon*k,
                                       ry+(s*vx+c*vy)*horizon*k, yaw):
                        lo = k
                    else:
                        hi = k
                if lo <= 1e-6:
                    return self.stop("next_step_outside_work_lane")
                vx, vy = vx*lo, vy*lo
                speed = (vx, vy)
            if vx > 0 and front is not None and float(front) <= .05:
                return self.stop("front_obstacle_5cm")
            return self._result(control.mode, control.reason, speed=speed,
                                target=target, distance=best.distance)
        except (KeyError, ValueError, TypeError, OverflowError, AttributeError) as exc:
            return self.stop("invalid_sim_input: " + str(exc))




class VirtualOpenCVPreview:
    """Live simulator telemetry, with optional actual camera BGR frames.

    A camera provider is explicit: callable(packets) -> {"front": BGR ndarray,
    "rear": BGR ndarray}. None/missing frames are displayed as unavailable;
    do not generate artificial camera images or open the PC webcam.
    This class owns no physical motor or sensor.
    """
    def __init__(self, settings, *, camera_provider=None):
        import cv2
        import numpy as np
        import importlib
        self.cv2, self.np = cv2, np
        self.settings = settings
        self.provider = None
        if camera_provider:
            module, sep, name = camera_provider.partition(":")
            if not sep or not module or not name:
                raise ValueError("camera provider must be module:function")
            self.provider = getattr(importlib.import_module(module), name)
            if not callable(self.provider):
                raise ValueError("camera provider is not callable")
        self.window = "Side Guard - Virtual live diagnostics"
        self.cv2.namedWindow(self.window, self.cv2.WINDOW_NORMAL)

    def _text(self, image, text, x, y, color=(215, 225, 235), scale=.49):
        self.cv2.putText(image, str(text), (x,y), self.cv2.FONT_HERSHEY_SIMPLEX,
                         scale, color, 1, self.cv2.LINE_AA)

    def _panel(self, f, name):
        cv2, np = self.cv2, self.np
        out = np.full((228, 384, 3), 29, dtype=np.uint8)
        if (isinstance(f, np.ndarray) and f.ndim == 3 and f.shape[2] == 3
                and f.dtype == np.uint8 and min(f.shape[:2]) > 0):
            out[24:] = cv2.resize(f,(384,204))
        else:
            self._text(out, "No upstream camera frame", 75, 108)
            self._text(out, "Telemetry available below", 77, 132, (145,155,165))
        self._text(out, name, 8, 17)
        return out

    def render(self, packets, status, led, frames=None):
        """Returns a BGR diagnostic canvas. Actual pixels only when supplied."""
        cv2, np = self.cv2, self.np
        out = np.full((600, 800, 3), (25,30,35), dtype=np.uint8)
        frames = frames if isinstance(frames, dict) else {}
        out[10:238,10:394] = self._panel(frames.get("front"),"FRONT CAMERA")
        out[10:238,406:790] = self._panel(frames.get("rear"),"REAR CAMERA")
        pose = packets.get("odom", {})
        workers = packets.get("workers", {}).get("workers", [])
        line = packets.get("line_state", {})
        mode = status.get("mode","STOP")
        color = (80,210,240) if mode in ("CUT_IN","HOLD") else (95,110,250) if mode=="STOP" else (120,220,120)
        self._text(out, f"{mode} | {status.get('reason','')}", 12, 263, color, .59)
        d = status.get("distance")
        dtext = "--" if d is None else f"{100*d:.1f} cm"
        vx,vy = status.get("speed",(0.,0.))
        self._text(out, f"Target ID: {status.get('selected_id')}  |  Line distance: {dtext}  |  LED: {'ON' if led else 'OFF'}",12,287)
        right = packets.get("ultrasonic", {}).get("right")
        measured = (type(right) in (int, float) and math.isfinite(right)
                    and 0 < right*100 < RIGHT_ULTRASONIC_OUT_OF_RANGE_CM)
        side = f"{right*100:.1f} cm" if measured else "--"
        self._text(out, f"Right: {side} | vx={vx:.3f} m/s  vy={vy:.3f} m/s  |  Lane valid: {line.get('valid', False)}",12,310)
        # True message coordinates rendered as a map, NOT a camera image.
        self._text(out, "LIVE SIMULATOR TELEMETRY / TOP VIEW (not camera)",12,337)
        L,W = float(self.settings["TRACK_LENGTH"]),float(self.settings["BOARD_WIDTH"])
        side = 1 if self.settings["WORK_LANE"]==2 else -1
        xmax,ymax = 778,526
        x0,y0 = 22,365
        scale = min((xmax-x0)/L,(ymax-y0)/W)
        def pt(x,y):
            return (round(x0+scale*x), round(y0+scale*(-side*y)))
        if math.isfinite(scale) and scale>0:
            cv2.rectangle(out,pt(0,0),pt(L,-side*W),(215,215,215),-1)
            for depth in (0,W):
                cv2.line(out,pt(0,-side*depth),pt(L,-side*depth),(50,50,225),3)
            try:
                rx,ry,yaw = map(_sim_finite,(pose["x"],pose["y"],pose["yaw"]))
                c,s = math.cos(yaw),math.sin(yaw)
                hx = float(self.settings["ROBOT_LENGTH"])/2
                hy = float(self.settings["ROBOT_WIDTH"])/2
                corners = [pt(rx+c*x-s*y,ry+s*x+c*y) for x,y in
                           ((-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy))]
                cv2.fillConvexPoly(out,np.array(corners,dtype=np.int32),(180,100,35))
                for w in workers:
                    x = _sim_finite(w["x"])+float(self.settings["FRONT_CAM_X"])
                    y = _sim_finite(w["y"])
                    wx,wy = rx+c*x-s*y,ry+s*x+c*y
                    if not (-.1 <= wx <= L+.1 and -W-.1 <= wy <= W+.1):
                        continue
                    selected = w["id"]==status.get("selected_id")
                    position=pt(wx,wy)
                    cv2.circle(out,position,7,(35,185,245) if selected else (55,155,60),-1)
                    self._text(out,str(w["id"]),position[0]+8,position[1],(25,25,25))
            except (KeyError,ValueError,TypeError,OverflowError):
                pass
        for i,k in enumerate(("workers","odom","ultrasonic","line_state")):
            self._text(out,f"{k}: {'RX' if k in packets else 'WAIT'}",12+195*i,565)
        self._text(out,"Q / ESC: stop virtual command and close",12,589,(145,155,165))
        return out

    def show(self, packets, status, led):
        frames = self.provider(packets) if self.provider is not None else None
        img = self.render(packets,status,led,frames)
        self.cv2.imshow(self.window,img)
        return (self.cv2.waitKey(1)&255) in (27,ord("q"))

    def close(self):
        try:
            self.cv2.destroyWindow(self.window)
        except self.cv2.error:
            pass
