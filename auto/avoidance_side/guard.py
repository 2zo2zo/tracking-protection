# 모드 2 방호 연결: 카메라 좌표 결과 → prediction_side·cutin_side(판단) → 모터값. main/control.py의 AUTO가 씀

# 12.28 최초 생성

# 쓰는 법 : guard = SideGuard(set_led, set_buzzer)  →  매 프레임 guard.step(...)  →  None이면 라인 추적, 아니면 (모터값 4개, (앞 속도, 왼쪽 속도))
# 판단은 모두 prediction_side·cutin_side가 함. 여기는 입력과 출력의 모양만 맞춤 (작업자가 안 보이면 방호를 끝내고 라인 추적으로)
# 좌표 : x = 로봇 중심에서 앞 +, y = 차선 가운데가 0, 왼쪽 + (팀원 코드와 같음). 차선 = 왼쪽 테이프 바깥쪽 끝
import math
import sys
import time
from pathlib import Path

_DIR = str(Path(__file__).resolve().parent)
_other = sys.modules.pop("config", None)      # 이 폴더의 config.py가 다른 폴더의 config와 섞이지 않게
sys.path.insert(0, _DIR)
try:
    import config as cfg
    from cutin_side import CutinSide, guard_warning_led
    from coordinate_transform import (tracking_payload_preview, CoordinateResultBridge,
                                      MQGuardAdapter)
    from prediction_side import CUTIN_DISTANCE, PredictionSide, select_most_dangerous
finally:
    sys.path.remove(_DIR)
    sys.modules.pop("config", None)
    if _other is not None:
        sys.modules["config"] = _other

# ---- 임시값 (로봇에서 시험하며 조정) ----
WORKER_RADIUS = 0.04    # 작업자 모형 반경 [m]
MARGIN = 0.01           # 로봇과 작업자, 로봇과 차선 사이 여유 [m]
FORECAST = 1.0          # 지금 속도로 이 시간 안에 20cm 안으로 들어오면 미리 끼어듦 [s]
MAX_AGE = 0.5           # 이보다 오래된 사람 찾기 결과는 쓰지 않음 [s]

class SideGuard:
    def __init__(self, set_led=lambda on: None, set_buzzer=lambda on: None):
        self._set = {"led": set_led, "buzzer": set_buzzer}
        self._on = {"led": False, "buzzer": False}
        self.reset()

    def reset(self):
        """AUTO가 아닐 때 호출. 처음부터 다시 판단하고 LED와 부저를 끔."""
        line, side = cfg.LEFT_TAPE_OUTER_Y, 1
        self.pred = PredictionSide(line, side, cfg.CLEAR_DISTANCE, cfg.CLEAR_HOLD, MAX_AGE)
        self.cut = CutinSide(line_y=line, road_side=side, robot_length=cfg.ROBOT_LENGTH, robot_width=cfg.ROBOT_WIDTH,
                             worker_radius=cfg.WORKER_RADIUS if cfg.WORKER_RADIUS is not None else WORKER_RADIUS,
                             margin=cfg.MIN_MARGIN if cfg.MIN_MARGIN is not None else MARGIN,
                             allowance=cfg.PATH_ALLOWANCE if cfg.PATH_ALLOWANCE is not None else 0.0)
        self.why = ""              # 화면에 보일 이유 ("" = 방호 안 함)
        self._held = False         # 방호가 바퀴를 가지고 있는지
        self._released = False
        self.mode = "NORMAL"
        self._out = self._key = None
        self._write(False, False)

    def step(self, front, rear, direction, side_d):
        """front, rear = 카메라별 좌표 결과 dict (main/control.py의 View.data). direction = 라인 추적의 진행 방향 (+1 앞, -1 뒤).
        side_d = 오른쪽 초음파 [m]. 라인 추적을 계속해도 되면 None, 아니면 (모터값, 속도)."""
        now = time.monotonic()
        warn = self.cut.update_right_warning(None if side_d is None else side_d * 100, now_ts=now)
        front, rear = (d if d is not None and 0 <= now - d["t"] <= MAX_AGE else None for d in (front, rear))
        key = (front and front["t"], rear and rear["t"], direction)
        if warn.proximity_detected or (side_d is not None and 0 <= side_d <= .05):
            self._out, self._key = self._stop("right_5cm"), None
        elif (front if direction > 0 else rear) is None:
            self._out, self._key = self._stop("no_person_data", latch=self._held), None
        elif key != self._key:
            try:
                self._key, self._out = key, self._judge(front, rear, direction, now)
            except (TypeError, ValueError, KeyError, OverflowError, AttributeError) as exc:
                self._out = self._stop("invalid_input: " + str(exc))
        # Guard mode and proximity both drive the red warning callback.
        self._write(guard_warning_led(self.mode, now, warn.proximity_detected),
                    warn.buzzer_on)
        return self._out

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
        poses = {}
        if front and front["robot"]["ok"]:
            poses[+1] = front["robot"]["y"]
        if rear and rear["robot"]["ok"]:
            poses[-1] = -rear["robot"]["y"]                  # 뒤를 보면 좌우가 반대
        robot_y = poses.get(direction, poses.get(-direction))
        people = self._people(front if 1 in poses else None, rear if -1 in poses else None)
        if self.cut.fault:
            return self._stop("latched_stop")
        if robot_y is None:
            return self._stop("no_lane", latch=self._held)
        if not people:
            if self._held:
                return self._stop("worker_lost")
            if self._released:
                return self._release()
            self.mode, self.why = "NORMAL", ""
            return None

        t = people[0]["t"]
        best, all_ = select_most_dangerous(people, now_ts=now, max_age=MAX_AGE, snapshot_t=t)
        if not self._held and (best.id != self.pred.worker_id or (self.pred.last_t is not None and t - self.pred.last_t > MAX_AGE)):
            self.pred.reset()
        q = self.pred.update((best.x, best.y), t, best.id, now, distance=best.distance, will_enter_20cm=best.will_enter_20cm)
        # Boundary check applies to the entire chassis. This adapter never
        # enables physical driving using provisional geometry.
        if abs(robot_y) + self.cut.width/2 + self.cut.margin + self.cut.allowance > cfg.BOARD_WIDTH/2:
            return self._stop("outside_work_lane")
        if q.cutin_request and not self.cut.active and best.distance <= CUTIN_DISTANCE:
            return self._stop("already_in_20cm_stop")
        c = self.cut.update(q, (0.0, robot_y), robot_valid=True, area_clear=True,
                            other_workers=[(w.x, w.y) for w in all_ if w.id != best.id])
        if c.mode == "RELEASE":
            self._released = True
            return self._release()
        if c.mode == "NORMAL":
            self.mode, self.why = "NORMAL", ""
            return ([0]*4, (0.0, 0.0)) if self._released else None
        self.mode = c.mode
        self._held, self.why = True, c.reason
        x, y, z = c.cmd
        if y or z:
            return self._stop("non_longitudinal_command")
        # Do not bypass physical measurements/verification for AUTO.
        verified = (cfg.HARDWARE_CONTROL_ENABLED is True
                    and getattr(cfg, "COORDINATE_FRAME_VERIFIED", False) is True
                    and getattr(cfg, "COORDINATE_ORIGIN_VERIFIED", False) is True
                    and all(getattr(cfg, k, None) is not None for k in
                            ("STOP_DELAY", "STOP_DISTANCE", "WORKER_RADIUS",
                             "MIN_MARGIN", "PATH_ALLOWANCE"))
                    and cfg.ROAD_SIDE == 1 and cfg.ROAD_LINE == cfg.LEFT_TAPE_OUTER_Y
                    and cfg.PATH_ALLOWANCE >= cfg.STOP_DISTANCE >= 0)
        if x and not verified:
            return self._stop("physical_guard_not_verified")
        return [x]*4, (math.copysign(c.nominal_speed, x) if x else 0.0, 0.0)

    @staticmethod
    def _people(front, rear):
        """이번에 실제로 보인 사람 (차선 근처만)을 팀원 코드의 입력 모양으로."""
        people, t = [], max((d["t"] for d in (front, rear) if d), default=None)
        for data, sign in ((front, 1), (rear, -1)):          # 후방은 앞뒤와 좌우가 모두 반대
            for w in data["workers"] if data else ():
                if w["src"] != "meas" or not w["in_lane"]:
                    continue
                y, d = sign * w["y"], cfg.LEFT_TAPE_OUTER_Y - sign * w["y"]
                people.append(dict(t=t, id=w["id"] if sign > 0 else 100000 + w["id"], valid=True, src="meas",
                                   x=sign * (w["x"] + cfg.ROBOT_HALF_LENGTH), y=y, distance=d,      # 카메라는 앞뒤 끝에 있다고 봄
                                   will_enter_20cm=d - sign * w["vy"] * FORECAST <= CUTIN_DISTANCE))
        return people

    def _stop(self, why, latch=True):
        self.mode, self.why = "STOP", why
        if latch:
            self.cut.fault = True
            self._held = True
        return [0]*4, (0., 0.)

    def _release(self):
        self._held, self.why, self.mode = False, "", "RELEASE"
        self.pred.reset()
        self.cut.reset()
        return [0]*4, (0., 0.)

    def _write(self, led, buzzer):
        for name, on in (("led", led), ("buzzer", buzzer)):
            if on != self._on[name]:                         # 바뀔 때만 보냄
                self._on[name] = on
                self._set[name](on)
