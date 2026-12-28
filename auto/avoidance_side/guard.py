# 모드 2 방호 연결: 카메라 좌표 결과 → prediction_side·cutin_side(판단) → 모터값. screen.py의 AUTO가 씀

# 12.28 최초 생성

# 쓰는 법 : guard = SideGuard(set_led, set_buzzer)  →  매 프레임 guard.step(...)  →  None이면 라인 추적, 아니면 (모터값 4개, (앞 속도, 왼쪽 속도))
# 규칙 : 다가오는 작업자는 미리 끼어들어 막고, 이미 20cm 안이거나 막을 수 없으면 정지 + 경고. 작업자가 25cm 밖으로 0.5초 벗어나면 다시 주행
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
    from cutin_side import CutinSide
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
MAX_AGE = 0.5           # 사람 찾기 결과가 이보다 오래되면 정지 [s]
NEAR_X = 0.75           # 로봇 중심에서 이 안에 있던 작업자가 사라지면 카메라 사각지대에 있는 것으로 봄. 진행 길에 사람이 있을 때 멈추는 거리이기도 함 [m]
LOST_TIME = 1.0         # 그보다 멀리 있던 작업자가 이 시간 동안 안 보이면 다시 주행 [s]
BLINK = 0.5             # 경고 LED가 켜져 있는 시간 = 꺼져 있는 시간 [s]

STOP = ([0] * 4, (0.0, 0.0))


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
                             worker_radius=WORKER_RADIUS, margin=MARGIN, allowance=0.0)
        self.why = ""              # 화면에 보일 이유 ("" = 방호 안 함)
        self._held = False         # 방호가 바퀴를 가지고 있는지
        self._out = self._key = None
        self._count, self._near, self._seen = 0, False, 0.0      # 마지막으로 다 보였을 때의 사람 수, 가까이 있었는지, 그 시간
        self._write(False, False)

    def step(self, front, rear, direction, side_d):
        """front, rear = 카메라별 좌표 결과 dict (screen.py의 View.data). direction = 라인 추적의 진행 방향 (+1 앞, -1 뒤).
        side_d = 오른쪽 초음파 [m]. 라인 추적을 계속해도 되면 None, 아니면 (모터값, 속도)."""
        now = time.monotonic()
        near = self.cut.update_right_warning(None if side_d is None else side_d * 100, now_ts=now)
        front, rear = (d if d is not None and 0 <= now - d["t"] <= MAX_AGE else None for d in (front, rear))
        if (front if direction > 0 else rear) is None:      # 사람을 볼 수 없으면 움직이지 않음
            out, self.why, self._key = STOP, "no_person_data", None
        else:
            key = (front and front["t"], rear and rear["t"], direction)
            if key != self._key:                             # 새 결과가 있을 때만 다시 판단
                self._key, self._out = key, self._judge(front, rear, direction, now)
            out = self._out
            if out is None:
                self.why = ""
        if near.proximity_detected:
            out, self.why, self._key = STOP, "right_5cm", None
        self._write(near.red_led_on or (out is not None and now % (2 * BLINK) < BLINK), near.buzzer_on)
        return out

    def _judge(self, front, rear, direction, now):
        poses = {}
        if front and front["robot"]["ok"]:
            poses[+1] = front["robot"]["y"]
        if rear and rear["robot"]["ok"]:
            poses[-1] = -rear["robot"]["y"]                  # 뒤를 보면 좌우가 반대
        robot_y = poses.get(direction, poses.get(-direction))
        if robot_y is None:                                  # 차선 유실: 방호 중이면 정지, 아니면 라인 추적이 멈춤
            return self._stop("no_lane") if self._held else None

        t = max(d["t"] for d in (front, rear) if d)
        people = self._people(front if 1 in poses else None, rear if -1 in poses else None, t)
        if self._held and len(people) < self._count:         # 보이던 사람이 사라짐
            if self._near or now - self._seen < LOST_TIME:
                return self._stop("worker_lost")
            self._release()
        self._count, self._seen = len(people), now
        self._near = any(abs(p["x"]) <= NEAR_X for p in people)
        if not people:
            return self._release()

        best, all_ = select_most_dangerous(people, now_ts=now, max_age=MAX_AGE, snapshot_t=t)
        if not self._held and (best.id != self.pred.worker_id or t - self.pred.last_t > MAX_AGE):
            self.pred.reset()
        q = self.pred.update((best.x, best.y), t, best.id, now, distance=best.distance, will_enter_20cm=best.will_enter_20cm)
        active = self.cut.active or best.distance <= CUTIN_DISTANCE or best.will_enter_20cm
        self.cut.reset()                                     # 정지가 잠기지 않게 풀고, 방호 중이라는 것만 남김
        self.cut.active = active
        body = self.cut.width / 2 + WORKER_RADIUS + MARGIN
        blocked = not active and any(0 < direction * p["x"] <= NEAR_X and abs(p["y"] - robot_y) < body for p in people)
        c = self.cut.update(q, (0.0, robot_y), robot_valid=True, area_clear=not blocked,
                            other_workers=[(w.x, w.y) for w in all_ if w.id != best.id])
        if c.mode in ("NORMAL", "RELEASE"):
            return self._release()
        self._held, self.why = True, "person_in_path" if blocked else c.reason
        x, y, _ = c.cmd
        return [x - y, x + y, x + y, x - y], tuple(math.copysign(c.nominal_speed, v) if v else 0.0 for v in (x, y))

    @staticmethod
    def _people(front, rear, t):
        """이번에 실제로 보인 사람 (차선 근처만)을 팀원 코드의 입력 모양으로."""
        people = []
        for data, sign in ((front, 1), (rear, -1)):          # 후방은 앞뒤와 좌우가 모두 반대
            for w in data["workers"] if data else ():
                if w["src"] != "meas" or not w["in_lane"]:
                    continue
                y, d = sign * w["y"], cfg.LEFT_TAPE_OUTER_Y - sign * w["y"]
                people.append(dict(t=t, id=w["id"] if sign > 0 else 100000 + w["id"], valid=True, src="meas",
                                   x=sign * (w["x"] + cfg.ROBOT_HALF_LENGTH), y=y, distance=d,      # 카메라는 앞뒤 끝에 있다고 봄
                                   will_enter_20cm=d - sign * w["vy"] * FORECAST <= CUTIN_DISTANCE))
        return people

    def _stop(self, why):
        self.why = why
        return STOP

    def _release(self):
        self._held, self.why = False, ""
        self.pred.reset()
        self.cut.reset()

    def _write(self, led, buzzer):
        for name, on in (("led", led), ("buzzer", buzzer)):
            if on != self._on[name]:                         # 바뀔 때만 보냄
                self._on[name] = on
                self._set[name](on)
