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
                             worker_radius=WORKER_RADIUS, margin=MARGIN, allowance=0.0)
        self.why = ""              # 화면에 보일 이유 ("" = 방호 안 함)
        self._held = False         # 방호가 바퀴를 가지고 있는지
        self._out = self._key = None
        self._write(False, False)

    def step(self, front, rear, direction, side_d):
        """front, rear = 카메라별 좌표 결과 dict (main/control.py의 View.data). direction = 라인 추적의 진행 방향 (+1 앞, -1 뒤).
        side_d = 오른쪽 초음파 [m]. 라인 추적을 계속해도 되면 None, 아니면 (모터값, 속도)."""
        now = time.monotonic()
        warn = self.cut.update_right_warning(None if side_d is None else side_d * 100, now_ts=now)
        self._write(warn.red_led_on, warn.buzzer_on)         # 오른쪽 5cm 경고 (cutin_side 기능. 바퀴는 멈추지 않음)
        front, rear = (d if d is not None and 0 <= now - d["t"] <= MAX_AGE else None for d in (front, rear))
        key = (front and front["t"], rear and rear["t"], direction)
        if key != self._key:                                 # 새 결과가 있을 때만 다시 판단
            self._key, self._out = key, self._judge(front, rear, direction, now)
        return self._out

    def _judge(self, front, rear, direction, now):
        poses = {}
        if front and front["robot"]["ok"]:
            poses[+1] = front["robot"]["y"]
        if rear and rear["robot"]["ok"]:
            poses[-1] = -rear["robot"]["y"]                  # 뒤를 보면 좌우가 반대
        robot_y = poses.get(direction, poses.get(-direction))
        people = self._people(front if 1 in poses else None, rear if -1 in poses else None)
        if not people:
            return self._release()

        t = people[0]["t"]
        best, all_ = select_most_dangerous(people, now_ts=now, max_age=MAX_AGE, snapshot_t=t)
        if not self._held and (best.id != self.pred.worker_id or t - self.pred.last_t > MAX_AGE):
            self.pred.reset()
        q = self.pred.update((best.x, best.y), t, best.id, now, distance=best.distance, will_enter_20cm=best.will_enter_20cm)
        active = self.cut.active or best.distance <= CUTIN_DISTANCE or best.will_enter_20cm
        self.cut.reset()                                     # 정지가 잠기지 않게 풀고, 방호 중이라는 것만 남김
        self.cut.active = active
        c = self.cut.update(q, (0.0, robot_y), robot_valid=True, area_clear=True,
                            other_workers=[(w.x, w.y) for w in all_ if w.id != best.id])
        if c.mode in ("NORMAL", "RELEASE"):
            return self._release()
        self._held, self.why = True, c.reason
        x, y, _ = c.cmd
        return [x - y, x + y, x + y, x - y], tuple(math.copysign(c.nominal_speed, v) if v else 0.0 for v in (x, y))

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

    def _release(self):
        self._held, self.why = False, ""
        self.pred.reset()
        self.cut.reset()

    def _write(self, led, buzzer):
        for name, on in (("led", led), ("buzzer", buzzer)):
            if on != self._on[name]:                         # 바뀔 때만 보냄
                self._on[name] = on
                self._set[name](on)
