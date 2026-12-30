"""통합 자동 검증의 판정: sim/scenario.py가 남긴 기록(참 위치, 바퀴, LED, 부저, main의 상태)을 읽는다.

기준값은 config.yaml의 FEATURES: INTEGRATION: CHECK. judge()의 결과: {"ok", "fails": [이유], "untested": 이유, "values": {이름: 값}}
ok = True 통과, False 실패, None 시험되지 않음 (보려던 장면이 나오지 않음. 이유는 untested에 있고, 통과가 아니다)
"""
import math

from sim.scenario import polygon_gap, robot_corners, worker_corners

RED, YELLOW, OFF = [255, 0, 0], [255, 255, 0], [0, 0, 0]
TTC = {1: "TTC_CAUTION", 2: "TTC_WARN", 3: "TTC_DANGER"}
OWNER = {"1": "manual/driving", "2": "manual/cutin", "3": "manual/cutin", "4": "manual/cutin", "5": "auto/driving", "6": "auto/avoidance_side",
         "7": "auto/avoidance_side", "8": "auto/avoidance_side", "9": "auto/avoidance_side", "10": "main", "11": "simulation/vehicle_risk",
         "12": "simulation/vehicle_risk", "13": "simulation, main", "14": "main"}


class Record:
    """기록 하나. 시각은 모두 시나리오 시작부터의 초."""

    def __init__(self, log, cfg):
        self.cfg, self.c, self.t0 = cfg, cfg["FEATURES"]["INTEGRATION"]["CHECK"], log["samples"][0][0]
        self.flip = 1 if cfg["WORK_LANE"] == 2 else -1
        self.samples = [dict(zip(("t", "x", "y", "yaw", "pwm", "led", "beep", "people", "cars"), [s[0] - self.t0, *s[1:]])) for s in log["samples"]]
        self.marks = [(t - self.t0, m) for t, m in log["marks"]]
        self.motor = [(t - self.t0, i, v) for t, i, v in log["motor"]]
        self.main = [(t - self.t0, a) for t, a in log["main"]]
        self.end = self.samples[-1]["t"]

    def at(self, mark):
        return next((t for t, m in self.marks if m == mark), None)

    def span(self, a=0.0, b=math.inf):
        return [s for s in self.samples if a <= s["t"] <= b]

    def d(self, y):
        return -self.flip * y - self.cfg["LINE_WIDTH"] / 2

    def gap(self, s, name):
        x, y = s["people"][name]
        return polygon_gap(robot_corners(self.cfg, s["x"], s["y"], s["yaw"]), worker_corners(self.cfg, x, y))

    def local_x(self, s, name):
        x, y = s["people"][name]
        return (x - s["x"]) * math.cos(s["yaw"]) + (y - s["y"]) * math.sin(s["yaw"])

    def closest(self, a=0.0, b=math.inf):
        """(가장 가까웠던 거리, 그때 시각, 누구). 작업자가 없으면 None."""
        return min(((self.gap(s, n), s["t"], n) for s in self.span(a, b) for n in s["people"]), default=None)

    def over_line(self):
        """로봇 몸이 왼쪽 테이프의 바깥 끝을 넘은 가장 큰 거리. 넘지 않았으면 0."""
        return max(0.0, max(self.flip * y for s in self.samples for _, y in robot_corners(self.cfg, s["x"], s["y"], s["yaw"])))

    def runs(self, test, a=0.0, b=math.inf):
        """test가 이어서 참인 구간들 [(시작, 끝)]."""
        out, start, last = [], None, None
        for s in self.span(a, b):
            if test(s):
                start = s["t"] if start is None else start
                last = s["t"]
            elif start is not None:
                out.append((start, last))
                start = None
        return out + ([(start, last)] if start is not None else [])

    def beside(self, name, a=0.0):
        """옆에 서서 1초 넘게 있기 시작한 시각. 없으면 None."""
        half = self.cfg["ROBOT_LENGTH"] / 2
        runs = self.runs(lambda s: name in s["people"] and not any(s["pwm"]) and abs(self.local_x(s, name)) <= half, a)
        return next((p for p, q in runs if q - p >= self.c["STILL_TIME"] - 0.05), None)

    def first(self, test, a=0.0):
        return next((s["t"] for s in self.span(a) if test(s)), None)

    def told(self, a=0.0, b=math.inf):
        return [(t, m) for t, m in self.main if a <= t <= b]

    def states(self, *keys, a=0.0, b=math.inf):
        """main의 상태가 바뀐 차례 [(시각, 값들)]."""
        out = []
        for t, m in self.told(a, b):
            v = tuple(m[k] for k in keys)
            if not out or out[-1][1] != v:
                out.append((round(t, 2), v))
        return out


def cm(v):
    return f"{v * 100:.1f} cm"


def judge(log, cfg):
    name, r = log["scenario"], Record(log, cfg)
    number = name.split("_")[0].rstrip("abcdy")
    c, fails, v = r.c, [], {}
    if r.at("ready") is None:
        fails.append("전방 각도 보정이 끝나지 않음")
    # 공통 기록
    near, over = r.closest(), r.over_line()
    v["최소 거리"], v["라인 넘음"] = near and near[0], over
    if near and near[0] <= 0 and number != "3":
        fails.append(f"작업자 {near[2]}와 접촉 (겹친 깊이 {cm(-near[0])}, {near[1]:.1f}초)")
    if over > 0:
        fails.append(f"로봇 몸이 라인을 {cm(over)} 넘음")
    rates(r, v, fails)
    untested = {"1": follow, "2": block, "3": comeback, "4": vanish, "5": patrol, "6": guard, "7": guard, "8": passer, "9": release, "10": switch,
     "11": cars, "12": cars, "13": tracker_off if name in ("13c", "13d") else cut_off, "14": main_off}[number](r, v, fails, name)
    return {"scenario": name, "ok": None if untested else not fails, "fails": fails, "untested": untested or "", "values": v,
            "why": r.states("mode", "cut", "ppc", "guard", "why", "drive"), "marks": r.marks}


def rates(r, v, fails):
    """카메라별 초당 탐지 횟수. 모드를 켠 뒤부터 main이 살아 있는 동안. 라바콘만 찾는 모델은 두 카메라를 합쳐 따로 센다."""
    key = next((t for t, m in r.marks if m.startswith("key")), 0.0)
    told = r.told(key)
    if len(told) < 2 or told[-1][0] - told[0][0] < 1:
        return
    (t1, a), (t2, b) = told[0], told[-1]
    span, n = t2 - t1, {k: b.get(k, 0) - a.get(k, 0) for k in ("front", "rear", "cone")}     # 예전 기록에는 cone이 없다
    v["전방 탐지/초"], v["후방 탐지/초"] = n["front"] / span, n["rear"] / span
    v["라바콘 탐지/초"] = n["cone"] / span
    v["YOLO ms"], v["main 반복/초"] = (b["busy"] - a["busy"]) / max(sum(n.values()), 1) * 1000, (len(told) - 1) / span
    if min(v["전방 탐지/초"], v["후방 탐지/초"]) < r.c["DETECT_HZ"]:
        cause = "PC가 느림" if v["YOLO ms"] > r.c["DETECT_MS"] else "코드 문제"
        fails.append(f"탐지가 느림 (전방 {v['전방 탐지/초']:.1f}, 후방 {v['후방 탐지/초']:.1f}, 라바콘 {v['라바콘 탐지/초']:.1f}번/초, YOLO {v['YOLO ms']:.0f} ms → {cause})")


def in_range(r, name, a, b=math.inf):
    """따라갈 거리를 지킨 가장 긴 시간과 그 시작."""
    low, high = r.c["FOLLOW_RANGE"]
    runs = r.runs(lambda s: name in s["people"] and low <= r.local_x(s, name) - r.cfg["FRONT_CAM_X"] <= high, a, b)
    return max(((q - p, p) for p, q in runs), default=(0.0, None))


def follow(r, v, fails, name):
    stood = r.at("stood") or r.end
    v["따라간 거리 유지"] = in_range(r, "A", stood)[0]
    last = r.samples[-1]
    v["마지막 거리"] = r.local_x(last, "A") - r.cfg["FRONT_CAM_X"]
    if v["따라간 거리 유지"] < r.c["FOLLOW_TIME"]:
        fails.append(f"40~60 cm를 {r.c['FOLLOW_TIME']:.0f}초 유지하지 못함 (마지막 거리 {cm(v['마지막 거리'])})")


def block(r, v, fails, name):
    inside = r.first(lambda s: "A" in s["people"] and r.d(s["people"]["A"][1]) <= r.cfg["ZONE_BLOCK"], r.at("approach") or r.end)
    if inside is None:
        fails.append("작업자가 라인 20 cm 안에 들어오지 못함")
        return
    done = r.beside("A", inside)
    v["막는 시간"] = None if done is None else done - inside
    if done is None or done - inside > r.c["BLOCK_LIMIT"]:
        fails.append("옆에 서지 못함" if done is None else f"옆에 서는 데 {done - inside:.1f}초 걸림")


def comeback(r, v, fails, name):
    back = r.at("retreat")
    if back is None:
        fails.append("물러나기 전에 끝남")
        return
    near = r.closest(back)
    v["최소 거리"] = near[0]
    if near[0] <= 0:
        fails.append(f"물러난 뒤 접촉 (겹친 깊이 {cm(-near[0])})")
    v["막았는가"] = r.beside("A", r.at("approach")) is not None
    away = r.first(lambda s: r.d(s["y"]) >= r.cfg["ZONE_BLOCK"], back)
    v["라인에서 떨어짐"] = None if away is None else away - back
    if not v["막았는가"]:
        fails.append("물러나기 전에 막지 못해 복귀를 볼 수 없음")
    if away is None:
        fails.append("라인에서 20 cm 이상 떨어지지 않음")
        return
    low, high = r.c["FOLLOW_RANGE"]
    moved = r.runs(lambda s: low <= r.local_x(s, "A") - r.cfg["FRONT_CAM_X"] <= high and mode_at(r, s["t"], "cut") == "IDLE", away)
    good = next((p for p, q in moved if q - p >= r.c["FOLLOW_TIME"] - 0.05), None)
    v["다시 따라감"] = None if good is None else good - back
    if good is None or good - back > r.c["RETURN_LIMIT"]:
        fails.append(f"{r.c['RETURN_LIMIT']}초 안에 다시 따라가지 않음 (끝날 때 cutin {r.main[-1][1]['cut']}, 추종 {r.main[-1][1]['ppc'] or '-'})")


def mode_at(r, t, key):
    """그때 main의 상태."""
    low, high = 0, len(r.main)
    while low < high:
        mid = (low + high) // 2
        low, high = (mid + 1, high) if r.main[mid][0] <= t else (low, mid)
    return r.main[low - 1][1][key] if low else None


def vanish(r, v, fails, name):
    gone = r.at("vanish")
    if gone is None:
        fails.append("작업자가 라인에 다가가지 못함")
        return
    if mode_at(r, gone, "cut") == "IDLE":
        fails.append(f"사라지기 전에 막기를 시작하지 않아 기다림을 볼 수 없음 (추종 {mode_at(r, gone, 'ppc') or '-'})")
        return
    cuts = r.states("cut", a=gone)
    back = next((t for t, (cut,) in cuts if cut in ("BACK", "RETURN", "LINE", "IDLE")), None)
    done = next((s["t"] for s in r.span(back or r.end) if r.d(s["y"]) >= r.cfg["ZONE_BLOCK"]), None) if back else None
    v["기다린 시간"], v["복귀까지"] = back and back - gone, done and done - gone
    v["cutin 상태"] = " → ".join(cut for _, (cut,) in cuts)
    low, high = r.c["LOST_WAIT"]
    if back is None or not low <= back - gone <= high:
        fails.append(f"기다린 시간이 약 20초가 아님 ({'복귀하지 않음' if back is None else f'{back - gone:.1f}초'})")
    if done is None or done - gone > r.c["LOST_LIMIT"]:
        fails.append(f"{r.c['LOST_LIMIT']}초 안에 복귀하지 않음")


def patrol(r, v, fails, name):
    turns, start = [t for t, m in r.marks if m == "turn"], next((t for t, m in r.marks if m == "key 3"), r.end)
    v["방향 전환"] = len(turns)
    if len(turns) < 4:
        fails.append(f"2회 왕복을 못 함 (방향 전환 {len(turns)}번)")
    stops = r.runs(lambda s: not any(s["pwm"]), start + 1)
    v["가장 긴 정지"] = max((q - p for p, q in stops), default=0.0)
    if v["가장 긴 정지"] > r.c["STOP_MAX"]:
        fails.append(f"{v['가장 긴 정지']:.1f}초 동안 멈춤")
    xs = [x for s in r.samples for x, _ in robot_corners(r.cfg, s["x"], s["y"], s["yaw"])]
    v["움직인 범위"] = f"{min(xs):.2f}~{max(xs):.2f} m"
    if min(xs) < 0 or max(xs) > r.cfg["TRACK_LENGTH"]:
        fails.append(f"도로 끝을 넘어감 ({v['움직인 범위']})")


def guard(r, v, fails, name):
    go = r.at("approach")
    if go is None or "A" not in r.samples[-1]["people"]:
        fails.append("작업자가 출발하지 못함")
        return
    half, tape = r.cfg["SIM"]["WORKER_BOX"]["WIDTH"] / 2, r.cfg["LINE_WIDTH"] / 2
    cross = r.first(lambda s: r.d(s["people"]["A"][1]) - half <= tape, go)
    done = r.beside("A", go)
    near = r.first(lambda s: r.d(s["people"]["A"][1]) <= 0.30, go)
    v["막는 시간"] = None if done is None else done - go
    v["30 cm부터"] = None if None in (done, near) else done - near
    v["작업자가 라인에 닿음"] = None if cross is None else cross - go
    if r.at("no reverse") is not None:
        fails.append("도로 끝에서 멈춰 후진하지 않음")
    elif r.at("robot stopped early") is not None:
        fails.append("작업자가 걷기 전에 로봇이 멀리서 멈춤")
    if done is None:
        fails.append(f"옆에 서지 못함 (끝날 때 {r.main[-1][1]['why'] or r.main[-1][1]['drive']})")
    if cross is not None and (done is None or cross < done):
        fails.append("막기 전에 작업자가 라인에 닿음")


def passer(r, v, fails, name):
    if r.at("approach") is None:
        fails.append("작업자가 출발하지 못함")
    if r.at("robot stopped early") is not None:
        fails.append("작업자가 걷기 전에 로봇이 멀리서 멈춤")
    v["지나간 사람과의 거리"] = min((r.gap(s, "B") for s in r.samples if "B" in s["people"]), default=None)
    v["막았는가"] = r.beside("A", r.at("approach") or r.end) is not None


def release(r, v, fails, name):
    back = r.at("retreat")
    if back is None or r.beside("A") is None:
        fails.append(f"막지 못해 복귀를 볼 수 없음 (끝날 때 {r.main[-1][1]['why']})")
        return
    clear = r.first(lambda s: r.d(s["people"]["A"][1]) >= r.c["CLEAR_D"], back)
    runs = r.runs(lambda s: any(s["pwm"]) and mode_at(r, s["t"], "guard") == "NORMAL", clear or r.end)
    again = next((p for p, q in runs if q - p >= 1.0), None)
    v["다시 출발"] = None if again is None else again - clear
    if again is None or again - clear > r.c["RESUME_LIMIT"]:
        fails.append(f"{r.c['RESUME_LIMIT']}초 안에 라인추종으로 돌아가지 않음 (끝날 때 {r.main[-1][1]['why']})")


def switch(r, v, fails, name):
    keys = [(t, m[4:]) for t, m in r.marks if m.startswith("key")]
    v["모드 전환"] = len(keys)
    v["움직이던 중 전환"] = 0
    for i, (t, key) in enumerate(keys):
        after = [(w, m, s) for w, m, s in r.motor if w >= t][:4]
        before = {m: s for w, m, s in r.motor if w < t}
        v["움직이던 중 전환"] += any(before.values())
        if [s for _, _, s in after] != [0] * 4 or sorted(m for _, m, _ in after) != [0, 1, 2, 3]:
            fails.append(f"{t:.1f}초 {key} 키: 바퀴를 먼저 멈추지 않음")
        if key == "1":
            end = keys[i + 1][0] if i + 1 < len(keys) else r.end
            rest = r.span(t + 0.1, end)
            far = max(math.dist((s["x"], s["y"]), (rest[0]["x"], rest[0]["y"])) for s in rest)
            v["STOP에서 움직임"] = max(far, v.get("STOP에서 움직임", 0.0))
            if far >= r.c["STOP_MOVE"] or any(any(s["pwm"]) for s in rest):
                fails.append(f"STOP인데 움직임 ({cm(far)})")
    if len(keys) < 8:
        fails.append("모드 전환을 다 하지 못함")


def true_ttc(r, t):
    """그때 차량이 로봇 뒤 끝에 닿기까지의 참 시간. 로봇의 움직임도 넣는다. 다가오지 않으면 None."""
    now = [s for s in r.span(t - 0.3, t) if s["cars"]]
    if len(now) < 2:
        return None
    room = [s["x"] - r.cfg["ROBOT_LENGTH"] / 2 - s["cars"][0][0] for s in (now[0], now[-1])]
    speed = (room[0] - room[1]) / (now[-1]["t"] - now[0]["t"])
    return room[1] / speed if speed > 0.01 else None


def alarm_errors(r, a, b):
    """main이 받은 단계와 LED·부저가 다른 구간. 단계가 바뀐 직후는 뺀다."""
    out, states = [], r.states("risk", a=a, b=b)
    for i, (t, (level,)) in enumerate(states):
        end = states[i + 1][0] if i + 1 < len(states) else min(b, r.end)
        rows = r.span(t + 0.15, end - 0.2)      # main은 LED를 켠 뒤에 상태를 알린다
        if not level or end - t < 0.8 or not rows:
            continue
        colors, beeps = {tuple(s["led"]) for s in rows}, {s["beep"] for s in rows}
        want = {1: ({tuple(YELLOW)}, {False}), 2: ({tuple(YELLOW), tuple(OFF)}, {True, False}), 3: ({tuple(RED), tuple(OFF)}, {True})}[level]
        if (colors, beeps) != want:
            out.append(f"{level}단계의 LED·부저가 다름 (LED {sorted(colors)}, 부저 {sorted(beeps)})")
    return out


def cars(r, v, fails, name):
    start = r.at("car")
    if start is None:
        fails.append("차량을 보내지 못함")
        return
    passed = r.first(lambda s: s["cars"] and s["cars"][0][0] >= s["x"] - r.cfg["ROBOT_LENGTH"] / 2, start) or r.end
    levels = r.states("risk", a=start, b=passed)
    order = [level for _, (level,) in levels if level]
    v["단계 순서"] = "→".join(map(str, order)) or "없음"
    for level in (1, 2, 3):
        t = next((t for t, (k,) in levels if k == level), None)
        true = None if t is None else true_ttc(r, t)
        v[f"{level}단계 TTC"] = true
        want = r.cfg[TTC[level]]
        if t is None:
            fails.append(f"{level}단계가 안 켜짐")
        elif true is None or abs(true - want) > r.c["TTC_TOL"]:
            fails.append(f"{level}단계가 실제 TTC {'?' if true is None else f'{true:.1f}'}초에 켜짐 (기준 {want:.0f}±{r.c['TTC_TOL']}초)")
    if order != sorted(set(order)):
        fails.append(f"단계가 차례로 오르지 않음 ({v['단계 순서']})")
    fails += alarm_errors(r, start, r.end)
    if name.startswith("12"):
        held = r.beside("A", r.at("approach") or r.end)
        v["막는 중이었는가"] = held is not None and held < start
        if not v["막는 중이었는가"]:
            fails.append("차가 올 때 막고 있지 않았음")
        key, want = ("cut", "GUARD") if name == "12a" else ("guard", "HOLD")
        seen = [m[key] for _, m in r.told(start, r.end)]
        moved = [s for s in r.span(start) if any(s["pwm"])]
        v["방호 유지"] = not moved
        if v["막는 중이었는가"] and moved:
            fails.append(f"차가 오는 동안 방호가 풀림 (상태 {', '.join(dict.fromkeys(seen))}, 기대 {want})")


def cut_off(r, v, fails, name):
    t = next((t for t, m in r.marks if m.startswith("kill")), None)
    if t is None:
        fails.append("차량 경고가 켜지지 않아 끄지 못함")
        return
    levels = r.states("risk", a=t)
    v["끈 뒤 단계"] = " → ".join("끊김" if k is None else str(k) for _, (k,) in levels)
    solid = [(p, q) for p, q in r.runs(lambda s: s["led"] == RED, t) if q - p >= 1.0]      # 깜빡임이 아닌 빨강
    v["빨간불까지"] = solid[0][0] - t if solid else None
    low, high = r.c["KEEP"]
    if not solid:
        fails.append("빨간불이 계속 켜지지 않음")
        return
    if not low <= solid[0][0] - t <= high:
        fails.append(f"마지막 경고를 약 1초 유지하지 않음 ({solid[0][0] - t:.1f}초 뒤 빨간불)")
    if solid[-1][1] < r.end - 0.2 or len(solid) > 1:
        fails.append("빨간불이 도중에 꺼짐")


def tracker_off(r, v, fails, name):
    """13c, 13d. 막는 중에 worker_tracker가 꺼져도 2번, 6번의 기준을 지키는지. 막기를 시작하지 않았으면 그 이유를 돌려준다."""
    t = r.at("kill worker_tracker")
    key, rule = ("cut", block) if name == "13c" else ("guard", guard)
    if t is None:
        last = r.main[-1][1]
        return f"막기를 시작하지 않아 worker_tracker를 끄지 않음 (끝날 때 {last['ppc'] if name == '13c' else last['why'] or last['drive']})"
    rule(r, v, fails, name)
    done = r.beside("A", t)
    v["끈 뒤 상태"] = " → ".join(k for _, (k,) in r.states(key, a=t))
    v["끈 뒤 옆에 서기까지"] = None if done is None else done - t
    v["끈 뒤 가장 긴 정지"] = max((q - p for p, q in r.runs(lambda s: not any(s["pwm"]), t, done or math.inf)), default=0.0)
    v["방호"] = "안 됨" if [f for f in fails if not f.startswith("탐지가 느림")] else "됨"      # 탐지 속도와 나누어 본다


def main_off(r, v, fails, name):
    t = r.at("kill main")
    before = [s for s in r.span(t - 0.3, t)] if t else []
    if not before or not any(any(s["pwm"]) for s in before):
        fails.append("바퀴가 도는 중에 끄지 못함")
        return
    after = r.span(t + r.c["MAIN_OFF"])
    stop = r.first(lambda s: not any(s["pwm"]), t)
    v["바퀴가 멈춘 시간"] = None if stop is None else stop - t
    v["꺼진 뒤 움직인 거리"] = math.dist((before[-1]["x"], before[-1]["y"]), (after[-1]["x"], after[-1]["y"]))
    if any(any(s["pwm"]) for s in after):
        fails.append(f"main이 꺼진 뒤에도 바퀴가 계속 돎 ({after[-1]['pwm']}, {after[-1]['t'] - t:.0f}초 동안 {cm(v['꺼진 뒤 움직인 거리'])})")
