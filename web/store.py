"""토픽마다 최신 값을 카메라별로 저장하고, 브라우저에 보낼 상태를 만든다. 통신은 하지 않는다."""
import math
import threading
from collections import defaultdict, deque

TRACKS = (("tracking.worker_position", None), ("tracking.worker_visible", "visible"),
          ("tracking.worker_line_distance", "dist_to_line"), ("tracking.worker_line_time", "time_to_line"))
LONG = {"decision.vehicle_risk", "status.main", "status.estop", "perception.detections"}
BY_CAMERA = {"perception.detections", "perception.lane_pose"}
NAMES = {
    "perception.workers": "작업자 (전방)", "perception.rear_workers": "작업자 (후방)", "perception.lane": "차선",
    "perception.car": "차량 위치", "perception.cones": "라바콘", "perception.detections": "검출",
    "perception.lane_pose": "차선 자세", "sensor.ultrasonics": "초음파", "tracking.target": "추종 대상",
    "tracking.worker_position": "추적 위치", "tracking.worker_visible": "추적 보임",
    "tracking.worker_line_distance": "라인까지 거리", "tracking.worker_line_time": "라인 도달 시간",
    "tracking.cutin_workers": "끼어들기용 작업자", "decision.mode": "모드", "decision.vehicle_risk": "차량 경고",
    "control.wheels": "바퀴", "status.main": "main 상태", "status.estop": "긴급 정지",
}


class Rate:
    def __init__(self, window):
        self.window, self.times = window, deque()

    def add(self, now):
        self.times.append(now)
        self.get(now)

    def get(self, now):
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()
        return round(len(self.times) / self.window, 1)


class Store:
    def __init__(self, cfg, topics):
        self.cfg, self.lock = cfg, threading.RLock()
        self.last = {}              # (토픽, 카메라): (보낸 시각, 값)
        self.rates = defaultdict(lambda: Rate(cfg["RATE_WINDOW"]))
        self.keys = [(t, c) for t in topics for c in (cfg["CAMERAS"] if t in BY_CAMERA else (None,))]
        self.tracks = None          # 네 토픽의 t가 모두 같은 마지막 작업자 목록 (보낸 시각, 목록)

    def put(self, topic, sent, data, now):
        """맞는 값이면 저장하고 True."""
        if isinstance(sent, bool) or not isinstance(sent, (int, float)) or not math.isfinite(sent) or sent > now + 0.05:
            return False            # 시각이 없거나 미래면 믿을 수 없다 (time.time()이 섞인 경우 등)
        camera = data.get("camera") if topic in BY_CAMERA else None
        if topic in BY_CAMERA and camera not in self.cfg["CAMERAS"]:
            return False
        with self.lock:
            self.last[topic, camera] = sent, data
            self.rates[topic, camera].add(now)
            if topic in dict(TRACKS):
                self._join()
        return True

    def _join(self):
        got = [self.last.get((topic, None)) for topic, _ in TRACKS]
        if None in got or len({d["t"] for _, d in got}) != 1:
            return
        extra = [{w["id"]: w[key] for w in d["workers"]} for (_, d), (_, key) in zip(got[1:], TRACKS[1:])]
        self.tracks = min(s for s, _ in got), [
            dict(id=w["id"], x=w["x"], y=w["y"], **{key: e.get(w["id"]) for e, (_, key) in zip(extra, TRACKS[1:])})
            for w in got[0][1]["workers"]]

    def limit(self, topic):
        return self.cfg["TIMEOUT_LONG" if topic in LONG else "TIMEOUT"]

    def get(self, topic, now, camera=None):
        """끊겼으면 None."""
        with self.lock:
            sent, data = self.last.get((topic, camera), (None, None))
        return data if sent is not None and now - sent <= self.limit(topic) else None

    def tracker(self, now):
        """main이 작업자 추적값을 받고 있으면 True, main은 켜져 있는데 추적만 끊겼으면 False, main도 끊겼으면 None."""
        if self.get("status.main", now) is None and self.get("decision.mode", now) is None:
            return None
        with self.lock:
            main = max(self.last[k][0] for k in (("status.main", None), ("decision.mode", None), ("control.wheels", None)) if k in self.last)
            tracks = min(self.last.get((topic, None), (-math.inf,))[0] for topic, _ in TRACKS)
        return main - tracks <= self.cfg["TIMEOUT"]     # 지금 시각이 아니라 main의 마지막 값과 비교해, 둘이 함께 끊길 때 추적 끊김으로 잘못 알리지 않는다

    def boxes(self, camera, now):
        """{t: 찍은 시각, boxes}. 검출이 끊겼으면 None, 물체가 없으면 빈 목록."""
        d = self.get("perception.detections", now, camera)
        return None if d is None else dict(t=d["t"], boxes=[b for b in d["boxes"] or [] if b["bbox"]])

    def snapshot(self, now):
        with self.lock:
            cams = self.cfg["CAMERAS"]
            risk = self.get("decision.vehicle_risk", now)
            if risk is not None and risk["level"] is None:
                risk = None
            tracks = self.tracks[1] if self.tracks and now - self.tracks[0] <= self.cfg["TIMEOUT"] else None
            topics = []
            for t, c in self.keys:
                sent = self.last.get((t, c), (None,))[0]
                topics.append(dict(name=NAMES.get(t, t) + (f" {cams[c]['label']}" if c else ""), topic=t,
                                   hz=self.rates[t, c].get(now), age=None if sent is None else round(max(0.0, now - sent), 1),
                                   ok=sent is not None and now - sent <= self.limit(t)))
            return dict(status=self.get("status.main", now), mode=(self.get("decision.mode", now) or {}).get("mode"),
                        risk=risk, wheels=self.get("control.wheels", now), side=(self.get("sensor.ultrasonics", now) or {}).get("side_d"),
                        pose={c: self.get("perception.lane_pose", now, c) for c in cams}, boxes={c: self.boxes(c, now) for c in cams}, tracks=tracks, tracker=self.tracker(now), topics=topics)
