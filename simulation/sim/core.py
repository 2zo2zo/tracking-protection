"""시뮬레이터의 통신: detector·line_follow·sensors·motor인 척한다.

real에 적힌 프로그램은 실제로 켜져 있으므로 대신하지 않고, 가상 부품(sim/board.py)으로 연결한다.
"""
import math
import os
import time
from collections import deque

import messages
from bus import Publisher, Subscriber
from sim.board import Board
from sim.cones import Cones
from sim.crowd import Crowd
from sim.models import choices, first
from sim.traffic import Traffic, kmh
from sim.weather import Weather
from sim.world import World

PROGRAMS = ("detector", "line_follow", "sensors", "motor")


class Sim:
    def __init__(self, cfg, real=(), parts_drive=False):
        """parts_drive = motor 프로그램 없이 코드가 바퀴를 직접 돌린다."""
        self.cfg = cfg
        self.direct = parts_drive
        self.movable = "motor" not in real     # odom을 motor가 계산하면 로봇을 손으로 옮긴 것을 모른다
        # tools/launch.py가 켠 motor는 다시 켤 수 있어서, 위치 초기화는 된다
        self.can_home = self.movable or bool(os.environ.get("MOTOR_RESTARTS"))
        self.parts_drive = parts_drive or "motor" in real
        self.board = None
        # alarm을 시험할 수 있게 vehicle_risk가 없으면 정한 단계를 대신 보낸다 (숫자 키 0~3)
        self.risk_test = "alarm" in real and "vehicle_risk" not in real
        self.risk_level = 0
        self.world = World(cfg)
        self.crowd = Crowd(self.world)
        self.cones = Cones(self.crowd)
        self.traffic = Traffic(self.world)
        self.weather = Weather(self.world)
        self.pubs = {}
        try:
            for p in (*PROGRAMS, *(["vehicle_risk"] if self.risk_test else [])):
                if p not in real:
                    self.pubs[p] = Publisher(cfg, p)
            if real or parts_drive:
                self.board = Board(cfg)
                self.board.yolo = first(cfg)
        except RuntimeError:
            self._close_pubs()
            raise
        self.boxes = {}     # 카메라: (받은 시각, 실제 detector가 보낸 objects). 화면 표시용
        self.sub = Subscriber(cfg, ("cmd", "state", *(["detections"] if "detector" in real else []),
                                    *(["vehicle_risk"] if "vehicle_risk" in real else []),
                                    *(["follow_goal"] if "follower" in real else []),
                                    *(["workers"] if {"follower", "worker_tracker"} & set(real) else [])))
        self.tracking = "worker_tracker" in real    # 추적 결과를 화면에 띄운다
        self.poses = deque(maxlen=cfg["SIM"]["LOOP_HZ"])    # (시각, x, y, yaw). 메시지 시각의 로봇 위치를 찾는 데 쓴다
        self.auto = "behavior_manager" in real      # 로봇이 스스로 움직인다
        self.plans = "follower" in real             # 1모드의 follow_goal이 나온다
        self.shown = {}     # 화면 표시용. "state", "follow_goal": (받은 시각, 메시지), "goal"과 "target": (받은 시각, 트랙 좌표),
                            # "tracks"와 "cones": (받은 시각, 추적 목록 [(worker나 cone, 트랙 좌표)])
        self.risk = None    # 실제 vehicle_risk가 보낸 마지막 (받은 시각, 메시지). 화면 표시용
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = -math.inf
        self.direction = "forward"
        s = cfg["SIM"]
        self.rates = {name: s[name.upper() + "_HZ"] / s["LOOP_HZ"]
                      for name in ("detections", "line_state", "ultrasonic", "odom")}
        # 탐지는 AI HAT+ 하나가 두 카메라를 번갈아 처리하고, 결과는 늦게 나온다
        self.rates["detections"] = min(2 * s["DETECTIONS_HZ"], cfg["PI"]["DETECTOR_FPS"]) / s["LOOP_HZ"]
        self.rates["vehicle_risk"] = cfg["PI"]["CHANNEL_HZ"]["vehicle_risk"] / s["LOOP_HZ"]
        self.phase = dict.fromkeys(self.rates, 0.0)
        self.camera = "front"
        self.delayed = deque()    # (보낼 시각, detections)

    @property
    def cmd_alive(self):
        return time.monotonic() - self.cmd_time <= self.cfg["CMD_TIMEOUT"]

    def reset(self):
        """장면을 켰을 때로 되돌린다. 로봇의 위치와 다른 프로그램(main, worker_tracker 등)의 상태는 그대로다."""
        self.world.home_camera()
        if self.board:
            self.board.servos.clear()       # 아직 반영하지 않은 카메라 각도
        self.world.cones.clear()
        self.traffic.reset()
        self.crowd.reset()
        self.weather.reset()
        self.risk_level = 0
        self.poses.clear()
        self.delayed.clear()        # 되돌리기 전에 찍은 탐지
        self.shown.clear()

    def home_robot(self):
        """로봇만 시작 위치로. motor가 켜져 있으면 tools/launch.py가 그것을 껐다 켜는 사이에 옮긴다 (odom도 시작 위치부터 다시 센다)."""
        if self.movable:
            self.world.home_robot()
        elif self.can_home:
            self.board.home = "wanted"

    def next_yolo(self):
        """detector와 가상 hailo_yolo가 쓸 모델을 다음 것으로. 둘 다 없으면(시뮬레이터가 탐지를 대신하면) 바꿀 것이 없다."""
        if self.board:
            names = list(choices(self.cfg))
            self.board.yolo = names[(names.index(self.board.yolo) + 1) % len(names)]

    def _receive(self):
        for channel, msg in self.sub.poll():
            if channel == "detections":
                self.boxes[msg.get("camera")] = time.monotonic(), msg.get("objects") or []
                continue
            if channel == "vehicle_risk":
                self.risk = time.monotonic(), msg
                continue
            if channel in ("state", "workers", "follow_goal"):
                self._remember(channel, msg)
            if channel in ("workers", "follow_goal"):
                continue
            if channel == "state":    # 라인을 볼 카메라를 고르는 데만 쓴다
                if msg.get("direction") in ("forward", "backward"):
                    self.direction = msg["direction"]
                continue
            try:
                cmd = (float(msg["vx"]), float(msg["vy"]), float(msg["wz"]))
            except (KeyError, TypeError, ValueError):
                cmd = (math.nan,)
            if all(math.isfinite(v) for v in cmd):
                self.cmd, self.cmd_time = cmd, time.monotonic()
            else:
                print(f"[sim] 잘못된 cmd를 무시합니다: {msg}")

    def _remember(self, channel, msg):
        """화면에 보일 상태, 따라가는 작업자, 목표 위치. 좌표는 받은 순간의 로봇 위치로 바꿔 둔다."""
        now = time.monotonic()
        if channel == "workers":
            if messages.validate("workers", msg):       # 형식이 틀리면 "추적 끊김"으로 보이게 둔다
                return
            pose = self._pose_at(msg["t"])
            lens = self.cfg["FRONT_CAM_X"]      # workers의 x는 로봇 중심이 아니라 전방 카메라 렌즈 아래에서 잰다
            tracks = [(w, self.world.to_track(w["x"] + lens, w["y"], pose)) for w in msg["workers"]]
            self.shown["tracks"] = now, tracks
            self.shown["cones"] = now, [(c, self.world.to_track(c["x"] + lens, c["y"], pose)) for c in msg.get("cones", [])]
            target = self.latest("follow_goal", {}).get("target_id")
            for w, spot in tracks:
                if target is not None and w["id"] == target:
                    self.shown["target"] = now, spot
            return
        self.shown[channel] = now, msg
        if channel == "follow_goal":
            if msg.get("target_id") is None or not msg.get("goal"):     # 따라갈 사람이 없다
                self.shown.pop("goal", None)
                self.shown.pop("target", None)
            else:
                self.shown["goal"] = now, self.world.to_track(*msg["goal"])

    def _pose_at(self, t):
        """시각 t에 가장 가까운 때의 로봇 (x, y, yaw). 기록이 없으면 지금 위치."""
        return min(self.poses, key=lambda p: abs(p[0] - t))[1:] if self.poses else None

    def latest(self, name, default=None):
        """shown의 값. 끊겼으면 default."""
        t, value = self.shown.get(name, (-math.inf, None))
        return value if time.monotonic() - t <= self.cfg["MSG_MAX_AGE"] else default

    def mode_text(self):
        """화면에 쓸 behavior_manager의 상태와 follower의 대상. 둘 다 켜지 않았으면 빈 글."""
        parts = []
        if self.auto:
            parts.append("상태 " + str((self.latest("state") or {}).get("mode", "끊김")))
        if self.plans:
            goal = self.latest("follow_goal")
            parts.append("follower 끊김" if goal is None else "대상 없음" if goal.get("target_id") is None
                         else f"대상 {goal['target_id']}번 {goal.get('reason')}")
        return "  ".join(parts)

    def block_target(self):
        """behavior_manager가 고른 막을 작업자의 번호(state.target_id). 없거나 끊겼으면 None."""
        return self.latest("state", {}).get("target_id")

    def track_text(self):
        """화면에 쓸 추적 요약."""
        tracks, target = self.latest("tracks"), self.block_target()
        if tracks is None:
            return "추적 끊김"
        lost = sum(not w["visible"] for w, _ in tracks)
        return (f"추적 {len(tracks)}명" + (f" (예측 {lost}명)" if lost else "")
                + ("" if target is None else f"  대상 {target}번"))

    def risk_text(self, gap="  "):
        """화면에 쓸 차량 경고 단계, 남은 시간, 접근 속도(실제 도로로 환산). gap은 참값 앞에 넣을 글자."""
        if self.risk_test:
            return f"차량 경고 시험 {self.risk_level}단계"
        if self.risk is None:
            return ""
        t, msg = self.risk
        if time.monotonic() - t > self.cfg["MSG_MAX_AGE"]:
            return "차량 경고 끊김"
        ttc, distance, true = msg.get("ttc"), msg.get("distance"), self.world.vehicle_ttc()
        speed = distance / ttc if ttc and distance else None      # 바로 옆이면 둘 다 0이라 뺀다
        return (f"차량 경고 {msg.get('level')}단계" + (f"  TTC {ttc:.1f}초" if ttc is not None else "")
                + ("  " + kmh(self.cfg, speed) if speed else "")
                + (f"{gap}(실제 {true:.1f}초)" if true is not None else ""))

    def _due(self, name):
        """이번 주기에 보낼 개수."""
        self.phase[name] += self.rates[name]
        n = int(self.phase[name] + 1e-9)
        self.phase[name] -= n
        return n

    def step(self, dt):
        """한 주기: 명령 받기 -> 이동 -> 센서 값 보내기."""
        self._receive()
        if self.board and self.board.home == "ready":
            self.board.home = None
            self.world.home_robot()
        if not self.cmd_alive:
            self.cmd = (0.0, 0.0, 0.0)
        if self.direct:
            v = self.board.measured_velocity(dt)
        else:
            v = self.board.velocity() if self.parts_drive else self.cmd
        self.world.move_robot(*self.weather.drive(v, dt), dt)
        while self.board and self.board.servos:
            self.world.set_servo(*self.board.servos.popleft())
        self.world.move_camera(dt)
        self.crowd.step(dt)
        self.traffic.step(dt)
        self.weather.step(dt)
        if self.weather.tornado:
            self.cones.blow(self.weather.pull, dt)
        t, w = time.monotonic(), self.world
        self.poses.append((t, w.x, w.y, w.yaw))
        if self.board:
            us = w.ultrasonic(t)
            self.board.steps += 1
            self.board.ranges = {"front": us["front"], "right": us["right"]}
        now = time.monotonic()
        for _ in range(self._due("detections")):    # t는 찍은 시각이라 받는 쪽에서 지연을 알 수 있다
            self.delayed.append((now + self.cfg["PI"]["DETECT_LATENCY"], w.detections(self.camera, t)))
            self.camera = "rear" if self.camera == "front" else "front"
        while self.delayed and self.delayed[0][0] <= now + dt / 2:
            self._send("detections", self.delayed.popleft()[1])
        if self._due("line_state"):
            self._send("line_state", w.line_state(self.direction, t))
        if self._due("ultrasonic"):
            self._send("ultrasonic", w.ultrasonic(t))
        if self._due("odom"):
            self._send("odom", w.odom(t))
        if self._due("vehicle_risk"):
            ttc = {1: 2.5, 2: 1.5, 3: 0.5}.get(self.risk_level)
            self._send("vehicle_risk", messages.make_vehicle_risk(self.risk_level, ttc, ttc and ttc * 0.3, 1, t))

    def _send(self, channel, msg):
        """실제 프로그램이 보내는 채널이면 보내지 않는다."""
        pub = self.pubs.get(self.cfg["CHANNELS"][channel])
        if pub:
            pub.send(channel, msg)

    def _close_pubs(self):
        for p in self.pubs.values():
            p.close()

    def close(self):
        self._close_pubs()
        self.sub.close()
        if self.board:
            self.board.close()
