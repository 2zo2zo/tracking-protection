"""시뮬레이터 3D 화면과 조작 (Panda3D). 트랙 좌표를 그대로 쓰고 z는 바닥에서의 높이다."""
import math
import sys
import time
from pathlib import Path

from panda3d.core import loadPrcFileData

loadPrcFileData("", "audio-library-name null\nsync-video false\n"
                    "framebuffer-multisample true\nmultisamples 4\nnotify-level warning")

from direct.gui.DirectGui import DGG, DirectButton, OnscreenText  # noqa: E402
from direct.showbase.ShowBase import ShowBase  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from panda3d.core import (AmbientLight, AntialiasAttrib, BitMask32, Camera, CardMaker, CullFaceAttrib, DirectionalLight,  # noqa: E402
                          Filename, FrameBufferProperties, GraphicsOutput, GraphicsPipe, KeyboardButton, LineSegs, PerspectiveLens, Plane, PlaneNode, Point3, SamplerState, TextNode,
                          Texture, TextureStage, TransparencyAttrib, Vec3, WindowProperties)

from config import blank_rows  # noqa: E402
from sim import car_model, cone_model, robot_model, shapes  # noqa: E402
from sim.sound import Buzzer  # noqa: E402
from sim.teleop import drive, screen_to_robot  # noqa: E402
from sim.traffic import kmh  # noqa: E402
from sim.weather_view import WeatherView  # noqa: E402
from sim.world import Vehicle, line_strips, ray_box, work_strip  # noqa: E402

FONTS = ("C:/Windows/Fonts/malgun.ttf", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
         "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
MAIN, ROBOT_CAM, SHADOW = BitMask32.bit(0), BitMask32.bit(1), BitMask32.bit(2)
SKY = (0.80, 0.86, 0.92, 1)
GREEN, GRAY, RED = (0.1, 0.72, 0.3, 1), (0.5, 0.5, 0.5, 1), (0.85, 0.1, 0.1, 1)
ORANGE = (1.0, 0.5, 0.0, 1)
MOVE_NAMES = {"to_line": "라인 쪽", "away": "멀어짐", "along": "라인 따라", "still": "멈춤"}
ZONE_COLORS = {"observe": (0.16, 0.42, 0.92), "approach": (0.98, 0.78, 0.10), "block": (0.88, 0.12, 0.12)}
LABEL_Z, LABEL_SCALE = 0.33, 0.019      # 이름표의 높이(작업자 머리 위)와 글자 크기 (m)
CONE_LABEL_Z = 0.15     # 라바콘 이름표의 높이
MARKS = {"seen": GREEN, "hidden": ORANGE, "out": GRAY}
VIEWS = {   # 이름: (보는 방향, 내려보는 각도, 거리, 로봇을 따라가는가)
    "전체": (90, 44, 3.9, False),
    "위": (90, 89.5, 3.6, False),
    "로봇 뒤": (0, 28, 0.95, True),
}
MIN_TILT, MAX_TILT, MIN_DIST, MAX_DIST = 6, 89.5, 0.35, 6.0
DRAG_MARGIN = 0.2       # 작업자를 트랙 밖으로 끌 수 있는 거리
SIDE, BOTTOM = 0.25, 0.225     # 오른쪽 칸(로봇 카메라·값)과 아래 칸(버튼)이 창에서 차지하는 비율
WINDOW_RATIO = 1280 / 760
PANEL = (0.93, 0.94, 0.95, 1)
BUTTON, BUTTON_OFF = (0.13, 0.32, 0.72, 0.92), (0.50, 0.53, 0.58, 0.92)
HELMETS = ((1.0, 0.86, 0.10, 1), (0.95, 0.95, 0.95, 1), (0.15, 0.40, 0.85, 1), (0.85, 0.12, 0.12, 1),
           (0.15, 0.60, 0.30, 1), (0.50, 0.25, 0.65, 1), (0.25, 0.25, 0.28, 1))
PAPER = (0.95, 0.95, 0.94, 1)       # 작업자 모형의 종이
PAPER_SIDE = (0.84, 0.84, 0.83, 1)  # 상자의 모서리가 보이게 조금 어둡게
PHOTOS = Path(__file__).resolve().parent / "workers"
TURN_STEP = math.radians(5)     # 로봇을 잡고 휠 한 칸에 도는 각도
FLAT_TILT = 65          # 이보다 위에서 내려다보면 사진을 눕혀서 보여준다
STRIDE, SWING = 0.8, 26     # 두 걸음에 가는 거리(키의 배수), 다리를 흔드는 각도


def led_name(rgb):
    """LED 색의 이름."""
    names = {(0, 0, 0): "꺼짐", (1, 0, 0): "빨강", (0, 1, 0): "초록", (0, 0, 1): "파랑", (1, 1, 0): "노랑",
             (1, 0, 1): "보라", (0, 1, 1): "청록", (1, 1, 1): "하양"}
    top = max(rgb)
    return names[tuple(int(top > 0 and v > top / 2) for v in rgb)]


def closest_on_ray(origin, ray, point):
    """단위 벡터 ray 위에서 point와 가장 가까운 곳까지의 (진행 거리, 떨어진 거리)."""
    d = [p - o for p, o in zip(point, origin)]
    along = sum(a * b for a, b in zip(d, ray))
    return along, math.sqrt(max(0.0, sum(a * a for a in d) - along * along))


class View3D:
    def __init__(self, sim, offscreen=False):
        self.sim, self.cfg = sim, sim.cfg
        self.v = self.cfg["SIM"]["VIEW_3D"]
        if sys.platform == "win32":
            import ctypes
            ctypes.windll.imm32.ImmDisableIME(0)    # 한글 입력 상태에서도 Q, E가 눌리게
        props = WindowProperties()
        props.setTitle("도로공사 안전 로봇 시뮬레이터 (3D)")
        self.base = ShowBase(windowType="none")
        self.base.makeDefaultPipe()
        pipe = self.base.pipe
        screen = (pipe.getDisplayWidth() or 1600, pipe.getDisplayHeight() or 950)
        width = self.v["WINDOW_SCALE"] * min(screen[0], screen[1] * WINDOW_RATIO)
        props.setSize(round(width), round(width / WINDOW_RATIO))
        self.base.openDefaultWindow(props=props, type="offscreen" if offscreen else "onscreen")
        self.base.setBackgroundColor(*PANEL)
        self.main = self.base.camNode.getDisplayRegion(0)
        self.main.setClearColorActive(True)
        self.main.setClearColor(SKY)
        self.main.setClearDepthActive(True)
        self.size, self.dirty = None, True
        self.base.disableMouse()
        self.render = self.base.render
        self.render.setAntialias(AntialiasAttrib.MAuto)
        self.font = next((self.base.loader.loadFont(str(Filename.fromOsSpecific(f)))
                          for f in FONTS if Path(f).exists()), None)
        if self.font and self.font.getPixelsPerUnit() != 64:     # 화면을 다시 만들면 이미 설정된 글꼴이 온다
            self.font.setPixelsPerUnit(64)
        if not self.font:
            print("한글 글꼴이 없어 화면의 한글이 보이지 않습니다. 우분투: sudo apt install fonts-nanum")

        self.running, self.drag, self.orbit, self.quarter = True, None, None, 1
        self.aim = None         # 전방 카메라 화면을 끄는 중이면 마우스가 있던 곳
        self.show_sensors = True
        self._lights()
        self._track()
        self.robot = self._robot()
        self.photos = yaml.safe_load((PHOTOS / "photos.yaml").read_text(encoding="utf-8")) if self.v["WORKER_PHOTOS"] else []
        self.bodies, self.workers = [], []      # World의 작업자와 화면의 모형. 순서가 같다
        self._sync_workers()
        v = self.cfg["SIM"]["VEHICLE"]
        self.car_size = v["LENGTH"], v["WIDTH"], v["HEIGHT"]
        self.cars = []      # [(모형, 속도 글자)]. 필요한 만큼 만들어 다시 쓴다
        self.cone_nodes = []    # 라바콘의 모형. 필요한 만큼 만들어 다시 쓴다
        self.flat = None
        self._sensors()
        # 1모드의 follow_goal: 따라가는 작업자(굵은 고리)와 목표 위치(로봇 크기의 네모)
        self.target_mark = self._overlay(shapes.ring(0.075, 0.09), self.render, (0.10, 0.35, 0.95, 0.9), 0.008)
        self.goal_mark = self._overlay(shapes.box(self.cfg["ROBOT_LENGTH"], self.cfg["ROBOT_WIDTH"], 0.0004), self.render,
                                       (0.10, 0.35, 0.95, 0.35), 0.008)
        self.show_tracks, self.track_nodes, self.cone_marks = True, [], []      # worker_tracker가 추적한 작업자와 라바콘
        self._leds()
        self.buzzer = Buzzer(sim.board is not None and not offscreen and self.cfg["SIM"]["PARTS"]["BUZZER_SOUND"])
        self._robot_cameras()
        self.looked_at, self.old_look, self.weather_look = sim.weather.name, None, None
        self.weather = WeatherView(self, {"main": self.base.cam, **{n: r.getCamera() for n, r in self.pips.items()}}, MAIN, SHADOW, ROBOT_CAM)
        self._hud()
        self._bind()
        self.set_view("전체")
        # 첫 차량이 나올 때 사진을 읽느라 화면과 카메라 영상이 1초 넘게 멈추지 않게 미리 만들어 둔다
        self.cars.append(self._car())
        self.render.prepareScene(self.base.win.getGsg())

    # ---------- 장면 ----------
    def _paint(self, node, parent, color, pos=(0, 0, 0)):
        node.reparentTo(parent)
        node.setColor(*color)
        node.setPos(*pos)
        return node

    def _lights(self):
        self.base.cam.node().setCameraMask(MAIN)
        self.base.camLens.setNearFar(0.02, 30)
        ambient = AmbientLight("ambient")
        ambient.setColor((0.46, 0.47, 0.50, 1))
        self.render.setLight(self.render.attachNewNode(ambient))
        sun = DirectionalLight("sun")
        sun.setColor((0.60, 0.58, 0.54, 1))
        sun.setShadowCaster(True, 2048, 2048)
        length = self.cfg["TRACK_LENGTH"]
        sun.getLens().setFilmSize(length + 0.8, length + 0.8)
        sun.getLens().setNearFar(0.5, 6)
        sun.setCameraMask(SHADOW)
        path = self.render.attachNewNode(sun)
        path.setPos(length / 2 - 0.7, -1.6, 2.6)
        path.lookAt(length / 2, 0, 0)
        self.render.setLight(path)
        self.render.setShaderAuto()

    def _track(self):
        c = self.cfg
        length, board_l, board_w = c["TRACK_LENGTH"], c["BOARD_LENGTH"], c["BOARD_WIDTH"]
        thick, seam = self.v["BOARD_THICKNESS"], 0.0006
        root = self.render.attachNewNode("track")
        self._paint(shapes.box(8, 8, 0.02), root, (0.62, 0.66, 0.70, 1), (length / 2, 0, -thick - 0.01))
        strips = line_strips(c)
        self.boards, self.lines = [], []
        for x in [(i + 0.5) * board_l for i in range(round(length / board_l))]:
            for y in (-board_w / 2, board_w / 2):
                board = self._paint(shapes.box(board_l - seam, board_w - seam, thick), root,
                                    (0.97, 0.97, 0.97, 1), (x, y, -thick / 2))
                board.hide(SHADOW)
                self.boards.append(board)
            for y1, y2 in strips:       # 라인도 판마다 따로 붙어 있다
                line = self._paint(shapes.box(board_l - seam, y2 - y1, 0.0004), root, (1, 1, 1, 1),
                                   (x, (y1 + y2) / 2, 0.0002))
                line.hide(SHADOW)
                self.lines.append(line)
        self.set_line_color(c["SIM"]["LINE_COLOR"])
        x1, x2 = c["WORK_ZONE_X"]
        low, high = work_strip(c)
        self.work_area = self._paint(shapes.box(x2 - x1, high - low, 0.0004), root, (0.97, 0.95, 0.80, 1),
                                     ((x1 + x2) / 2, (low + high) / 2, 0.0002))
        self.work_area.hide(ROBOT_CAM | SHADOW)
        label_y = {1: 0.48, 2: -0.55}
        work = c["WORK_LANE"]
        for text, x, y in ((f"{3 - work}차로   차량 진행 →", 0.06, label_y[3 - work]), (f"{work}차로", 0.06, label_y[work]),
                           ("로봇 작업 구간", x1 + 0.03, label_y[work])):
            t = TextNode("label")
            t.setText(text)
            if self.font:
                t.setFont(self.font)
            label = root.attachNewNode(t)
            label.setScale(0.055)
            label.setPosHpr(x, y, 0.003, 0, -90, 0)
            label.setColor(0.45, 0.48, 0.52, 1)
            label.setLightOff()
            label.setShaderOff()
            label.hide(ROBOT_CAM | SHADOW)      # 실제 트랙에는 없는 글자

    def set_line_color(self, name):
        self.line_color = name
        for line in self.lines:
            line.setColor(*self.cfg["SIM"]["LINE_COLORS"][name], 1)

    def next_line_color(self):
        names = list(self.cfg["SIM"]["LINE_COLORS"])
        self.set_line_color(names[(names.index(self.line_color) + 1) % len(names)])

    def _robot(self):
        robot = robot_model.build(self.cfg, self.render)
        robot.hide(ROBOT_CAM)                   # 자기 카메라에는 보이지 않게
        return robot

    def _worker(self, h, index):
        """키가 h인 작업자: 안전모, 안전조끼, 작업 바지."""
        w = self._worker_node(h)
        skin, vest = (0.93, 0.74, 0.60, 1), (1.0, 0.45, 0.05, 1)
        pants, boots, band = (0.16, 0.20, 0.32, 1), (0.10, 0.09, 0.08, 1), (0.92, 0.96, 0.55, 1)
        limbs = w.getPythonTag("limbs")
        for sy in (1, -1):
            y = sy * h * 0.055
            leg = w.attachNewNode("leg")            # 엉덩이를 축으로 흔든다
            leg.setPos(0, y, h * 0.48)
            self._paint(shapes.box(h * 0.13, h * 0.075, h * 0.04), leg, boots, (h * 0.02, 0, -h * 0.46))
            self._paint(shapes.lathe([(h * .036, 0), (h * .048, h * .44)]), leg, pants, (0, 0, -h * 0.44))
            shoulder = w.attachNewNode("arm")       # 어깨를 축으로 흔든다
            shoulder.setPos(0, 0, h * 0.77)
            limbs += [(leg, sy), (shoulder, -sy)]
            arm = self._paint(shapes.lathe([(0, 0), (h * .025, h * .01), (h * .032, h * .30), (0, h * .32)]),
                              shoulder, vest, (0, sy * h * 0.128, -h * 0.30))
            arm.setP(sy * 5)
            self._paint(shapes.ball(h * 0.028), shoulder, skin, (0, sy * h * 0.130, -h * 0.305))
        torso = self._paint(shapes.lathe([(0, 0), (h * .080, 0), (h * .098, h * .28), (h * .065, h * .34), (0, h * .35)]),
                            w, vest, (0, 0, h * 0.47))
        torso.setSx(0.75)
        for z in (0.56, 0.66):
            radius = h * (0.080 + 0.018 * (z - 0.47) / 0.28)
            belt = self._paint(shapes.lathe([(radius + h * .003, 0), (radius + h * .006, h * .028)]),
                               w, band, (0, 0, h * z))
            belt.setSx(0.77)
        self._paint(shapes.cylinder(h * 0.032, h * 0.05), w, skin, (0, 0, h * 0.825))
        self._paint(shapes.ball(h * 0.062), w, skin, (0, 0, h * 0.895))
        helmet = HELMETS[index % len(HELMETS)]
        self._paint(shapes.ball(h * 0.074, start=0), w, helmet, (0, 0, h * 0.926))
        self._paint(shapes.cylinder(h * 0.088, h * 0.008), w, helmet, (h * 0.012, 0, h * 0.924))
        return w

    def _sync_workers(self):
        """늘거나 줄어든 작업자에 맞춰 모형을 만들고 지운다."""
        now = self.sim.world.workers
        if len(now) == len(self.bodies) and all(a is b for a, b in zip(now, self.bodies)):
            return
        old = {id(o): node for o, node in zip(self.bodies, self.workers)}
        self.workers = [old.pop(id(o)) if id(o) in old else self._new_worker(o.look) for o in now]
        for node in old.values():
            node.removeNode()
        self.bodies, self.flat = list(now), None        # flat: 새 사진도 보는 쪽을 향하게

    def _new_worker(self, look):
        if self.photos:
            return self._photo_worker(self.photos[look % len(self.photos)])
        heights = self.v["WORKER_REAL_HEIGHTS"]
        return self._worker(heights[look % len(heights)] / self.cfg["SCALE"], look)

    def _worker_node(self, h):
        w = self.render.attachNewNode("worker")
        w.setPythonTag("mark", self._overlay(shapes.ring(h * 0.17, h * 0.21), w, GREEN, 0.004))
        w.setPythonTag("height", h)
        w.setPythonTag("limbs", [])             # (축, 흔드는 방향)
        w.setPythonTag("gait", [0.0, 0.0])      # 지난번에 그릴 때까지 걸은 거리, 흔드는 크기(0~1)
        w.setPythonTag("cards", None)
        return w

    def _photo_worker(self, p):
        """시연에서 쓰는 것처럼 앞뒷면에 사진을 붙인 종이 상자. 사람의 가운데가 상자의 가운데고 작업자의 위치다."""
        w = self._worker_node(p["height"])
        texture = self.base.loader.loadTexture(Filename.fromOsSpecific(str(PHOTOS / p["file"])))
        texture.setMinfilter(SamplerState.FT_linear_mipmap_linear)
        texture.setAnisotropicDegree(4)
        texture.setWrapU(SamplerState.WM_clamp)
        texture.setWrapV(SamplerState.WM_clamp)
        left = -p["width"] * (p["person"][0] + p["person"][2]) / 2
        maker = CardMaker("photo")
        maker.setFrame(left, left + p["width"], 0, p["height"])
        size = self.cfg["SIM"]["WORKER_BOX"]

        def card(parent, stage=TextureStage.getDefault()):
            node = parent.attachNewNode(maker.generate())
            node.setTexture(stage, texture)
            node.setTransparency(TransparencyAttrib.MDual)
            node.setLightOff()
            node.setShaderOff()
            return node

        stand = w.attachNewNode("stand")        # 상자와 앞뒤 사진: 도로 방향에서 정면으로 보이게 서 있다
        box, d, half = stand.attachNewNode("box"), 0.0003, size["HEIGHT"] / 2
        self._paint(shapes.box(size["DEPTH"], size["WIDTH"] - d, 2 * half - d), box, PAPER, (0, 0, half - d / 2))      # 앞뒷면
        self._paint(shapes.box(size["DEPTH"] - d, size["WIDTH"], 2 * half), box, PAPER_SIDE, (0, 0, half))      # 옆면과 윗면
        box.setLightOff()                       # 사진처럼 조명과 관계없는 색. 그늘지면 흰 종이로 보이지 않는다
        box.setShaderOff()
        blank = TextureStage("blank")           # 사진 종이의 안쪽 면: 모양은 같고 색은 흰 종이
        blank.setColor(PAPER)
        blank.setCombineRgb(TextureStage.CMModulate, TextureStage.CSConstant, TextureStage.COSrcColor,      # 어두운 날씨에는 함께 어두워진다
                            TextureStage.CSPrimaryColor, TextureStage.COSrcColor)
        blank.setCombineAlpha(TextureStage.CMReplace, TextureStage.CSTexture, TextureStage.COSrcAlpha)
        cards = []
        for side in (-1, 1):                    # 뒷면에는 좌우가 뒤집힌 같은 사진
            for photo in (True, False):
                node = card(stand) if photo else card(stand, blank)
                node.setPosHpr(side * (size["DEPTH"] / 2 + 0.0005), 0, 0, -90, 0, 0)
                if photo == (side > 0):
                    node.setAttrib(CullFaceAttrib.makeReverse())
                node.hide(SHADOW)
                if photo:
                    cards.append(node)
        lying = card(w)                         # 위에서 내려다볼 때 상자 대신 보여 주는 눕힌 사진 (사용자 화면만)
        lying.setTwoSided(True)
        lying.setBillboardPointEye()
        lying.setZ(0.012)                       # 바닥의 센서 표시보다 위로
        lying.hide(MAIN | ROBOT_CAM | SHADOW)
        shade = card(w)                         # 그림자용: 투명한 곳은 그림자가 없다
        shade.setTwoSided(True)
        shade.setH(-90)
        shade.hide(MAIN | ROBOT_CAM)
        shade.setTransparency(TransparencyAttrib.MBinary)
        shade.clearShader()
        w.setPythonTag("cards", cards)
        w.setPythonTag("box", box)
        w.setPythonTag("views", (stand, lying))
        return w

    def _face_viewer(self):
        """위에서 내려다볼 때는 사진이 선으로 보이지 않게 눕힌다."""
        flat = self.tilt > FLAT_TILT
        if flat != self.flat:
            self.flat = flat
            for node in self.workers:
                if node.getPythonTag("cards"):
                    stand, lying = node.getPythonTag("views")
                    (stand if flat else lying).hide(MAIN)
                    (lying if flat else stand).show(MAIN)

    def _pose(self, o, node):
        """걸은 거리에 맞춰 팔다리를 흔든다. 멈추면 서서히 바로 선다."""
        node.setPosHpr(o.x, o.y, 0, 0 if node.getPythonTag("cards") else math.degrees(o.heading), 0, 0)
        h, gait = node.getPythonTag("height"), node.getPythonTag("gait")
        target = 1.0 if o.walked > gait[0] else 0.0
        gait[0] = o.walked
        gait[1] += (target - gait[1]) * 0.25
        angle = SWING * gait[1] * math.sin(math.tau * o.walked / (STRIDE * h))
        for limb, sign in node.getPythonTag("limbs"):
            limb.setR(sign * angle)

    # ---------- 센서 표시 ----------
    def _overlay(self, node, parent, color, z):
        """바닥에 겹쳐 그리는 표시. 로봇 카메라와 그림자에는 나타나지 않는다."""
        self._paint(node, parent, color, (0, 0, z))
        node.setTransparency(TransparencyAttrib.MAlpha)
        node.setLightOff()
        node.setShaderOff()
        node.setDepthWrite(False)
        node.hide(ROBOT_CAM | SHADOW)
        return node

    def _sensors(self):
        c, s = self.cfg, self.cfg["SIM"]
        self.sensor_root = self.robot.attachNewNode("sensors")
        cam_x, _, half = self.sim.world.cameras["rear"]
        fan = self._fan(shapes.sector(half, c["TRACK_LENGTH"]), 0.0045)
        fan.setX(cam_x)
        fan.setH(180 + self.cfg.get("REAR_CAM_YAW_DEG", 0))
        self.front_fan = self.aimed = None      # 전방 카메라에 보이는 바닥. 카메라를 돌릴 때마다 다시 그린다
        half = math.radians(s["ULTRASONIC_BEAM_DEG"]) / 2
        self.beams, self.beam_texts = {}, {}
        for name, x, y, h in (("front", c["FRONT_US_X"], 0, 0), ("right", c["RIGHT_US_X"], c["RIGHT_US_Y"], -90)):
            beam = self._overlay(shapes.sector(half), self.sensor_root, GRAY, 0.006)
            beam.setPos(x, y, 0.006)
            beam.setH(h)
            self.beams[name] = beam
            text = self.beam_texts[name] = self._label(self.sensor_root)
            text.setPos(x + (0.13 if name == "front" else 0), y - (0.13 if name == "right" else 0), 0.05)
            text.node().setTextColor(1, 1, 1, 1)
            text.node().setCardColor(0.12, 0.12, 0.15, 0.85)
            text.setBin("fixed", 60)     # 사람 이름표보다도 위에
            text.setScale(LABEL_SCALE * 2)
            self._as_mark(text)

    def _fan(self, node, z):
        fan = self._overlay(node, self.sensor_root, (0.25, 0.50, 0.95, 0.20), z)
        for edge in self._track_edges():
            fan.setClipPlane(edge)
        return fan

    def _aim_camera(self):
        """돌아간 각도에 맞춰 전방 카메라의 모형, 영상, 바닥의 화각 표시를 바꾼다."""
        w = self.sim.world
        if self.aimed != (w.pan, w.tilt):
            self.aimed = w.pan, w.tilt
            x, y, z, pan, tilt = w.camera_pose("front")
            pan, tilt = math.degrees(pan), math.degrees(tilt)
            self.pips["front"].getCamera().setPosHpr(x, y, z, pan - 90, tilt, -self.cfg.get("FRONT_CAM_ROLL_DEG", 0))
            self.robot.getPythonTag("camera-head").setHpr(pan - math.degrees(w.home_pan), 0, math.degrees(w.home_tilt) - tilt)
            if self.front_fan:
                self.front_fan.removeNode()
            corners = w.camera_footprint(2 * self.cfg["TRACK_LENGTH"])
            self.front_fan = self._fan(shapes.polygon(corners), 0.0040) if corners else None
        side = f"좌우 {round(math.degrees(w.pan)):+d}°  위아래 {round(math.degrees(w.tilt)):+d}°"
        # 영상을 읽는 프로그램(detector나 실행한 코드)은 카메라가 돈 것을 모른다
        wrong = w.camera_turned and self.sim.board and self.sim.board.want_frame("front")
        self.aim_text.setText(side + ("\n거리 계산과 각도 다름" if wrong else "  C: 처음으로" if w.camera_turned
                                      else "  A/D/W/S, 드래그: 회전"))
        self.aim_text.setFg((1, 0.45, 0.35, 1) if wrong else (1, 1, 1, 1))

    def turn_camera(self, pan, tilt):
        """지금 목표에서 pan, tilt(도)만큼 더 돌린다."""
        w = self.sim.world
        w.turn_camera(w.goal[0] + math.radians(pan), w.goal[1] + math.radians(tilt))

    def _on_front_pip(self):
        """마우스가 전방 카메라 화면 위에 있으면 그 안에서의 위치(0~1)."""
        m = self.base.mouseWatcherNode
        return self.pip_spot(m.getMouseX(), m.getMouseY()) if m and m.hasMouse() else None

    def pip_spot(self, mx, my):
        left, right, bottom, top = self.pips["front"].getDimensions()
        return ((mx + 1) / 2 - left) / (right - left), ((my + 1) / 2 - bottom) / (top - bottom)

    def drag_camera(self, spot):
        """전방 카메라 화면을 끈 쪽으로 카메라가 돈다. 화면 폭만큼 끌면 화각만큼 돈다."""
        wide = self.cfg["FRONT_FOV_DEG"]
        self.turn_camera((self.aim[0] - spot[0]) * wide, (spot[1] - self.aim[1]) * wide * 3 / 4)
        self.aim = spot

    def _leds(self):
        self.leds = self.robot.getPythonTag("leds")
        self.led_shown = [(0, 0, 0)] * len(self.leds)
        # 위에서도 보이게 로봇 뒤 바닥에 비친 빛을 그린다
        self.glow = self._overlay(shapes.sector(math.radians(35), 0.22), self.robot, GRAY, 0.007)
        self.glow.setX(-self.cfg["ROBOT_LENGTH"] / 2)
        self.glow.setH(180)
        self.glow.hide()

    def _show_leds(self, colors):
        if colors == self.led_shown:
            return
        self.led_shown = list(colors)
        for node, rgb in zip(self.leds, colors):
            if any(rgb):
                node.setColor(*(v / 255 for v in rgb), 1)
                node.setLightOff()
                node.setShaderOff()
            else:
                node.setColor(*robot_model.LED_OFF)
                node.clearLight()
                node.clearShader()
        mean = [sum(c[i] for c in colors) / len(colors) / 255 for i in range(3)]
        if max(mean) > 0.02:
            self.glow.setColor(*(v / max(mean) for v in mean), 0.25 + 0.4 * max(mean))
            self.glow.show()
        else:
            self.glow.hide()

    def _track_edges(self):
        """화각 표시를 트랙 안에서 자르는 평면들."""
        length, half = self.cfg["TRACK_LENGTH"], self.cfg["TRACK_WIDTH"] / 2
        for normal, point in ((Vec3(1, 0, 0), Point3(0, 0, 0)), (Vec3(-1, 0, 0), Point3(length, 0, 0)),
                              (Vec3(0, 1, 0), Point3(0, -half, 0)), (Vec3(0, -1, 0), Point3(0, half, 0))):
            yield self.render.attachNewNode(PlaneNode("edge", Plane(normal, point)))

    def _robot_cameras(self):
        """로봇 카메라 시점의 작은 화면 2개 (보기 전용)."""
        self.pips, self.pip_rects, self.pip_back = {}, {}, self.base.win.makeDisplayRegion()
        self.pip_back.setSort(4)        # 후방 영상 위쪽의 검은 부분
        self.pip_back.setClearColorActive(True)
        self.pip_back.setClearColor((0, 0, 0, 1))
        for name, (cam_x, sign, half) in self.sim.world.cameras.items():
            lens = PerspectiveLens()
            tall = 3 / 4 * self._shown(name)        # 영상의 높이 / 폭
            lens.setAspectRatio(1 / tall)
            lens.setFov(math.degrees(half) * 2, math.degrees(2 * math.atan(math.tan(half) * tall)))
            lens.setNearFar(0.01, 20)
            cam = Camera(name, lens)
            cam.setCameraMask(ROBOT_CAM)
            path = self.robot.attachNewNode(cam)
            path.setPos(cam_x, 0, self.cfg[name.upper() + "_CAM_Z"])
            path.setHpr((-90 if sign > 0 else 90) + self.cfg.get(name.upper() + "_CAM_YAW_DEG", 0), self.cfg[name.upper() + "_CAM_PITCH_DEG"],
                        -self.cfg.get(name.upper() + "_CAM_ROLL_DEG", 0))   # Panda 카메라는 +y를 본다
            region = self.base.win.makeDisplayRegion()
            region.setSort(5)
            region.setClearDepthActive(True)
            region.setClearColorActive(True)
            region.setClearColor(SKY)
            region.setCamera(path)
            self.pips[name] = region
        self.shots, self.shot_regions = {}, []
        if self.sim.board:
            for name, region in self.pips.items():
                self.shots[name] = self._shot(name, region.getCamera())

    def _shown(self, name):
        """영상 높이에서 검은 부분을 뺀 비율. 후방은 위쪽이 검다 (실물과 같게)."""
        c = self.cfg["CAMERA"]
        return 1 - blank_rows(c, name) / c["HEIGHT"]

    def _shot(self, name, camera):
        """로봇 코드가 읽어 갈 영상을 그리는 곳: (버퍼, 그림)."""
        c, props = self.cfg["CAMERA"], FrameBufferProperties()
        props.setRgbaBits(8, 8, 8, 0)
        props.setDepthBits(24)
        props.setMultisamples(4)
        buf = self.base.graphicsEngine.makeOutput(
            self.base.pipe, name, -10, props, WindowProperties.size(c["WIDTH"], c["HEIGHT"]),
            GraphicsPipe.BFRefuseWindow, self.base.win.getGsg(), self.base.win)
        tex = Texture(name)
        buf.addRenderTexture(tex, GraphicsOutput.RTMCopyRam)
        buf.setClearColor((0, 0, 0, 1))
        region = buf.makeDisplayRegion(0, 1, 0, self._shown(camera.node().getName()))
        region.setCamera(camera)
        region.setClearColorActive(True)
        region.setClearColor(SKY)
        region.setClearDepthActive(True)
        self.shot_regions.append(region)
        buf.setActive(False)
        return buf, tex

    def _take_shots(self):
        """방금 그린 영상을 넘긴다. 아무도 안 쓰는 카메라는 그리지 않는다."""
        for name, (buf, tex) in self.shots.items():
            if buf.isActive() and tex.hasRamImage():
                h, w = tex.getYSize(), tex.getXSize()
                self.sim.board.put_frame(name, np.frombuffer(tex.getRamImageAs("BGR"), np.uint8).reshape(h, w, 3)[::-1])
            buf.setActive(self.sim.board.want_frame(name))

    def _show_boxes(self):
        """YOLO가 찾은 박스를 작은 화면 위에 그린다."""
        c, now = self.cfg["CAMERA"], time.monotonic()
        for name, title in self.pip_titles.items():
            t, objects = self.sim.boxes.get(name, (None, []))
            if t is None or (t, self.size) == self.drawn.get(name):
                if t is not None and now - t > 1 and self.box_nodes.get(name):
                    self.box_nodes.pop(name).removeNode()
                    self.pip_text[name].setText(f"{title}  YOLO 끊김")
                continue
            self.drawn[name] = t, self.size
            if self.box_nodes.get(name):
                self.box_nodes[name].removeNode()
            left, right, bottom, top = self.pip_rects[name]
            lines = LineSegs(name)
            lines.setThickness(2)
            for o in objects:
                lines.setColor(*{"person": GREEN, "cone": ORANGE}.get(o["cls"], RED))
                x1, y1, x2, y2 = o["bbox"]
                for i, (u, v) in enumerate(((x1, y1), (x2, y1), (x2, y2), (x1, y2), (x1, y1))):
                    p = (2 * (left + (right - left) * u / c["WIDTH"]) - 1, 0, 2 * (top - (top - bottom) * v / c["HEIGHT"]) - 1)
                    lines.drawTo(*p) if i else lines.moveTo(*p)
            self.box_nodes[name] = self.base.render2d.attachNewNode(lines.create())
            people = sum(o["cls"] == "person" for o in objects)
            cones = sum(o["cls"] == "cone" for o in objects)
            cars = len(objects) - people - cones
            short = title.rsplit(" ", 1)[0]     # 화각까지 쓰면 창을 넘칠 수 있다
            self.pip_text[name].setText(f"{short}  YOLO {people}명" + (f" 차량 {cars}" if cars else "")
                                        + (f" 라바콘 {cones} ({max(o['conf'] for o in objects if o['cls'] == 'cone'):.2f})" if cones else ""))

    # ---------- 글자와 버튼 ----------
    def _text(self, parent, x, y, scale=0.042, align=TextNode.ALeft, color=(0.1, 0.1, 0.12, 1)):
        kw = {"font": self.font} if self.font else {}
        return OnscreenText("", parent=parent, pos=(x, y), scale=scale, align=align, fg=color, mayChange=True, **kw)

    def _hud(self):
        b = self.base
        self.info = [self._text(b.aspect2d, 0, 0) for _ in range(7)]
        self.pip_text, self.pip_titles, self.box_nodes, self.drawn = {}, {}, {}, {}
        for name, title in (("front", "전방 카메라"), ("rear", "후방 카메라")):
            fov = self.cfg[name.upper() + "_FOV_DEG"]
            t = self._text(b.aspect2d, 0, 0)
            self.pip_titles[name] = f"{title} {fov}°"
            t.setText(self.pip_titles[name])
            self.pip_text[name] = t
        self.aim_text = self._text(b.aspect2d, 0, 0, color=(1, 1, 1, 1))
        self.aim_text.textNode.setCardColor(0, 0, 0, 0.55)
        self.aim_text.textNode.setCardAsMargin(0.2, 0.2, 0.1, 0.1)
        self.buttons = []
        names = [(n, self.set_view, [n]) for n in VIEWS] + [("센서 표시", self.toggle_sensors, []), ("추적 표시", self.toggle_tracks, []),
                                                               ("작업자 교차", self.cross_crowd, []), ("작업자 -", self.change_crowd, [-1]), ("작업자 +", self.change_crowd, [1]),
                                                               ("작업자 움직임", self.toggle_crowd, [])]
        traffic = self.sim.traffic
        cars = [("차량 출발", traffic.add, []), ("차량 연속", traffic.toggle_auto, []), ("차량 멈춤", traffic.toggle_moving, []),
                ("차속 -", traffic.change_speed, [-1]), ("차속 +", traffic.change_speed, [1]), ("차속 무작위", traffic.random_speed, [])]
        kw = {"text_font": self.font} if self.font else {}
        cones = [("라바콘 -", self.sim.cones.remove, []), ("라바콘 +", self.sim.cones.add, [])]
        reset, home = [("초기화", self.reset_scene, [])], [("로봇 위치 초기화", self.home_robot, [])]
        yolo = [("YOLO 모델", self.next_yolo, [])]     # 글자는 _show_yolo가 바꾼다
        weather = [(n, self.set_weather, [n]) for n in self.sim.weather.names]
        # 위에서부터 기상환경, 시점과 작업자, 차량(차속 글자)·라바콘(개수 글자)·초기화. 로봇 위치 초기화는 초기화의 위, YOLO 모델은 기상환경의 옆
        for row, x, z in ((names, 0.035, 0.245), (cars, 0.035, 0.135), (cones, 2.10, 0.135), (reset, 2.86, 0.135), (weather, 0.035, 0.355), (home, 2.86, 0.245), (yolo, 2.06, 0.355)):
            for name, call, args in row:
                half = max(0.10, 0.02 + 0.0225 * len(name))     # 글자가 길면 버튼도 넓게
                self.buttons.append(DirectButton(
                    parent=b.a2dBottomLeft, text=name, command=call, extraArgs=args, text_scale=0.045,
                    pos=(x + half, 0, z), frameSize=(-half, half, -0.035, 0.055), relief=DGG.FLAT,
                    frameColor=BUTTON, text_fg=(1, 1, 1, 1), **kw))
                x += 2 * half + 0.02
            if row is cars:
                self.speed_text = self._text(b.a2dBottomLeft, x + 0.01, z, 0.045)
            if row is cones:
                self.cone_text = self._text(b.a2dBottomLeft, x + 0.01, z, 0.045)
        self.button = {n[0]: b for n, b in zip(names + cars + cones + reset + weather + home, self.buttons)}
        self.yolo_button = self.buttons[-1]
        self._show_yolo()
        if not self.sim.can_home:
            self.button["로봇 위치 초기화"]["frameColor"] = BUTTON_OFF
        self.track_button = self.button["추적 표시"]
        self.track_info = [self._text(b.a2dTopLeft, 0.04, -0.075, 0.05), self._text(b.a2dTopLeft, 0.04, -0.13, 0.036)]
        self.track_info[1].setText("마름모·이름표 = 추적 결과 (번호, 카메라 렌즈 아래에서 앞 x·왼쪽 y, 라인까지 거리, 움직임별 가능성, 1초 뒤 라인 근처 진입)\n"
                                   "파랑 관찰 · 노랑 접근 · 빨강 차단 · 흐림 예측 · 주황 라바콘   |   발밑 고리 = 정답   초록 보임 · 주황 가려짐 · 회색 화각 밖")
        self._show_crowd()
        self._show_weather()
        self.help_text = self._text(b.a2dBottomLeft, 0.04, 0.035, 0.038)
        self.help_text.setText(
            ("R: 로봇 제자리" if self.sim.direct else "로봇이 스스로 이동" if self.sim.auto else "방향키 이동 · Q/E 회전") + " · H: 초기화 · G: 날씨 · 스페이스: 움직임 · +/-: 인원 · V/N/B: 차량 추가/연속/멈춤 · [ ]/M: 차속/무작위 · O/P: 라바콘 +/- · L: 라인 색 · T: 추적 · Y: YOLO 모델 · 왼쪽 드래그: 옮기기 · 오른쪽: 시점 · 휠: 확대"
            + (" · 0~3: 경고 시험" if self.sim.risk_test else ""))
        self.help_text.setScale(min(0.038, (2 * WINDOW_RATIO - 0.08) / self.help_text.textNode.getWidth()))      # 길어도 창 안에

    def _mark_dirty(self):
        self.dirty = True

    def _layout(self):
        """창 크기에 맞춰 큰 화면, 로봇 카메라 화면, 글자의 위치를 정한다."""
        size = (self.base.win.getXSize(), self.base.win.getYSize())
        if (size == self.size and not self.dirty) or 0 in size:
            return
        ratio = size[0] / size[1]
        if size != self.size:
            self.size = size
            self.base.adjustWindowAspectRatio(ratio)
        self.main.setDimensions(0, 1 - SIDE, BOTTOM, 1)
        self.base.camLens.setAspectRatio(ratio * (1 - SIDE) / (1 - BOTTOM))
        margin = 0.012
        w = SIDE - 2 * margin
        h = min(w * ratio * 3 / 4, 0.31)
        w = h * 4 / 3 / ratio
        left = 1 - SIDE + margin
        scale = min(0.042, w * 2 * ratio * 0.052)
        x, y = (2 * left - 1) * ratio, 1 - 0.05

        def put(text, at):
            text.setPos(x, at)
            text.setScale(scale)
        for name in ("front", "rear"):
            put(self.pip_text[name], y)
            top = (y - 0.02 + 1) / 2
            self.pip_rects[name] = left, left + w, top - h, top
            self.pips[name].setDimensions(left, left + w, top - h, top - h + h * self._shown(name))
            if name == "rear":
                self.pip_back.setDimensions(*self.pip_rects[name])
            if name == "front":
                self.aim_text.setPos(x + 0.02, y - 0.02 - scale * 1.2)
                self.aim_text.setScale(scale * 0.85)
            y -= 2 * h + 0.02 + 0.075
        for i, text in enumerate(self.info):
            put(text, y - 0.01 - i * scale * 1.5)
        self.dirty = False

    def toggle_sensors(self):
        self.show_sensors = not self.show_sensors
        if self.show_sensors:
            self.sensor_root.show()
        else:
            self.sensor_root.hide()

    def toggle_crowd(self):
        crowd = self.sim.crowd
        crowd.moving = not crowd.moving
        self._show_crowd()

    def _car(self):
        c = self.cfg["SIM"]["VEHICLE"]
        car = (car_model.build_box(self.car_size, self.render, self.base.loader) if c["PHOTOS"]
               else car_model.build(self.car_size, self.render, (*c["COLOR"], 1)))
        label = self._label(car)
        label.setPos(-self.car_size[0] / 2, 0, self.car_size[2] + 0.03)
        label.setBin("fixed", 9)
        label.node().setTextColor(1, 1, 1, 1)
        label.node().setCardColor(0.15, 0.17, 0.22, 0.85)
        self._as_mark(label)
        return car, label

    def _show_vehicles(self):
        traffic, cars = self.sim.traffic, self.sim.world.vehicles
        while len(self.cars) < len(cars):
            self.cars.append(self._car())
        for i, (car, label) in enumerate(self.cars):
            if i >= len(cars):
                car.hide()
                continue
            v = cars[i]
            car.setPos(v.x, v.y, 0)
            car.show()
            # 멈춘 차, 앞차 때문에 늦춘 차는 따로 알린다
            text = f"차속 {kmh(self.cfg, v.speed)} (휠로 변경)" if v.held else "멈춤" if v.now < 0.005 else kmh(self.cfg, v.now) + (" 앞차 따라감" if v.now < v.speed - 0.01 else "")
            if label.node().getText() != text:
                label.node().setText(text)
        go, more = self.button["차량 출발"], self.button["차량 연속"]
        text = f"차량 대기 {traffic.waiting}" if traffic.waiting else "차량 출발"
        if go["text"] != text:
            go["text"] = text
        text = "차속 " + ("무작위" if traffic.speed is None else kmh(self.cfg, traffic.speed))
        if self.speed_text.getText() != text:
            self.speed_text.setText(text)
        for button, on in ((go, not traffic.full), (more, traffic.auto), (self.button["차량 멈춤"], not traffic.moving),
                           (self.button["차속 무작위"], traffic.speed is None)):
            color = BUTTON if on else BUTTON_OFF
            if button["frameColor"] != color:
                button["frameColor"] = color

    def _show_cones(self):
        cones = self.sim.world.cones
        while len(self.cone_nodes) < len(cones):
            self.cone_nodes.append(cone_model.build(self.cfg, self.render))
        for i, node in enumerate(self.cone_nodes):
            if i < len(cones):
                node.setPos(cones[i].x, cones[i].y, 0)
                node.show()
            else:
                node.hide()
        text = f"{len(cones)}개"
        if self.cone_text.getText() != text:
            self.cone_text.setText(text)
        for name, on in (("라바콘 -", cones), ("라바콘 +", not self.sim.cones.full)):
            color = BUTTON if on else BUTTON_OFF
            if self.button[name]["frameColor"] != color:
                self.button[name]["frameColor"] = color

    def change_crowd(self, by):
        crowd = self.sim.crowd
        crowd.add() if by > 0 else crowd.remove()
        self._show_crowd()

    def reset_scene(self):
        """작업자, 차량, 라바콘, 전방 카메라, 날씨를 켰을 때로. 로봇의 위치, 시점과 표시는 그대로 둔다."""
        self._release()
        self.sim.reset()
        self._show_crowd()

    def home_robot(self):
        """로봇만 시작 위치로."""
        self._release()
        self.sim.home_robot()

    # ---------- 기상환경 ----------
    def next_yolo(self):
        """YOLO 모델 바꾸기. 작업자, 라바콘, 로봇은 그대로라 같은 장면을 비교할 수 있다."""
        self.sim.next_yolo()
        self._show_yolo()

    def _show_yolo(self):
        board = self.sim.board
        self.yolo_button["text"] = f"YOLO {board.yolo}" if board else "YOLO 안 씀"
        self.yolo_button["frameColor"] = BUTTON if board else BUTTON_OFF

    def set_weather(self, name):
        self.sim.weather.set(name)

    def next_weather(self):
        self.sim.weather.next()

    def _look_at_weather(self):
        """높이 솟는 환경(config.yaml의 VIEW)에서는 낮은 시점으로 바꾸고, 끝나면 되돌린다. 그사이 시점을 바꿨으면 그대로 둔다."""
        name = self.sim.weather.name
        if name == self.looked_at:
            return
        self.looked_at, now = name, (self.azimuth, self.tilt, self.dist, self.follow, self.lift)
        if self.old_look and now == self.weather_look:
            self.azimuth, self.tilt, self.dist, self.follow, self.lift = self.old_look
        self.old_look, c = None, self.sim.weather.now.get("VIEW")
        if c:
            self.old_look = self.azimuth, self.tilt, self.dist, self.follow, self.lift
            self.azimuth, self.tilt, self.dist, self.follow, self.lift = self.weather_look = 90, c["TILT"], c["DIST"], False, c["LIFT"]

    def _show_weather(self):
        self._look_at_weather()
        self.weather.update()
        for region, robot in [(self.main, False), *((r, True) for r in (*self.pips.values(), *self.shot_regions))]:
            region.setClearColor(self.weather.sky_color(robot) or SKY)
        for name in self.sim.weather.names:
            color = BUTTON if name == self.sim.weather.name else BUTTON_OFF
            if self.button[name]["frameColor"] != color:
                self.button[name]["frameColor"] = color

    def cross_crowd(self):
        self.sim.crowd.cross()
        self._show_crowd()

    def _show_plan(self):
        for name, node in (("target", self.target_mark), ("goal", self.goal_mark)):
            spot = self.sim.latest(name)
            if spot:
                node.setPos(*spot, node.getZ())
                node.show()
            else:
                node.hide()

    def toggle_tracks(self):
        self.show_tracks = not self.show_tracks

    def _track_node(self, z=LABEL_Z):
        """추적된 사람이나 라바콘 하나의 표시: 바닥의 마름모, 막을 대상의 테두리, 이름표까지 세운 선, 이름표."""
        root = self.render.attachNewNode("track-mark")
        root.setPythonTag("z", z)
        spot = self._overlay(shapes.lathe([(0.05, 0), (0, 0)], seg=4), root, (1, 1, 1, 1), 0.010)
        edge = self._overlay(shapes.lathe([(0.115, 0), (0.09, 0)], seg=4), root, (1, 1, 1, 1), 0.010)
        line = LineSegs("pole")
        line.setThickness(2)
        line.moveTo(0, 0, 0.01)
        line.drawTo(0, 0, LABEL_Z)
        pole = root.attachNewNode(line.create())
        label = self._label(root)
        label.setBin("fixed", 10 + len(self.track_nodes) + len(self.cone_marks))     # 겹치면 하나가 통째로 위에 보인다
        self._as_mark(root)
        return root, spot, edge, pole, label

    def _label(self, parent):
        """늘 화면을 보는 이름표."""
        text = TextNode("label")
        if self.font:
            text.setFont(self.font)
        text.setAlign(TextNode.ACenter)
        text.setCardAsMargin(0.25, 0.25, 0.12, 0.12)
        text.setCardDecal(True)
        label = parent.attachNewNode(text)
        label.setBillboardPointEye()
        label.setScale(LABEL_SCALE)
        return label

    @staticmethod
    def _as_mark(node):
        node.setTransparency(TransparencyAttrib.MAlpha)
        node.setLightOff()
        node.setShaderOff()
        node.setDepthTest(False)        # 사진 뒤에 있어도 보이게
        node.setDepthWrite(False)
        node.hide(ROBOT_CAM | SHADOW)   # YOLO가 보는 영상에는 찍히지 않게

    def _show_tracks(self):
        on = self.show_tracks and self.sim.tracking
        self.track_button["frameColor"] = BUTTON if on else BUTTON_OFF
        for text in self.track_info:
            text.show() if on else text.hide()
        tracks, target = (on and self.sim.latest("tracks")) or [], self.sim.block_target()
        if on:
            self.track_info[0].setText(self.sim.track_text())
            self.track_info[0].setFg(RED if self.sim.latest("tracks") is None else (0.1, 0.1, 0.12, 1))
        while len(self.track_nodes) < len(tracks):
            self.track_nodes.append(self._track_node())
        for i, (root, spot, edge, pole, label) in enumerate(self.track_nodes):
            if i >= len(tracks):
                root.hide()
                continue
            w, (x, y) = tracks[i]
            chosen, color = w["id"] == target, ZONE_COLORS[w["zone"]]
            root.show()
            root.setPos(x, y, 0)
            alpha = 0.9 if w["visible"] else 0.4
            for node in (spot, edge, pole):
                node.setColor(*color, alpha)
            edge.show() if chosen else edge.hide()
            text = label.node()
            row = ("대상 " if chosen else "") + self.track_row(w)
            if text.getText() != row:
                text.setText(row)
            dark = w["zone"] == "approach"
            text.setTextColor(*((0.1, 0.1, 0.12) if dark else (1, 1, 1)), 1)
            text.setCardColor(*color, 0.92 if w["visible"] else 0.5)
            label.setScale(LABEL_SCALE * (1.15 if chosen else 1))
        cones = (on and self.sim.latest("cones")) or []
        self._show_cone_tracks(cones)
        self._spread_labels(self.track_nodes[:len(tracks)] + self.cone_marks[:len(cones)])

    def _show_cone_tracks(self, cones):
        """추적된 라바콘: 바닥판을 두르는 주황 테두리와 이름표."""
        while len(self.cone_marks) < len(cones):
            self.cone_marks.append(self._track_node(CONE_LABEL_Z))
            self.cone_marks[-1][1].hide()       # 가운데 마름모는 라바콘을 가린다
        for i, (root, _, edge, pole, label) in enumerate(self.cone_marks):
            if i >= len(cones):
                root.hide()
                continue
            c, (x, y) = cones[i]
            root.show()
            root.setPos(x, y, 0)
            for node in (edge, pole):
                node.setColor(*ORANGE[:3], 0.9 if c["visible"] else 0.4)
            text = label.node()
            row = f"라바콘 {c['id']}번" + ("" if c["visible"] else " 예측") + f"\nx {c['x']:+.2f}  y {c['y']:+.2f}"
            if text.getText() != row:
                text.setText(row)
            text.setTextColor(0.1, 0.1, 0.12, 1)
            text.setCardColor(*ORANGE[:3], 0.92 if c["visible"] else 0.5)

    def _spread_labels(self, nodes):
        """화면에서 겹치는 이름표는 뒤쪽 것을 위로 올린다. 가까운 사람의 이름표가 제자리에 남는다."""
        cam, placed, step = self.base.cam, [], 2 * LABEL_SCALE
        for root, _, _, pole, label in sorted(nodes, key=lambda n: n[0].getDistance(cam)):
            text, k = label.node(), label.getSx()
            base = root.getPythonTag("z") - text.getBottom() * k       # 모든 줄이 선 위로 올라가게
            for i in range(20):
                p = cam.getRelativePoint(root, (0, 0, base + i * step))
                if p.y <= 0:
                    break
                half = (text.getWidth() / 2 + 0.3) * k
                box = ((p.x - half) / p.y, (p.x + half) / p.y,
                       (p.z + (text.getBottom() - 0.2) * k) / p.y, (p.z + (text.getTop() + 0.2) * k) / p.y)
                if all(box[1] <= o[0] or box[0] >= o[1] or box[3] <= o[2] or box[2] >= o[3] for o in placed):
                    break
            else:       # 바로 위에서 볼 때처럼 올려도 비켜나지 않는다
                i = 0
            if p.y > 0:
                placed.append(box)
            z = base + i * step
            old = label.getZ()
            label.setZ(old + (z - old) * 0.2 if old else z)       # 튀지 않게 조금씩 옮긴다
            pole.setSz((label.getZ() + text.getBottom() * k) / LABEL_Z)

    def track_row(self, w):
        """이름표의 글자. 움직임과 가능성은 worker_tracker가 보낼 때만 나온다."""
        probs, wait = w.get("move_probs"), w.get("time_to_line")
        rows = [f"{w['id']}번" + ("" if w["visible"] else " 예측"), f"x {w['x']:+.2f}  y {w['y']:+.2f}",
                f"라인 {w['dist_to_line']:.2f}m" + ("" if wait is None else f"  {wait:.1f}초 뒤 도달") + (f"  {MOVE_NAMES[w['move']]}" if "move" in w and not probs else "")]
        if probs:       # 대략적인 값이고 덜 깜빡이게 5% 단위로 보인다
            names = [f"{MOVE_NAMES[k]} {round(probs[k] * 20) * 5}%" for k in ("to_line", "away", "along", "still")]
            rows += ["  ".join(names[:2]), "  ".join(names[2:])]
        if "enter_prob" in w:       # 실제보다 크게 나오는 값이라 숫자 대신 세 단계로 보인다
            low, high = self.cfg["WORKER_TRACKER"]["ENTER_LEVELS"]
            p = w["enter_prob"]
            rows.append(f"{self.cfg['ZONE_BLOCK'] * 100:.0f}cm 안 진입 " + ("낮음" if p < low else "높음" if p >= high else "보통"))
        return "\n".join(rows)

    def _show_crowd(self):
        n = len(self.sim.crowd.people)
        self.button["작업자 -"]["frameColor"] = BUTTON if n else BUTTON_OFF
        self.button["작업자 +"]["frameColor"] = BUTTON if n < self.sim.crowd.c["MAX_COUNT"] else BUTTON_OFF
        self.button["작업자 움직임"]["frameColor"] = BUTTON if self.sim.crowd.moving else BUTTON_OFF

    # ---------- 시점 ----------
    def set_view(self, name):
        self.azimuth, self.tilt, self.dist, self.follow = VIEWS[name]
        self.lift = 0.0         # 보는 곳의 높이

    def _place_camera(self):
        w = self.sim.world
        x, y, z = (w.x, w.y, 0.05) if self.follow else (self.cfg["TRACK_LENGTH"] / 2, 0, 0)
        a, t = math.radians(self.azimuth), math.radians(self.tilt)
        flat = self.dist * math.cos(t)
        cam = self.base.camera
        z += self.lift
        cam.setPos(x - flat * math.cos(a), y - flat * math.sin(a), z + self.dist * math.sin(t))
        cam.lookAt(Point3(x, y, z))
        shake, now = self.sim.weather.shake, self.sim.weather.t
        if shake > 0.01:
            cam.setPos(cam, 0.05 * shake * math.sin(47 * now), 0, 0.06 * shake * math.sin(61 * now))
            cam.setR(cam, 1.2 * shake * math.sin(39 * now))

    # ---------- 입력 ----------
    def _bind(self):
        b = self.base
        if hasattr(b.win, "setCloseRequestEvent"):     # 화면 없는 시험용 버퍼에는 없다
            b.win.setCloseRequestEvent("close-sim")
        for event, call in (("close-sim", self._quit), ("escape", self._quit),
                            ("mouse1", self._grab), ("mouse1-up", self._release),
                            ("mouse3", self._orbit_start), ("mouse3-up", self._orbit_end),
                            ("aspectRatioChanged", self._mark_dirty)):
            b.accept(event, call)
        b.accept("space", self.toggle_crowd)
        b.accept("v", self.sim.traffic.add)
        b.accept("n", self.sim.traffic.toggle_auto)
        b.accept("b", self.sim.traffic.toggle_moving)
        for key, by in (("[", -1), ("]", 1)):
            b.accept(key, self.sim.traffic.change_speed, [by])
        b.accept("m", self.sim.traffic.random_speed)
        b.accept("o", self.sim.cones.add)
        b.accept("p", self.sim.cones.remove)
        b.accept("h", self.reset_scene)
        b.accept("g", self.next_weather)
        b.accept("l", self.next_line_color)
        b.accept("t", self.toggle_tracks)
        step = self.cfg["SIM"]["CAMERA_MOUNT"]["KEY_STEP_DEG"]
        for key, by in (("a", [step, 0]), ("d", [-step, 0]), ("w", [0, step]), ("s", [0, -step])):
            b.accept(key, self.turn_camera, by)
            b.accept(key + "-repeat", self.turn_camera, by)
        b.accept("c", self.sim.world.home_camera)
        b.accept("r", self.home_robot)
        b.accept("y", self.next_yolo)
        for key, by in (("+", 1), ("=", 1), ("shift-=", 1), ("-", -1)):
            b.accept(key, self.change_crowd, [by])
        if self.sim.risk_test:
            for n in range(4):
                b.accept(str(n), self._set_risk, [n])
        b.accept("wheel_up", self._zoom, [0.9])
        b.accept("wheel_down", self._zoom, [1 / 0.9])

    def _set_risk(self, level):
        self.sim.risk_level = level

    def _quit(self):
        self.running = False

    def _zoom(self, k):
        w = self.sim.world
        if self.drag and self.drag[0] is w:     # 로봇을 잡고 휠을 돌리면 로봇이 돈다
            w.place_robot(w.x, w.y, math.remainder(w.yaw + math.copysign(TURN_STEP, 1 - k), math.tau))
            return
        if self.drag and isinstance(self.drag[0], Vehicle):     # 차량을 잡고 돌리면 그 차의 속도가 바뀐다
            self.sim.traffic.change_car(self.drag[0], 1 if k < 1 else -1)
            return
        self.dist = min(MAX_DIST, max(MIN_DIST, self.dist * k))

    def _mouse(self):
        """큰 화면 안에서의 마우스 위치. 안쪽이면 두 값 모두 -1~1이다."""
        m = self.base.mouseWatcherNode
        if not m or not m.hasMouse():
            return None
        return (m.getMouseX() + 1) / (1 - SIDE) - 1, (m.getMouseY() + 1 - 2 * BOTTOM) / (1 - BOTTOM) - 1

    def _mouse_inside(self):
        m = self._mouse()
        return m if m and max(abs(m[0]), abs(m[1])) <= 1 else None

    def ray(self, mx, my):
        """화면 위치(-1~1)를 지나는 시선: (시작점, 단위 벡터)."""
        near, far = Point3(), Point3()
        self.base.camLens.extrude((mx, my), near, far)
        a = self.render.getRelativePoint(self.base.cam, near)
        b = self.render.getRelativePoint(self.base.cam, far)
        d = b - a
        d.normalize()
        return tuple(a), tuple(d)

    def pick(self, mx, my):
        """마우스가 가리키는 작업자, 차량, 라바콘, 로봇(World)의 (대상, 잡은 높이). 없으면 None."""
        origin, ray = self.ray(mx, my)
        best = None
        for o, node in zip(self.sim.world.workers, self.workers):
            h = node.getPythonTag("height")
            for k in range(13):
                z = h * k / 12
                along, off = closest_on_ray(origin, ray, (o.x, o.y, z))
                if along > 0 and off <= h * 0.13 and (best is None or along < best[0]):
                    best = (along, o, z)
        for car in self.sim.world.vehicles:
            along = ray_box(origin, ray, (*car.box, 0, self.car_size[2]))
            if along is not None and (best is None or along < best[0]):
                best = (along, car, origin[2] + along * ray[2])
        c = self.cfg["SIM"]["CONE"]
        for cone in self.sim.world.cones:
            for half, top in ((c["BASE"] / 2, c["BASE_THICKNESS"]), (c["BOTTOM_DIAMETER"] / 2, c["HEIGHT"])):
                along = ray_box(origin, ray, (cone.x - half, cone.x + half, cone.y - half, cone.y + half, 0, top))
                if along is not None and (best is None or along < best[0]):
                    best = (along, cone, origin[2] + along * ray[2])
        if self.sim.movable:
            w, c = self.sim.world, self.cfg
            cos, sin = math.cos(w.yaw), math.sin(w.yaw)
            at, to = (*w.to_robot(*origin[:2]), origin[2]), (ray[0] * cos + ray[1] * sin, ray[1] * cos - ray[0] * sin, ray[2])
            l, half = c["ROBOT_LENGTH"] / 2, c["ROBOT_WIDTH"] / 2
            along = ray_box(at, to, (-l, l, -half, half, 0, self.v["ROBOT_HEIGHT"]))
            if along is not None and (best is None or along < best[0]):
                best = (along, w, origin[2] + along * ray[2])
        return best and best[1:]

    def on_plane(self, mx, my, z):
        """시선이 높이 z인 평면과 만나는 (x, y)."""
        (ox, oy, oz), (dx, dy, dz) = self.ray(mx, my)
        if dz > -1e-3:
            return None
        k = (z - oz) / dz
        return ox + dx * k, oy + dy * k

    def grab(self, mx, my):
        hit = self.pick(mx, my)
        p = hit and self.on_plane(mx, my, hit[1])
        if p:
            o = hit[0]
            self.drag = (o, hit[1], o.x - p[0], o.y - p[1])
            o.held = True

    def drag_to(self, mx, my):
        o, z, dx, dy = self.drag
        p = self.on_plane(mx, my, z)
        if p:
            half = self.cfg["TRACK_WIDTH"] / 2 + DRAG_MARGIN
            extra = self.car_size[0] if isinstance(o, Vehicle) else 0      # 차량은 앞 범퍼가 기준이다
            o.x = min(self.cfg["TRACK_LENGTH"] + DRAG_MARGIN + extra, max(-DRAG_MARGIN, p[0] + dx))
            o.y = min(half, max(-half, p[1] + dy))
            if o is self.sim.world:
                o.place_robot(o.x, o.y, o.yaw)

    def _grab(self):
        m = self._mouse_inside()
        if m:
            self.grab(*m)
            return
        spot = self._on_front_pip()
        if spot and 0 <= min(spot) and max(spot) <= 1:
            self.aim = spot

    def _release(self):
        if self.drag:
            self.drag[0].held = False
        self.drag = self.aim = None

    def _orbit_start(self):
        self.orbit = self._mouse_inside()

    def _orbit_end(self):
        self.orbit = None

    def orbit_by(self, dx, dy):
        self.azimuth = (self.azimuth - dx * 120) % 360
        self.tilt = min(MAX_TILT, max(MIN_TILT, self.tilt - dy * 80))

    def command(self):
        """눌린 키로 만든 (vx, vy, wz). 화살표는 화면에 보이는 방향이다."""
        if not self.base.win.getProperties().getForeground():
            return 0.0, 0.0, 0.0
        down = self.base.mouseWatcherNode.isButtonDown
        k = KeyboardButton
        return self.command_for(down(k.right()) - down(k.left()), down(k.up()) - down(k.down()),
                                down(k.asciiKey("q")) - down(k.asciiKey("e")))

    def command_for(self, right, up, turn):
        if not (right or up):       # 누르고 있는 동안 시점을 돌려도 방향이 바뀌지 않게
            self.quarter = round((self.azimuth - math.degrees(self.sim.world.yaw)) / 90)
        return drive(*screen_to_robot(right, up, self.quarter), turn, self.cfg["KEYBOARD_CMD"])

    def handle_events(self):
        """창을 닫거나 Esc를 누르면 False."""
        m = self._mouse()
        if m and self.drag:
            self.drag_to(*m)
        spot = self.aim and self._on_front_pip()
        if spot:
            self.drag_camera(spot)
        if m and self.orbit:
            self.orbit_by(m[0] - self.orbit[0], m[1] - self.orbit[1])
            self.orbit = m
        return self.running and self.base.win.isValid()

    # ---------- 그리기 ----------
    def draw(self):
        sim, w = self.sim, self.sim.world
        self.robot.setPosHpr(w.x, w.y, 0, math.degrees(w.yaw), 0, 0)
        self._sync_workers()
        for o, node, mark in zip(w.workers, self.workers, w.worker_marks()):
            self._pose(o, node)
            node.getPythonTag("mark").setColor(*MARKS[mark])
        self._aim_camera()
        self._show_vehicles()
        self._show_cones()
        self._show_plan()
        self._show_tracks()
        self._show_weather()
        def cm(d):
            return "없음" if d is None else f"{d * 100:.1f}cm"
        us = w.ultrasonic(0)
        for name, beam in self.beams.items():
            d = us[name]
            beam.setScale(self.v["BEAM_IDLE"] if d is None else d)
            beam.setColor(0.4, 0.4, 0.4, 0.25) if d is None else beam.setColor(1.0, 0.45, 0.0, 0.65)
            text = self.beam_texts[name].node()
            shown = ("앞 " if name == "front" else "우측 ") + cm(d)
            if text.getText() != shown:
                text.setText(shown)

        def num(v):
            return "없음" if v is None else f"{v:.3f}"
        parts, board = f"작업자 {len(w.workers)}명", sim.board
        if board:
            self._show_leds(board.leds)
            self.buzzer.set(board.beep)
            parts += f"  LED {led_name(max(board.leds, key=sum))}  부저 {'켜짐' if board.beep else '꺼짐'}"
        line, alive = w.line_state(sim.direction, 0), sim.cmd_alive
        forward, left, turned = w.moved()
        rows = (f"이동  앞 {forward * 100:+.1f}cm  왼쪽 {left * 100:+.1f}cm  회전 {math.degrees(turned):+.0f}°" if sim.direct else
                "cmd  vx {:+.2f}  vy {:+.2f}  wz {:+.2f}".format(*sim.cmd) if alive else "cmd  없음 (정지)",
                f"위치  x {w.x:.3f}  y {w.y:+.3f}  yaw {w.yaw:+.3f}",
                f"라인 offset  {num(line['offset'])}  ({'전방' if line['camera'] == 'front' else '후방'} 카메라)",
                f"초음파  앞 {cm(us['front'])}  우측 {cm(us['right'])}",
                sim.mode_text() or "고리  초록 보임 · 주황 가려짐 · 회색 밖", parts, sim.risk_text("\n"))
        for text, row in zip(self.info, rows):
            text.setText(row)
        self.info[0].setFg((0.1, 0.1, 0.12, 1) if alive or sim.direct else RED)
        self._layout()
        self._place_camera()
        self._face_viewer()
        self._show_boxes()
        self.base.taskMgr.step()
        self._take_shots()

    def close(self):
        self.buzzer.close()
        self.base.destroy()
