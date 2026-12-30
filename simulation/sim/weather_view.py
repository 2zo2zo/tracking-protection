"""기상환경 그리기 (Panda3D). 상태는 sim/weather.py에서 읽는다.

밝기와 안개는 카메라마다 따로 정한다: 로봇 카메라에는 세게, 큰 화면에는 알아볼 수 있게 약하게.
비와 눈은 한 덩어리를 위아래로 이어 붙여 통째로 움직이므로, 양이 많아도 계산이 늘지 않는다.
"""
import math

import numpy as np
from panda3d.core import (CardMaker, ColorBlendAttrib, ColorScaleAttrib, Fog, FogAttrib, Geom, GeomLines, GeomNode, GeomPoints, GeomTristrips,
                          GeomVertexData, GeomVertexFormat, GeomVertexWriter, NodePath, RenderState, SamplerState, TexGenAttrib, Texture, TextureStage,
                          TransparencyAttrib)

from sim import shapes

SPACE = (-1.0, 4.0, -1.6, 1.6, 1.4)     # 비와 눈이 내리는 곳: x, y의 범위와 높이 (m)
HEAT = ((0.0, (0.20, 0.17, 0.16)), (0.25, (0.42, 0.13, 0.06)), (0.5, (1.0, 0.36, 0.07)), (0.75, (1.0, 0.62, 0.20)), (1.0, (1.0, 0.97, 0.82)))
SMOKE = (0.46, 0.41, 0.38)              # 다 식은 버섯구름의 색


def _cloud(kind, rows):
    """점이나 선. rows = [(위치, 색), ...]"""
    data = GeomVertexData("cloud", GeomVertexFormat.getV3c4(), Geom.UHStatic)
    v, c = GeomVertexWriter(data, "vertex"), GeomVertexWriter(data, "color")
    for p, color in rows:
        v.addData3(*p)
        c.addData4(*color)
    prim = kind(Geom.UHStatic)
    prim.addNextVertices(len(rows))
    if kind is GeomLines:
        prim = GeomLines(Geom.UHStatic)
        for i in range(0, len(rows), 2):
            prim.addVertices(i, i + 1)
    geom = Geom(data)
    geom.addPrimitive(prim)
    node = GeomNode("cloud")
    node.addGeom(geom)
    return NodePath(node)


def _picture(name, bgra, repeat=False):
    tex = Texture(name)
    h, w = bgra.shape[:2]
    tex.setup2dTexture(w, h, Texture.TUnsignedByte, Texture.FRgba)
    tex.setRamImage(bgra.astype(np.uint8).tobytes())
    if repeat:
        tex.setWrapU(SamplerState.WMRepeat)
        tex.setWrapV(SamplerState.WMRepeat)
    else:
        tex.setWrapU(SamplerState.WMClamp)
        tex.setWrapV(SamplerState.WMClamp)
    return tex


def _blobs(rng, h, w, cell):
    """0~1의 부드러운 얼룩. cell = 얼룩의 크기 (px)."""
    out, total = np.zeros((h, w)), 0.0
    for k, weight in ((1, 1.0), (2, 0.5), (4, 0.3)):
        step = max(2, cell // k)
        grid = rng.random((h // step + 3, w // step + 3))
        y, x = np.arange(h) / step, np.arange(w) / step
        yi, xi = y.astype(int), x.astype(int)
        fy, fx = (y - yi)[:, None], (x - xi)[None, :]
        fy, fx = fy * fy * (3 - 2 * fy), fx * fx * (3 - 2 * fx)
        a, b = grid[yi][:, xi], grid[yi][:, xi + 1]
        c, d = grid[yi + 1][:, xi], grid[yi + 1][:, xi + 1]
        out += weight * ((a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy)
        total += weight
    return out / total


def _disc(size=64, power=1.0):
    """가운데가 진하고 가장자리가 투명한 동그라미."""
    y, x = np.mgrid[-1:1:size * 1j, -1:1:size * 1j]
    out = np.full((size, size, 4), 255.0)
    out[..., 3] = 255 * np.clip(1 - np.hypot(x, y), 0, 1) ** power
    return out


def _ring(size=256, width=0.10):
    """가장자리에만 띠가 있는 동그라미 (충격파)."""
    y, x = np.mgrid[-1:1:size * 1j, -1:1:size * 1j]
    r = np.hypot(x, y)
    out = np.full((size, size, 4), 255.0)
    out[..., 3] = 255 * np.clip(np.where(r < 0.9, 1 - (0.9 - r) / (width * 4), 1 - (r - 0.9) / width), 0, 1) ** 1.5
    return out


def _smoke(rng, size=128):
    """뭉게뭉게한 연기 덩어리 하나. 위쪽이 밝고 아래쪽이 어두워 둥글어 보인다."""
    y, x = np.mgrid[-1:1:size * 1j, -1:1:size * 1j]
    lump = _blobs(rng, size, size, 34)
    edge = np.hypot(x, y) + 0.55 * (lump - 0.5)
    shade = np.clip(0.80 + 0.26 * y + 0.75 * (_blobs(rng, size, size, 22) - 0.5), 0.25, 1)      # 텍스처의 아래줄이 화면의 아래쪽
    return np.dstack([255 * shade] * 3 + [255 * np.clip((0.88 - edge) / 0.30, 0, 1)])


def _rock(rng, size=256):
    """운석: 울퉁불퉁한 검은 돌에 달아오른 틈이 있고, 떨어지는 쪽(오른쪽 아래)이 이글거린다."""
    y, x = np.mgrid[-1:1:size * 1j, -1:1:size * 1j]
    r = np.hypot(x, y) + 0.30 * (_blobs(rng, size, size, 70) - 0.5)
    lump, vein = _blobs(rng, size, size, 40), _blobs(rng, size, size, 60)
    stone = 45 + 95 * lump
    front = np.clip((x - y) * 0.75 + r - 0.55, 0, 1)      # 텍스처의 아래줄이 화면의 아래쪽
    hot = np.clip(np.clip(1 - np.abs(vein - 0.5) / 0.035, 0, 1) + 1.3 * front, 0, 1)
    colors = [stone * k * (1 - hot) + v * hot for k, v in ((0.72, 60), (0.82, 165), (1.0, 255))]
    return np.dstack(colors + [255 * np.clip((0.86 - r) / 0.04, 0, 1)])


def _mix(a, b, k):
    return tuple(p + (q - p) * k for p, q in zip(a, b))


def _heat(k):
    """뜨거운 정도 0~1의 색: 검붉은색, 주황, 노랑, 흰색."""
    k = min(1.0, max(0.0, k))
    for (k1, a), (k2, b) in zip(HEAT, HEAT[1:]):
        if k <= k2:
            return _mix(a, b, (k - k1) / (k2 - k1))
    return HEAT[-1][1]


def _grow(t, time):
    """0에서 1로 빠르게 커지다가 느려진다."""
    return 1 - math.exp(-max(0.0, t) / time)


class WeatherView:
    def __init__(self, view, cameras, main_only, shadow, robot_only):
        """cameras = {"main": 큰 화면 카메라, "front": .., "rear": ..}. 마스크는 view3d의 것."""
        self.view, self.weather, self.cfg = view, view.sim.weather, view.cfg
        self.cameras, self.shadow, self.robot_only, self.main_only = cameras, shadow, robot_only, main_only
        self.all = main_only | robot_only | shadow
        self.rng = np.random.default_rng(self.cfg["SIM"]["WEATHER"]["SEED"])
        self.root = view.render.attachNewNode("weather")
        self.root.hide(shadow)
        self.soft = _picture("soft", _disc())
        self.shown = None       # 그려 둔 환경의 이름
        self.parts, self.fogs, self.sky, self.drops, self.lens_cards = [], {}, {}, [], []
        own = np.random.default_rng(self.cfg["SIM"]["WEATHER"]["SEED"])      # 다른 환경의 무늬가 바뀌지 않게 따로 쓴다
        self.smoke = [_picture(f"smoke{i}", _smoke(own)) for i in range(4)]
        self.ring = _picture("ring", _ring())
        self.tornado = self.blast = self.bolt = None
        self.sheets, self.whites = [], []       # 흐르는 물보라, 렌즈를 덮는 흰빛

    # ---- 바꾸기 ----
    def update(self):
        w = self.weather
        if w.name != self.shown:
            self._build(w)
        if not w.now:
            return
        for node, drift, time in self.drops:
            k = w.t / time % 1.0
            node.setPos(*(d * k for d in drift))
        for card in self.lens_cards:        # 잡티는 매번 다른 곳을 보여 움직이게 한다
            card.setTexOffset(TextureStage.getDefault(), *self.rng.random(2))
        for card, flow in self.sheets:
            card.setTexOffset(TextureStage.getDefault(), *(-v * w.t % 1.0 for v in flow))
        if "LIGHTNING" in w.now:
            self._brightness(w.flash)
            self._show_bolt(w)
        if self.tornado:
            self._move_tornado()
        if self.blast:
            self._show_blast(w)

    def sky_color(self, robot):
        """배경색. 맑으면 None."""
        return self.sky.get("robot" if robot else "main")

    def _build(self, w):
        for node in self.parts:
            node.removeNode()
        self.parts, self.drops, self.lens_cards, self.sheets, self.whites, self.fogs = [], [], [], [], [], {}
        self.tornado = self.blast = self.bolt = None
        self.shown, now = w.name, w.now
        for name in self.cameras:
            c = now.get("FOG", {}).get("MAIN" if name == "main" else "ROBOT")
            if c:
                fog = Fog(name)
                fog.setColor(*now["SKY"])
                fog.setLinearRange(0, c)
                self.fogs[name] = fog
        self._brightness(0.0)
        wet = now.get("WET", 1.0)
        for board in (*self.view.boards, self.view.work_area):
            board.setColorScale(wet, wet, min(1.0, wet * 1.03), 1)
        if "RAIN" in now:
            self._rain(now["RAIN"])
        if "SNOW" in now:
            self._snow(now["SNOW"])
        if "SNOW_COVER" in now:
            self._cover(now["SNOW_COVER"])
        if "NOISE" in now:
            self._noise(now["NOISE"])
        if "TORNADO" in now:
            self._make_tornado(now["TORNADO"])
        if "MIST" in now:
            self._mist(now["MIST"])
        if "DEBRIS" in now:
            self._debris(now["DEBRIS"])
        if "METEOR" in now:
            self._make_blast(now["METEOR"])

    def _brightness(self, flash, glow=0.0):
        """카메라마다 밝기와 안개. flash = 번개 0~1, glow = 불빛에 붉게 물드는 정도 0~1."""
        now = self.weather.now
        self.sky = {}
        for name, cam in self.cameras.items():
            kind = "main" if name == "main" else "robot"
            level = now.get("LIGHT", {}).get(kind.upper(), 1.0)
            level += (1.25 - level) * flash
            tint = 1 + 0.55 * glow, 1 + 0.05 * glow, 1 - 0.25 * glow
            blue = 1.0, 1.0, now.get("BLUE", 1.0)
            attribs = [ColorScaleAttrib.make((*(min(1.3, level * v * k) for v, k in zip(tint, blue)), 1))]
            if name in self.fogs:
                attribs.append(FogAttrib.make(self.fogs[name]))
            cam.node().setInitialState(RenderState.make(*attribs) if now else RenderState.makeEmpty())
            if now:
                self.sky[kind] = tuple(min(1.0, v * level * k) for v, k in zip(now["SKY"], tint)) + (1,)
                if name in self.fogs and "VIEW" in now:       # 낮은 시점에서 지평선이 끊겨 보이지 않게 하늘과 같은 색으로
                    self.fogs[name].setColor(*self.sky[kind][:3])

    # ---- 비, 눈 ----
    def _keep(self, node, parent=None):
        """날씨에만 있는 것: 조명과 그림자가 없고, 환경이 바뀌면 지운다."""
        node.reparentTo(parent or self.root)
        node.setLightOff()
        node.setShaderOff()
        node.setTransparency(TransparencyAttrib.MAlpha)
        node.setDepthWrite(False)
        node.hide(self.shadow)
        self.parts.append(node)
        return node

    def _spots(self, n, wind=(0.0, 0.0), fall=0.0):
        """n개를 고르게. 바람에 흘러간 자리가 비지 않게, 흘러가는 만큼 바람이 불어오는 쪽으로 넓게 뿌린다."""
        x1, x2, y1, y2, high = SPACE
        dx, dy = (abs(v) * fall for v in wind)
        n = round(n * (1 + dx / (x2 - x1)) * (1 + dy / (y2 - y1)))
        x1, y1 = x1 - (dx if wind[0] > 0 else 0), y1 - (dy if wind[1] > 0 else 0)
        return self.rng.random((n, 3)) * (x2 - SPACE[0] + dx, y2 - SPACE[2] + dy, high) + (x1, y1, 0)

    def _falling(self, cloud, speed, wind):
        """한 덩어리를 위로 하나 더 이어 붙이고, 한 덩어리만큼 내려오면 처음으로 돌린다. wind = 트랙 기준 (x, y) 속도"""
        fall = SPACE[4] / speed
        drift = wind[0] * fall, wind[1] * fall, -SPACE[4]
        node = self._keep(NodePath("falling"))
        for k in (0, 1):
            cloud.copyTo(node).setPos(*(-d * k for d in drift))
        self.drops.append((node, drift, fall))
        return node

    def _wind(self, c):
        return c["WIND"][0], self.weather.world.flip * c["WIND"][1]

    def _rain(self, c):
        wind = self._wind(c)
        for part, speed in ((0.6, c["SPEED"]), (0.4, c["SPEED"] * 1.3)):        # 빠르기가 다른 두 겹
            rows = []
            for x, y, z in self._spots(round(c["COUNT"] * part), wind, SPACE[4] / speed):
                long = c["LENGTH"] * self.rng.uniform(0.6, 1.2)
                rows += [((x, y, z), (0.80, 0.86, 0.95, 0.10)), ((x - wind[0] / speed * long, y - wind[1] / speed * long, z + long), (0.86, 0.91, 1.0, 0.55))]
            cloud = _cloud(GeomLines, rows)
            self._falling(cloud, speed, wind).setRenderModeThickness(c["WIDTH_PX"])

    def _snow(self, c):
        for part, speed, size in ((0.6, c["SPEED"], c["SIZE"]), (0.4, c["SPEED"] * 1.4, c["SIZE"] * 1.5)):
            cloud = _cloud(GeomPoints, [(p, (1, 1, 1, 0.95)) for p in self._spots(round(c["COUNT"] * part))])
            self._sprites(self._falling(cloud, speed, self._wind(c)), size)

    def _sprites(self, node, size):
        """점마다 부드러운 동그라미를 붙인다. size = 지름 (m)."""
        node.setRenderModePerspective(True)
        node.setRenderModeThickness(size)
        node.setTexGen(TextureStage.getDefault(), TexGenAttrib.MPointSprite)
        node.setTexture(self.soft)

    def _cover(self, c):
        """바닥에 쌓인 눈. 라인도 군데군데 덮는다."""
        length, width = self.cfg["TRACK_LENGTH"], self.cfg["TRACK_WIDTH"]
        px = 256        # 1 m의 px
        h, w = round(width * px), round(length * px)
        spots = _blobs(self.rng, h, w, round(c["PATCH"] * px))
        edge = np.quantile(spots, 1 - c["COVER"])
        shade = 232 + 18 * _blobs(self.rng, h, w, 12)
        image = np.dstack([np.minimum(255, shade + 6), shade, shade - 4, 255 * np.clip((spots - edge) / 0.03 + 0.5, 0, 1)])
        card = CardMaker("snow")
        card.setFrame(0, length, -width / 2, width / 2)
        node = self._keep(NodePath(card.generate()))
        node.setP(-90)
        node.setZ(0.0012)
        node.setTexture(_picture("snow", image))
        node.setBin("transparent", -10)
        self.cover = image[..., 3] / 255        # 덮인 정도. 시험에서 쓴다

    def _noise(self, amount):
        """어두울 때 로봇 카메라 영상에 생기는 잡티. 렌즈 바로 앞에 붙인다."""
        dots = self.rng.integers(0, 256, (256, 256))
        image = np.dstack([np.clip(dots + self.rng.integers(-60, 60, dots.shape), 0, 255) for _ in range(3)] + [np.full(dots.shape, 255 * amount)])
        tex = _picture("noise", image, repeat=True)
        tex.setMagfilter(SamplerState.FTNearest)
        for name, cam in self.cameras.items():
            if name == "main":
                continue
            card = CardMaker("noise")
            card.setFrameFullscreenQuad()
            card.setUvRange((0, 0), (3, 2))
            node = self._keep(NodePath(card.generate()), cam)
            node.setPos(0, 0.02, 0)
            node.setScale(0.03)
            node.setTexture(tex)
            node.setColorScaleOff(1)        # 화면이 어두워도 잡티의 세기는 그대로
            node.setFogOff(1)
            node.setDepthTest(False)
            node.setBin("fixed", 90)
            node.hide(self.all)
            node.showThrough(self.robot_only)       # 로봇은 로봇 카메라에 보이지 않게 숨겨져 있다
            self.lens_cards.append(node)

    # ---- 폭풍우 ----
    def _mist(self, c):
        """바닥을 훑고 지나가는 물보라. 높이가 다른 세 겹."""
        length, width = self.cfg["TRACK_LENGTH"] + 2.4, self.cfg["TRACK_WIDTH"] + 2.0
        streaks = _blobs(self.rng, 128, 128, 20)
        streaks = np.minimum(np.hstack([streaks, streaks[:, ::-1]]), 1)
        streaks = np.vstack([streaks, streaks[::-1]])       # 이어 붙여도 이음매가 없게
        tex = _picture("mist", np.dstack([np.full(streaks.shape, v) for v in (235, 230, 224)] + [255 * np.clip(streaks * 2.6 - 1.25, 0, 1) * c["ALPHA"]]), repeat=True)
        wind = self._wind(self.weather.now["RAIN"])
        for i, z in enumerate((0.012, 0.05, 0.11)):
            card = CardMaker("mist")
            card.setFrame(-1.2, length - 1.2, -width / 2, width / 2)
            card.setUvRange((0, 0), (2, 2))
            node = self._keep(NodePath(card.generate()))
            node.setP(-90)
            node.setZ(z)
            node.setTwoSided(True)
            node.setTexture(tex)
            speed = 0.35 * (1 + 0.4 * i)
            self.sheets.append((node, (wind[0] * speed * 2 / length, wind[1] * speed * 2 / width)))

    def _debris(self, c):
        """바람에 날리는 나뭇잎과 종잇조각."""
        wind = self._wind(self.weather.now["RAIN"])
        k = 5.0 / math.hypot(*wind)         # 5 m를 흘러가면 처음으로 돌아온다
        drift = wind[0] * k, wind[1] * k, 0.0
        for part, size, wide in ((0.6, 0.022, 2), (0.4, 0.040, 3.5)):
            rows = []
            for _ in range(round(c["COUNT"] * part)):
                at = self.rng.uniform(-1.5, 3.5), self.rng.uniform(-2.5, 2.5), self.rng.random() ** 1.5 * 0.9 + 0.02
                color = ((0.24, 0.26, 0.10, 1), (0.42, 0.29, 0.13, 1), (0.80, 0.78, 0.72, 1))[self.rng.integers(3)]
                rows += [(at, color), (tuple(at + self.rng.normal(0, size * 0.6, 3)), color)]
            cloud, node = _cloud(GeomLines, rows), self._keep(NodePath("debris"))
            for i in (0, 1):
                cloud.copyTo(node).setPos(*(-d * i for d in drift))
            node.setRenderModeThickness(wide)
            self.drops.append((node, drift, k * (1.0 if wide < 3 else 1.4)))

    def _show_bolt(self, w):
        """번개 줄기. 새로 번쩍일 때마다 트랙 뒤쪽이나 앞쪽의 다른 곳에 친다."""
        if w.flash == 1.0:
            if self.bolt:
                self.bolt.removeNode()
            at = (self.rng.uniform(-0.3, 3.2), self.rng.uniform(1.6, 3.2)) if self.rng.random() < 0.65 else (self.rng.uniform(4.2, 5.0), self.rng.uniform(-1.0, 1.4))
            self.bolt = self._keep(NodePath("bolt"))
            for wide, color in ((9, (0.55, 0.65, 1.0, 0.25)), (3, (0.95, 0.97, 1.0, 1))):
                state = self.rng.bit_generator.state
                node = _cloud(GeomLines, self._zigzag((*at, 3.4), (at[0] + 0.2, at[1], 0.0), 4, color))
                if wide == 9:
                    self.rng.bit_generator.state = state        # 번진 빛과 줄기가 같은 모양이 되게
                node.reparentTo(self.bolt)
                node.setRenderModeThickness(wide)
            self.bolt.setColorScaleOff(1)
            self.bolt.setFogOff(1)
        if self.bolt:
            self.bolt.show() if w.flash > 0.25 else self.bolt.hide()

    def _zigzag(self, a, b, depth, color):
        """a에서 b까지 꺾이는 선과 곁가지."""
        points = [np.array(a), np.array(b)]
        rows, size = [], 0.28
        for _ in range(depth):
            out = [points[0]]
            for p, q in zip(points, points[1:]):
                out += [(p + q) / 2 + self.rng.normal(0, size * 0.5, 3) * (1, 1, 0.2), q]
            points, size = out, size * 0.55
        for p, q in zip(points, points[1:]):
            rows += [(tuple(p), color), (tuple(q), color)]
        for p in points[4:-4:3]:
            q = p
            for _ in range(3):
                step = q + self.rng.normal(0, 0.10, 3) + (0, 0, -0.12)
                rows += [(tuple(q), color), (tuple(step), color)]
                q = step
        return rows

    # ---- 연기 덩어리 ----
    def _puff(self, parent, tex, glow=False):
        """늘 카메라를 보는 그림 한 장. glow면 뒤의 색에 빛을 더한다."""
        card = CardMaker("puff")
        card.setFrame(-0.5, 0.5, -0.5, 0.5)
        node = parent.attachNewNode(card.generate())
        node.setBillboardPointEye()
        node.setTexture(tex)
        if glow:
            node.setAttrib(ColorBlendAttrib.make(ColorBlendAttrib.MAdd, ColorBlendAttrib.OIncomingAlpha, ColorBlendAttrib.OOne))
        return node

    def _flat(self, parent, tex, z, glow=False):
        """바닥에 누운 그림 한 장."""
        node = self._puff(parent, tex, glow)
        node.clearBillboard()
        node.setP(-90)
        node.setZ(z)
        return node

    # ---- 회오리 ----
    @staticmethod
    def _funnel(c, k):
        """높이 k(0~1)에서 회오리의 반지름."""
        return c["BOTTOM"] + (c["TOP"] - c["BOTTOM"]) * k ** 1.7

    def _make_tornado(self, c):
        root = self._keep(NodePath("tornado"))
        root.setFogOff(1)
        streaks = _blobs(self.rng, 64, 256, 24)
        streaks = np.hstack([streaks, streaks[:, ::-1]])        # 이음매가 없게
        shade = 0.55 + 0.75 * streaks
        image = np.dstack([v * shade for v in (74, 88, 100)] + [255 * np.clip(streaks * 2.2 - 0.45, 0, 1) * 0.92])
        tex = _picture("swirl", image, repeat=True)
        self.rings, n = [], 18
        for i in range(n):
            low, high = i / n, (i + 1.4) / n
            for inner in (1.0, 0.62):       # 겉과 속 두 겹이라 속이 비어 보이지 않는다
                ring = self._tube([self._funnel(c, k) * inner for k in (low, high)], low * c["HEIGHT"], high * c["HEIGHT"], i)
                ring.reparentTo(root)
                ring.setTexture(tex)
                ring.setTwoSided(True)
                self.rings.append((ring, low, 1.0 if inner == 1.0 else 1.5))
        rows = []
        for _ in range(c["DUST"]):
            k, a = self.rng.random() ** 2, self.rng.uniform(0, math.tau)
            r = self._funnel(c, k) * self.rng.uniform(1.0, 2.2)
            rows.append(((r * math.cos(a), r * math.sin(a), k * c["HEIGHT"]), (0.34, 0.28, 0.21, 0.85)))
        self.dust = _cloud(GeomPoints, rows)
        self.dust.reparentTo(root)
        self._sprites(self.dust, 0.014)
        self.skirt = [(self._puff(root, self.smoke[i % 4]), *self.rng.random(3)) for i in range(26)]      # 바닥에서 이는 흙먼지
        self.junk = []      # 빨려 올라가는 잔해
        for i in range(c["JUNK"]):
            node = shapes.box(*(self.rng.uniform(0.012, 0.05) for _ in range(3)))
            node.reparentTo(root)
            node.setColor(*((0.30, 0.22, 0.14, 1), (0.20, 0.20, 0.21, 1), (0.55, 0.50, 0.42, 1))[i % 3])
            self.junk.append((node, *self.rng.random(3)))
        self.tornado, self.spin = root, c["SPIN"]

    def _tube(self, size, z1, z2, i, seg=32):
        """무늬를 붙일 수 있는 짧은 통."""
        data = GeomVertexData("tube", GeomVertexFormat.getV3t2(), Geom.UHStatic)
        v, t = GeomVertexWriter(data, "vertex"), GeomVertexWriter(data, "texcoord")
        for s in range(seg + 1):
            a = math.tau * s / seg
            for r, z, k in ((size[0], z1, 0.0), (size[1], z2, 1.0)):
                v.addData3(r * math.cos(a), r * math.sin(a), z)
                t.addData2(s / seg + i * 0.37, k)
        prim = GeomTristrips(Geom.UHStatic)
        prim.addNextVertices(2 * (seg + 1))
        geom = Geom(data)
        geom.addPrimitive(prim)
        node = GeomNode("tube")
        node.addGeom(geom)
        return NodePath(node)

    def _move_tornado(self):
        t = self.weather.t
        self.tornado.setPos(*self.weather.tornado, 0)
        c = self.weather.now["TORNADO"]
        for i, (ring, k, fast) in enumerate(self.rings):
            ring.setPos(*self._sway(k, t), 0)
            ring.setH(self.spin * fast * t * (1.3 - 0.6 * k) + 40 * i)
        self.dust.setH(self.spin * 0.7 * t)
        for node, p, q, r in self.skirt:
            life = (t * 0.7 + p) % 1.0
            a, far = math.tau * (q + 0.55 * t), c["BOTTOM"] * (0.7 + 2.8 * life * (0.5 + r))
            node.setPos(far * math.cos(a), far * math.sin(a), 0.05 + 0.16 * life)
            node.setScale(0.16 + 0.34 * life)
            node.setColor(0.52, 0.43, 0.32, 0.75 * math.sin(math.pi * life))
        for node, p, q, r in self.junk:
            k = (t * (0.16 + 0.12 * r) + p) % 1.0
            a, far = math.tau * (q + (1.1 - 0.4 * k) * t), self._funnel(c, k) * (1.05 + 0.5 * r)
            x, y = self._sway(k, t)
            node.setPosHpr(x + far * math.cos(a), y + far * math.sin(a), k * c["HEIGHT"], 500 * t * r, 300 * t, 0)

    @staticmethod
    def _sway(k, t):
        """높이 k에서 회오리가 휘청이는 정도."""
        return 0.11 * k * math.sin(1.7 * t + 3 * k), 0.11 * k * math.cos(1.3 * t + 4 * k)

    # ---- 운석 ----
    def _make_blast(self, c):
        """운석과 폭발에 쓰는 것을 모두 만들어 두고, _show_blast가 시간에 따라 움직인다."""
        rng, root = self.rng, self._keep(NodePath("blast"))
        root.setPos(c["SPOT"][0], c["SPOT"][1], 0)
        glowing = root.attachNewNode("glowing")
        glowing.setColorScaleOff(1)         # 스스로 빛난다
        glowing.setFogOff(1)
        b = self.blast = {"root": root, "fly": glowing.attachNewNode("fly"), "boom": glowing.attachNewNode("boom")}
        fly, boom = b["fly"], b["boom"]
        # 날아오는 돌과 꼬리
        rock = b["rock"] = self._puff(fly, _picture("rock", _rock(rng)))
        b["halo"] = self._puff(fly, self.soft, glow=True)
        b["halo"].setDepthTest(False)       # 번진 빛이 바닥에서 잘려 보이지 않게
        b["tail"] = [(self._puff(fly, self.smoke[i % 4], glow=i < 26), i / 70, *rng.normal(0, 1, 3)) for i in range(70)]
        # 버섯구름: 갓(도넛 모양으로 말리는 고리), 갓의 윗면, 기둥, 바닥의 먼지
        b["cap"] = [(self._puff(boom, self.smoke[i % 4]), *rng.random(4)) for i in range(84)]
        b["dome"] = [(self._puff(boom, self.smoke[i % 4]), *rng.random(4)) for i in range(26)]
        b["stem"] = [(self._puff(boom, self.smoke[i % 4]), *rng.random(4)) for i in range(44)]
        b["base"] = [(self._puff(boom, self.smoke[i % 4]), *rng.random(4)) for i in range(40)]
        b["fire"] = self._puff(boom, self.soft, glow=True)
        b["halo2"] = self._puff(boom, self.soft, glow=True)
        b["halo2"].setDepthTest(False)
        b["wave"] = [self._flat(boom, self.ring, z, glow=True) for z in (0.02, 0.16)]
        b["cloud_ring"] = self._flat(boom, self.ring, 0.9)
        # 구덩이
        b["crater"] = root.attachNewNode("crater")
        for tex, size, color, z in ((self.smoke[0], 2.9, (0.20, 0.15, 0.13, 0.85), 0.004), (self._hard(), 1.0, (0.05, 0.04, 0.04, 1), 0.006)):
            spot = self._flat(b["crater"], tex, z)
            spot.setScale(c["CRATER"] * size)
            spot.setColor(*color)
        b["embers"] = self._flat(b["crater"], self.soft, 0.008, glow=True)
        b["embers"].setScale(c["CRATER"] * 1.5)
        b["embers"].setColorScaleOff(1)
        # 재와 불씨
        ash = _cloud(GeomPoints, [(p, (0.30, 0.28, 0.27, 0.9)) for p in self._spots(c["ASH"])])
        sparks = _cloud(GeomPoints, [(p, (1.0, 0.50, 0.12, 1)) for p in self._spots(c["ASH"] // 4)])
        b["ash"] = []
        for cloud, speed, wind, size in ((ash, 0.22, (0.10, -0.12), 0.009), (sparks, 0.30, (0.18, -0.22), 0.007)):
            node = self._falling(cloud, speed, wind)
            self._sprites(node, size)
            b["ash"].append(node)
        b["ash"][1].setColorScaleOff(1)
        # 렌즈를 덮는 흰빛
        for name, cam in self.cameras.items():
            card = CardMaker("white")
            card.setFrameFullscreenQuad()
            node = self._keep(NodePath(card.generate()), cam)
            node.setPos(0, 0.05, 0)
            node.setScale(0.1)
            node.setFogOff(1)
            node.setColorScaleOff(1)
            node.setDepthTest(False)
            node.setBin("fixed", 95)
            node.hide(self.all)
            node.showThrough(self.robot_only if name != "main" else self.main_only)
            self.whites.append(node)

    def _show_blast(self, w):
        c, b, a = w.now["METEOR"], self.blast, w.blast
        falling, old = a < 0, max(0.0, a)
        glow = _grow(a + c["FALL_TIME"], 2.0) * 0.5 if falling else math.exp(-old / 5.0)
        self._brightness(0.0 if falling else 0.8 * math.exp(-old / 1.6), glow)
        for card in self.whites:
            card.setColor(1, 0.98, 0.93, w.flash)
            card.show() if w.flash > 0 else card.hide()
        b["fly"].show() if falling else b["fly"].hide()
        gone = min(1.0, max(0.0, (old - c["FADE_FROM"]) / (c["LOOP"] - c["FALL_TIME"] - c["FADE_FROM"] - 1.0)))
        b["boom"].hide() if falling or gone >= 1 else b["boom"].show()
        b["crater"].show() if w.t >= c["FALL_TIME"] else b["crater"].hide()
        b["embers"].setColor(1.0, 0.35, 0.08, 0.9 * math.exp(-old / 9.0) if not falling else 0.0)
        ash = 0.0 if falling else _grow(old - 4.0, 3.0) * (1 - gone)
        for node in b["ash"]:
            node.show() if ash > 0.01 else node.hide()
            node.setAlphaScale(ash)
        if falling:
            self._show_fall(c, b, 1 + a / c["FALL_TIME"], w.t)
        elif gone < 1:
            self._show_mushroom(c, b, old, gone)

    def _show_fall(self, c, b, k, t):
        """k = 0(나타남)~1(부딪힘). 가까워질수록 빨라진다."""
        k = k ** 1.35
        start = np.array(c["FROM"], dtype=float)
        at, back = start * (1 - k), start / np.linalg.norm(start)
        b["rock"].setPos(*at)
        size = c["SIZE"]
        b["rock"].setScale(size * 1.2)
        b["halo"].setPos(*at)
        b["halo"].setScale(size * (3.6 + 0.3 * math.sin(31 * t)))
        b["halo"].setColor(1.0, 0.55, 0.18, 0.85)
        long = min(3.4, float(np.linalg.norm(start)) * k + 0.3)
        for node, far, x, y, z in b["tail"]:
            spread = size * (0.16 + 0.42 * far)
            node.setPos(*(at + back * (long * far + 0.3 * size) + spread * np.array((x, y, z)) * 0.5))
            node.setScale(size * (1.15 + 1.3 * far))
            heat = 1 - 1.9 * far
            node.setColor(*(_heat(0.35 + 0.6 * heat) if heat > 0 else _mix(_heat(0.15), SMOKE, min(1, -heat))), (0.8 if heat > 0 else 0.55) * (1 - far) ** 0.6)

    def _show_mushroom(self, c, b, a, gone):
        """a = 부딪힌 뒤 지난 시간, gone = 흩어진 정도 0~1."""
        big, up = c["CLOUD_RADIUS"], c["CLOUD_HEIGHT"]
        high = 0.25 + (up - 0.25) * _grow(a, 3.4) + 0.25 * gone
        wide = big * (0.30 + 0.70 * _grow(a, 3.8)) * (1 + 0.35 * gone)
        tube, hot = wide * 0.40, math.exp(-a / 4.5)
        fade = (1 - gone) ** 1.3 * min(1.0, a / 0.15 + 0.2)

        def paint(node, heat, shade=1.0, alpha=1.0):
            heat = min(0.62, heat)      # 더 밝으면 그늘진 곳이 잿빛으로 보인다. 흰빛은 fire가 낸다
            color = _mix(SMOKE, _heat(heat), min(1.0, 3.0 * heat))
            node.setColor(*(min(1.0, v * shade) for v in color), alpha * fade)
        for node, p, q, r, s in b["cap"]:       # 위에서 바깥으로 넘어가 아래로 말려 들어간다
            roll, turn, inside = math.tau * p - (2.6 * _grow(a, 5.0) + 0.16 * a) * math.tau / 2, math.tau * q, 0.65 + 0.35 * r
            far = wide * 0.60 + tube * inside * math.cos(roll)
            node.setPos(far * math.cos(turn), far * math.sin(turn), high + tube * 0.85 * inside * math.sin(roll))
            node.setScale(tube * (1.15 + 0.55 * s))
            under = 0.5 - 0.5 * math.sin(roll)      # 아래쪽과 안쪽이 더 오래 뜨겁다
            paint(node, hot * (0.62 + 0.5 * under) + 0.10 * under * math.exp(-a / 10), 1.05 - 0.38 * under)
        for node, p, q, r, s in b["dome"]:
            far, turn = wide * 0.62 * math.sqrt(p), math.tau * q
            node.setPos(far * math.cos(turn), far * math.sin(turn), high + tube * (0.95 - 0.45 * p + 0.15 * r))
            node.setScale(tube * (1.3 + 0.5 * s))
            paint(node, hot * 0.75, 1.12)
        for node, p, q, r, s in b["stem"]:
            k = (p + 0.13 * a) % 1.0
            neck = big * (0.13 + 0.16 * (1 - k) ** 3 + 0.16 * k ** 4) * (0.6 + 0.4 * _grow(a, 2.0))
            turn = math.tau * (q + 0.05 * a)
            node.setPos(neck * r * math.cos(turn), neck * r * math.sin(turn), k * high)
            node.setScale(neck * (1.5 + 0.6 * s))
            paint(node, hot * (0.95 - 0.3 * k) + 0.12 * (1 - k) * math.exp(-a / 9), 0.92 - 0.12 * r, min(1.0, 8 * k + 0.2))
        for node, p, q, r, s in b["base"]:      # 충격파를 따라 바닥을 덮는 먼지
            far, turn = big * (0.25 + 1.25 * _grow(a, 2.4)) * (0.55 + 0.45 * r), math.tau * q
            node.setPos(far * math.cos(turn), far * math.sin(turn), 0.10 + 0.10 * p)
            node.setScale(big * (0.30 + 0.35 * s) * (0.6 + 0.5 * _grow(a, 3.0)))
            paint(node, hot * 0.45, 0.95, 0.75 * math.exp(-a / 14))
        ball = math.exp(-a / 1.1)
        b["fire"].setPos(0, 0, high * 0.8)
        b["fire"].setScale(big * (1.2 + 2.2 * _grow(a, 0.5)))
        b["fire"].setColor(1.0, 0.86, 0.55, min(1.0, 1.4 * ball))
        b["halo2"].setPos(0, 0, high)
        b["halo2"].setScale(big * 6.0)
        b["halo2"].setColor(1.0, 0.45, 0.14, 0.55 * hot)
        for i, node in enumerate(b["wave"]):
            far = c["WAVE_SPEED"] * max(0.0, a - 0.35 * i)
            node.setScale(max(0.01, 2 * far))
            node.setColor(1.0, 0.82, 0.60, (0.85, 0.45)[i] * max(0.0, 1 - far / c["WAVE_REACH"]))
        far = big * (0.6 + 1.7 * _grow(a, 1.2))
        b["cloud_ring"].setZ(high * 0.72)
        b["cloud_ring"].setScale(2 * far)
        b["cloud_ring"].setColor(1, 0.95, 0.90, 0.55 * max(0.0, 1 - a / 3.2))

    def _hard(self):
        if not hasattr(self, "hard"):
            self.hard = _picture("hard", _disc(power=0.35))
        return self.hard
