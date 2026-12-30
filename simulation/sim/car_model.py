"""1차로로 다가오는 차량 모형 (Panda3D): 사진을 붙인 상자와 3D 승용차. 원점 = 앞 범퍼 가운데의 바닥, +x = 달리는 방향."""
import math
from pathlib import Path

from panda3d.core import CardMaker, Filename, NodePath, SamplerState

from sim import shapes

PHOTOS = Path(__file__).resolve().parent / "vehicle"
PAINT, GLASS = (0.10, 0.25, 0.62, 1), (0.07, 0.09, 0.12, 1)
BLACK, TRIM, CHROME = (0.03, 0.03, 0.035, 1), (0.10, 0.10, 0.11, 1), (0.72, 0.74, 0.77, 1)
LAMP, TAIL, PLATE = (0.97, 0.98, 1.0, 1), (0.75, 0.04, 0.04, 1), (0.95, 0.95, 0.92, 1)
# 앞에서 뒤로 (길이 비율, 폭의 절반 비율, 바닥에서의 아래 / 위 높이 비율)
BODY = ((0.000, 0.36, 0.20, 0.38), (0.012, 0.43, 0.15, 0.44), (0.045, 0.475, 0.12, 0.49), (0.10, 0.50, 0.11, 0.53),
        (0.25, 0.50, 0.11, 0.60), (0.50, 0.50, 0.11, 0.62), (0.80, 0.50, 0.11, 0.63), (0.93, 0.48, 0.12, 0.62),
        (0.985, 0.44, 0.16, 0.58), (1.00, 0.38, 0.22, 0.50))
CABIN = ((0.23, 0.45, 0.58), (0.40, 0.36, 0.97), (0.70, 0.36, 0.98), (0.87, 0.44, 0.61))     # 유리의 옆모습


def _loft(rings):
    """점의 수가 같은 단면들을 이어 만든 입체. 단면은 앞에서 볼 때 반시계 방향."""
    n, points, normals, tris = len(rings[0]), [], [], []
    for a, b in zip(rings, rings[1:]):
        for i in range(n):
            quad = a[i], b[i], b[(i + 1) % n], a[(i + 1) % n]
            u, v = [quad[2][k] - quad[0][k] for k in range(3)], [quad[3][k] - quad[1][k] for k in range(3)]
            m = u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]
            size = math.sqrt(sum(k * k for k in m)) or 1
            base = len(points)
            points += quad
            normals += [tuple(k / size for k in m)] * 4
            tris += [(base, base + 1, base + 2), (base, base + 2, base + 3)]
    for ring, sign in ((rings[0], 1), (rings[-1], -1)):
        base = len(points)
        points += ring
        normals += [(sign, 0, 0)] * n
        tris += [(base, base + i, base + i + 1) if sign > 0 else (base, base + i + 1, base + i) for i in range(1, n - 1)]
    return shapes._mesh(points, normals, tris)


def _section(x, half, low, high, corner=0.28):
    """모서리를 둥글린 네모 단면."""
    r, out = corner * (high - low), []
    for cy, cz, start in ((half - r, high - r, 0), (-half + r, high - r, 90), (-half + r, low + r, 180), (half - r, low + r, 270)):
        for k in range(5):
            a = math.radians(start + 22.5 * k)
            out.append((x, cy + r * math.cos(a), cz + r * math.sin(a)))
    return out


def build_box(size, parent, loader):
    """앞면과 양 옆면에 인쇄한 사진을 붙인 상자. 윗면과 뒷면은 사진이 없어 회색이다."""
    length, width, height = size
    car = parent.attachNewNode("vehicle")
    inner = shapes.box(length - 0.001, width - 0.001, height - 0.0005)
    inner.reparentTo(car)
    inner.setPos(-length / 2, 0, height / 2)
    inner.setColor(0.42, 0.44, 0.48, 1)
    # 사진: (폭, 왼쪽 아래 모서리 x, y, 방향)
    for name, w, x, y, h in (("front", width, 0, -width / 2, 90), ("right", length, -length, -width / 2, 0),
                             ("left", length, 0, width / 2, 180)):
        texture = loader.loadTexture(Filename.fromOsSpecific(str(PHOTOS / f"{name}.jpg")))
        texture.setMinfilter(SamplerState.FT_linear_mipmap_linear)
        texture.setAnisotropicDegree(8)
        texture.setWrapU(SamplerState.WM_clamp)
        texture.setWrapV(SamplerState.WM_clamp)
        maker = CardMaker(name)
        maker.setFrame(0, w, 0, height)
        face = car.attachNewNode(maker.generate())
        face.setTexture(texture)
        face.setPos(x, y, 0)
        face.setH(h)
        face.setLightOff()
        face.setShaderOff()
    return car


def build(size, parent, paint=PAINT):
    """size = (길이, 폭, 높이) m."""
    length, width, height = size
    car = parent.attachNewNode("vehicle")

    def add(node, color, x, y, z, scale=None):
        node.reparentTo(car)
        node.setColor(*color)
        node.setPos(-x * length, y * width, z * height)
        if scale:
            node.setScale(*scale)
        return node

    add(_loft([_section(-x * length, w * width, a * height, b * height) for x, w, a, b in BODY]), paint, 0, 0, 0)
    glass = []
    for x, w, z in CABIN:
        glass.append([(-x * length, w * width, z * height), (-x * length, -w * width, z * height),
                      (-x * length, -0.45 * width, 0.55 * height), (-x * length, 0.45 * width, 0.55 * height)])
    add(_loft(glass), GLASS, 0, 0, 0)
    (_, _, _), (x1, w, z), (x2, _, _), (_, _, _) = CABIN
    add(shapes.box((x2 - x1 + 0.03) * length, (2 * w + 0.02) * width, 0.035 * height), paint, (x1 + x2) / 2, 0, z + 0.005)
    for sy in (1, -1):
        for a, b, thick in ((CABIN[0], CABIN[1], 0.012), (CABIN[2], CABIN[3], 0.02)):   # 앞뒤 유리 옆의 기둥
            pa = (-a[0] * length, sy * a[1] * width, a[2] * height)
            pb = (-b[0] * length, sy * b[1] * width, b[2] * height)
            bar = shapes.box(1, 1, 1)
            add(bar, paint, 0, 0, 0)
            bar.setPos(*((p + q) / 2 for p, q in zip(pa, pb)))
            bar.lookAt(car, *pb)
            bar.setScale(thick * length, math.dist(pa, pb), thick * length)
        add(shapes.box(0.012 * length, 0.012 * width, 0.40 * height), paint, 0.56, sy * 0.405, 0.78).setP(sy * 11)
        add(shapes.ball(1), LAMP, 0.028, sy * 0.355, 0.415, (0.022 * length, 0.095 * width, 0.055 * height))
        add(shapes.ball(1), TAIL, 0.985, sy * 0.36, 0.50, (0.02 * length, 0.09 * width, 0.06 * height))
        add(shapes.ball(1), paint, 0.29, sy * 0.545, 0.66, (0.022 * length, 0.055 * width, 0.05 * height))
        for x in (0.185, 0.80):
            r = 0.215 * height
            for color, radius, out in ((BLACK, r * 1.16, 0.4985), (TRIM, r, 0.503), (CHROME, r * 0.62, 0.508)):
                wheel = add(shapes.cylinder(radius, 0.13 * width), color, x, sy * (out - 0.065), 0)
                wheel.setZ(r)
                wheel.setP(90)
    add(shapes.box(0.012 * length, 0.42 * width, 0.085 * height), BLACK, 0.004, 0, 0.35)
    add(shapes.box(0.014 * length, 0.44 * width, 0.012 * height), CHROME, 0.003, 0, 0.395)
    add(shapes.box(0.014 * length, 0.60 * width, 0.055 * height), BLACK, 0.008, 0, 0.225)
    for x in (0.0, 1.0):
        add(shapes.box(0.008 * length, 0.24 * width, 0.05 * height), PLATE, x, 0, 0.285 if x == 0 else 0.40)
    return NodePath(car)
