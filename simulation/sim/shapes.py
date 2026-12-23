"""3D 화면에 쓰는 기본 도형 (Panda3D). 단위 m, z가 위."""
import math

from panda3d.core import (Geom, GeomNode, GeomTriangles, GeomVertexData, GeomVertexFormat,
                          GeomVertexWriter, NodePath)


def _mesh(points, normals, triangles):
    data = GeomVertexData("mesh", GeomVertexFormat.getV3n3(), Geom.UHStatic)
    v, n = GeomVertexWriter(data, "vertex"), GeomVertexWriter(data, "normal")
    for p, q in zip(points, normals):
        v.addData3(*p)
        n.addData3(*q)
    prim = GeomTriangles(Geom.UHStatic)
    for t in triangles:
        prim.addVertices(*t)
    geom = Geom(data)
    geom.addPrimitive(prim)
    node = GeomNode("mesh")
    node.addGeom(geom)
    return NodePath(node)


def box(sx, sy, sz):
    """중심이 원점인 상자."""
    points, normals, tris = [], [], []
    for axis in range(3):
        for sign in (1, -1):
            n = [0, 0, 0]
            n[axis] = sign
            a, b = (axis + 1) % 3, (axis + 2) % 3
            base = len(points)
            for u, w in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                p = [0, 0, 0]
                p[axis], p[a], p[b] = sign, u * sign, w
                points.append((p[0] * sx / 2, p[1] * sy / 2, p[2] * sz / 2))
                normals.append(n)
            tris += [(base, base + 1, base + 2), (base, base + 2, base + 3)]
    return _mesh(points, normals, tris)


def prism(layers, width):
    """옆모습을 y 방향으로 폭 width만큼 늘린 입체. layers = 아래에서 위로 (z, x 최소, x 최대)."""
    h = width / 2
    points, normals, tris = [], [], []

    def quad(a, b, c, d):
        """바깥에서 볼 때 반시계 방향인 네 점."""
        u, v = [b[i] - a[i] for i in range(3)], [d[i] - a[i] for i in range(3)]
        n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        size = math.sqrt(sum(k * k for k in n)) or 1
        base = len(points)
        points.extend((a, b, c, d))
        normals.extend([tuple(k / size for k in n)] * 4)
        tris.extend([(base, base + 1, base + 2), (base, base + 2, base + 3)])

    for (z0, a0, b0), (z1, a1, b1) in zip(layers, layers[1:]):
        quad((a0, -h, z0), (b0, -h, z0), (b1, -h, z1), (a1, -h, z1))
        quad((b0, h, z0), (a0, h, z0), (a1, h, z1), (b1, h, z1))
        quad((b0, -h, z0), (b0, h, z0), (b1, h, z1), (b1, -h, z1))
        quad((a0, h, z0), (a0, -h, z0), (a1, -h, z1), (a1, h, z1))
    z, a, b = layers[-1]
    quad((a, -h, z), (b, -h, z), (b, h, z), (a, h, z))
    z, a, b = layers[0]
    quad((a, h, z), (b, h, z), (b, -h, z), (a, -h, z))
    return _mesh(points, normals, tris)


def lathe(profile, smooth=False, seg=28):
    """(반지름, z) 목록을 아래에서 위로 이어 z축 둘레로 돌린 모양."""
    points, normals, tris = [], [], []
    last = len(profile) - 1

    def normal(i, j):
        dr, dz = profile[j][0] - profile[i][0], profile[j][1] - profile[i][1]
        size = math.hypot(dr, dz) or 1
        return dz / size, -dr / size

    for i in range(last):
        ends = []
        for k in (i, i + 1):
            nr, nz = normal(max(k - 1, 0), min(k + 1, last)) if smooth else normal(i, i + 1)
            ends.append((*profile[k], nr, nz))
        base = len(points)
        for r, z, nr, nz in ends:
            for s in range(seg + 1):
                c, d = math.cos(2 * math.pi * s / seg), math.sin(2 * math.pi * s / seg)
                points.append((r * c, r * d, z))
                normals.append((nr * c, nr * d, nz))
        for s in range(seg):
            a, b = base + s, base + s + seg + 1
            tris += [(a, a + 1, b + 1), (a, b + 1, b)]
    return _mesh(points, normals, tris)


def cylinder(r, h):
    """중심이 원점이고 z축 방향인 원기둥."""
    return lathe([(0, -h / 2), (r, -h / 2), (r, h / 2), (0, h / 2)])


def ball(r, start=-90, rings=10):
    """공. start=0이면 위쪽 반구."""
    angles = [math.radians(start + (90 - start) * i / rings) for i in range(rings + 1)]
    return lathe([(r * math.cos(a), r * math.sin(a)) for a in angles], smooth=True)


def ring(r1, r2):
    """바닥에 놓는 고리."""
    return lathe([(r2, 0), (r1, 0)], seg=40)


def polygon(points):
    """바닥에 놓는 볼록 다각형. points = [(x, y), ...]"""
    return _mesh([(x, y, 0) for x, y in points], [(0, 0, 1)] * len(points),
                 [(0, i, i + 1) for i in range(1, len(points) - 1)])


def sector(half, reach=1.0, seg=24):
    """바닥에 놓는 부채꼴. +x 방향으로 좌우 half(rad)씩."""
    points = [(0, 0, 0)]
    for i in range(seg + 1):
        a = -half + 2 * half * i / seg
        points.append((reach * math.cos(a), reach * math.sin(a), 0))
    return _mesh(points, [(0, 0, 1)] * len(points), [(0, i, i + 1) for i in range(1, seg + 1)])
