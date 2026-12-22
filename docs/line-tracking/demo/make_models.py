# 김주형 : 시각화용 3D 모델 (블렌더 스크립트)

# make_models.py — 라즈봇, 작업자, 차량, 라바콘, 자재를 블렌더로 만들어 models.json (웹페이지용) 과 models.blend 로 저장한다.
#
# 실행:  blender -b --factory-startup -P make_models.py        그다음 make_demo.py 를 다시 실행
# 단위 m, 앞 = +x, 왼쪽 = +y, 위 = +z. 작업자와 차량은 1:6 축소 크기

import base64
import json
import math
import os
import random
import struct

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
bpy.ops.wm.read_factory_settings(use_empty=True)
MATS, GROUPS = {}, {}
cur = None                                   # 지금 만드는 묶음 이름


def mat(color, gloss=0.2):
    """색(#rrggbb)과 광택(0 무광 ~ 1 유광). 광택은 웹페이지 셰이더에서도 쓴다."""
    key = (color, gloss)
    if key not in MATS:
        m = bpy.data.materials.new(f"{color}_{gloss}")
        rgb = [int(color[i:i + 2], 16) / 255 for i in (1, 3, 5)]
        m.diffuse_color = (*[c ** 2.2 for c in rgb], 1)
        m.use_nodes = True
        b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        b.inputs["Base Color"].default_value = m.diffuse_color
        b.inputs["Roughness"].default_value = 0.85 - 0.65 * gloss
        m["rgb"], m["gloss"] = rgb, gloss
        MATS[key] = m
    return MATS[key]


def group(name):
    global cur
    cur = name
    GROUPS[name] = []


def finish(o, material, bevel=0.0, seg=2, angle=40, sub=0):
    if material:
        o.data.materials.clear()
        o.data.materials.append(material)
    if sub:
        m = o.modifiers.new("sub", "SUBSURF")
        m.levels = m.render_levels = sub
    if bevel:
        m = o.modifiers.new("bevel", "BEVEL")
        m.width, m.segments, m.limit_method, m.angle_limit = bevel, seg, "ANGLE", math.radians(30)
    for p in o.data.polygons:
        p.use_smooth = True
    if not sub:
        o.data.set_sharp_from_angle(angle=math.radians(angle))
    GROUPS[cur].append(o)
    return o


def xform(o, loc=(0, 0, 0), rot=(0, 0, 0), m=None):
    o.matrix_world = (m or Matrix()) @ Matrix.LocRotScale(Vector(loc), __import__("mathutils").Euler([math.radians(r) for r in rot]), None)
    return o


def box(loc, size, material, bevel=0.0015, rot=(0, 0, 0), seg=2, m=None, sub=0):
    bpy.ops.mesh.primitive_cube_add(size=1)
    o = bpy.context.object
    for v in o.data.vertices:
        v.co = Vector([v.co[i] * size[i] for i in range(3)])
    return finish(xform(o, loc, rot, m), material, bevel, seg, sub=sub)


def cyl(loc, r, h, material, bevel=0.0006, rot=(0, 0, 0), r2=None, n=32, m=None):
    bpy.ops.mesh.primitive_cone_add(vertices=n, radius1=r, radius2=r if r2 is None else r2, depth=h)
    return finish(xform(bpy.context.object, loc, rot, m), material, bevel)


def ball(loc, r, material, scale=(1, 1, 1), rot=(0, 0, 0), n=28, cut=None):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=n, ring_count=n // 2, radius=r)
    o = bpy.context.object
    if cut is not None:                      # 아래쪽을 잘라 돔으로
        import bmesh
        b = bmesh.new(); b.from_mesh(o.data)
        bmesh.ops.bisect_plane(b, geom=b.verts[:] + b.edges[:] + b.faces[:], plane_co=(0, 0, cut * r), plane_no=(0, 0, 1), clear_inner=True)
        b.to_mesh(o.data); b.free()
    for v in o.data.vertices:
        v.co = Vector([v.co[i] * scale[i] for i in range(3)])
    return finish(xform(o, loc, rot), material, angle=60)


def lathe(profile, material, n=40, loc=(0, 0, 0), rot=(0, 0, 0), m=None):
    """[(반지름, 높이)] 를 z축으로 돌린 모양."""
    v, f, k = [], [], len(profile)
    for i in range(n):
        a = 2 * math.pi * i / n
        v += [(r * math.cos(a), r * math.sin(a), z) for r, z in profile]
        f += [(i * k + j, ((i + 1) % n) * k + j, ((i + 1) % n) * k + j + 1, i * k + j + 1) for j in range(k - 1)]
    me = bpy.data.meshes.new("lathe"); me.from_pydata(v, [], f); me.validate()
    o = bpy.data.objects.new("lathe", me); bpy.context.collection.objects.link(o)
    return finish(xform(o, loc, rot, m), material, angle=35)


def tube(points, r, material, n=8):
    """부드러운 전선·팔다리."""
    c = bpy.data.curves.new("tube", "CURVE"); c.dimensions = "3D"; c.bevel_depth = r; c.bevel_resolution = n // 4 + 1; c.use_fill_caps = True
    s = c.splines.new("BEZIER"); s.bezier_points.add(len(points) - 1); s.resolution_u = 8
    for p, q in zip(s.bezier_points, points):
        p.co, p.handle_left_type, p.handle_right_type = q, "AUTO", "AUTO"
    o = bpy.data.objects.new("tube", c); bpy.context.collection.objects.link(o)
    o.data.materials.append(material); GROUPS[cur].append(o)
    return o


def prism(profile, width, material, bevel=0.004, taper=1.0, seg=3, y0=0.0):
    """x-z 단면을 y 방향으로 늘린 모양. taper: 위쪽 폭 비율."""
    zs = [z for _, z in profile]; lo, hi = min(zs), max(zs); n = len(profile)
    w = lambda z: width / 2 * (1 - (1 - taper) * (z - lo) / (hi - lo))
    v = [(x, y0 + s * w(z), z) for s in (-1, 1) for x, z in profile]
    f = [tuple(range(n))[::-1], tuple(range(n, 2 * n))] + [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    me = bpy.data.meshes.new("prism"); me.from_pydata(v, [], [list(q)[::-1] for q in f]); me.validate()
    o = bpy.data.objects.new("prism", me); bpy.context.collection.objects.link(o)
    import bmesh
    b = bmesh.new(); b.from_mesh(me); bmesh.ops.recalc_face_normals(b, faces=b.faces); b.to_mesh(me); b.free()
    return finish(o, material, bevel, seg)


# ---------------------------------------------------------------- 라즈봇 V2 (약 24 x 17 cm)
BLACK, DARK, METAL = mat("#30363b", .45), mat("#1b1f22", .3), mat("#c4cace", .8)
GOLD, PCB, PCB2 = mat("#c9a03a", .8), mat("#1d7f49", .45), mat("#16324a", .45)
YEL, WHITE, LENS = mat("#f4b400", .45), mat("#e9ecee", .4), mat("#0a1420", 1.0)


def robot():
    group("robot")
    box((0, 0, .038), (.212, .1, .004), BLACK, .0012)                                      # 섀시: 바닥판과 꺾인 옆판
    for s in (1, -1):
        box((0, s * .0495, .0535), (.2, .003, .031), BLACK, .0012)
        for x in (-.032, 0, .032):
            box((x, s * .0512, .056), (.02, .0012, .007), DARK, .0004)                       # 옆판 구멍
        for x in (-.075, .075):                                                              # 노란 TT 모터
            box((x * .84, s * .036, .0325), (.062, .019, .021), YEL, .002)
            cyl((x, s * .05, .0325), .0045, .02, WHITE, rot=(90, 0, 0), n=16)
        for x in (-.09, .09):
            cyl((x, s * .043, .07), .0028, .003, METAL, n=12)
    for s in (1, -1):
        box((s * .1035, 0, .0535), (.003, .1, .031), BLACK, .0012)
    box((-.045, 0, .055), (.085, .062, .024), mat("#23303f", .35), .003)                     # 배터리
    box((0, 0, .0705), (.194, .102, .0022), PCB2, .0006)                                     # 확장보드
    random.seed(4)
    for _ in range(26):                                                                      # 확장보드 위 부품
        x, y = random.uniform(-.09, .09), random.choice([-1, 1]) * random.uniform(.034, .046)
        a, b = random.uniform(.003, .008), random.uniform(.003, .006)
        box((x, y, .0728), (a, b, .0026), random.choice([DARK, DARK, METAL, mat("#b58b3a", .5)]), .0003, seg=1)
    for x in (-.066, .02):
        for y in (-.0245, .0245):
            cyl((x, y, .0795), .0026, .0165, GOLD, n=12)                                     # 황동 기둥
            cyl((x, y, .0975), .0026, .0125, GOLD, n=12)
    box((-.0235, 0, .0885), (.086, .056, .0016), PCB, .0008)                                 # 라즈베리파이 5
    for y, h, d in ((-.018, .0155, .0145), (.001, .0155, .0145), (.019, .0135, .0155)):       # USB, 랜 단자
        box((-.0585, y, .0893 + h / 2), (.018, d, h), METAL, .0008)
        box((-.0678, y, .0893 + h / 2), (.0006, d * .76, h * .72), DARK, 0)
    box((-.004, -.002, .0905), (.017, .017, .0024), METAL, .0005)
    box((-.018, .0245, .0922), (.05, .005, .0062), DARK, .0004)                              # GPIO 헤더
    box((-.012, 0, .1045), (.064, .055, .0016), PCB, .0008)                                  # AI HAT+
    box((-.006, -.004, .1062), (.019, .019, .0022), METAL, .0005); box((-.006, -.004, .1075), (.012, .012, .0006), DARK, .0002)
    for x, y in ((.012, .016), (-.03, -.016), (.013, -.017), (-.03, .008)):
        box((x, y, .1062), (.007, .005, .002), DARK, .0003, seg=1)
    # 앞: 초음파 센서, 라이트바
    box((.1085, 0, .066), (.0018, .046, .021), mat("#1f5fae", .45), .0008)
    for s in (1, -1):
        cyl((.1155, s * .0135, .066), .0083, .0125, METAL, rot=(0, 90, 0))
        cyl((.1219, s * .0135, .066), .0069, .0006, mat("#4a5156", .3), 0, rot=(0, 90, 0))
        cyl((.1222, s * .0135, .066), .003, .0008, METAL, 0, rot=(0, 90, 0))
    box((.1075, 0, .0465), (.004, .086, .008), mat("#e8edf0", .6), .0012)
    # 전방 카메라: 팬·틸트 서보 위
    SERVO = mat("#2467b5", .5)
    box((.0735, 0, .083), (.023, .0125, .0225), SERVO, .0012); cyl((.0765, 0, .0955), .0055, .004, WHITE)
    box((.0765, 0, .0985), (.018, .026, .0022), BLACK, .0008)
    for s in (1, -1):
        box((.0765, s * .0135, .1085), (.014, .0018, .0215), BLACK, .0008)
        cyl((.0765, s * .0148, .1115), .0035, .0014, METAL, n=16, rot=(90, 0, 0))
    camera(.0835, 0)
    # 후방 카메라: 고정 기둥
    box((-.086, 0, .0885), (.006, .016, .034), BLACK, .001); camera(-.0885, 180)
    # OLED, 안테나, 전선
    box((-.064, -.037, .0755), (.014, .024, .003), DARK, .0006, rot=(0, -18, 0)); box((-.0648, -.037, .0772), (.0095, .019, .0004), mat("#5fc8ff", .9), 0, rot=(0, -18, 0))
    tube([(.066, .004, .073), (.058, .03, .084), (.036, .037, .09), (.012, .0265, .0955)], .0011, mat("#c4322b", .3))
    tube([(.066, .0, .073), (.056, .026, .079), (.034, .0395, .083), (.004, .0265, .0955)], .0011, DARK)
    tube([(.108, -.012, .056), (.09, -.034, .078), (.05, -.041, .078), (.03, -.036, .074)], .0011, mat("#e8c61f", .3))
    tube([(-.09, .004, .104), (-.078, .024, .112), (-.066, .0215, .108), (-.066, .019, .1015)], .0014, DARK)


def camera(x, turn):
    m = Matrix.Translation((x, 0, .1115)) @ Matrix.Rotation(math.radians(turn), 4, "Z")
    box((0, 0, 0), (.0135, .024, .0225), DARK, .0025, m=m)
    cyl((.0085, 0, 0), .0082, .007, BLACK, .0008, (0, 90, 0), m=m); cyl((.0124, 0, 0), .0066, .0016, METAL, .0004, (0, 90, 0), m=m)
    cyl((.0128, 0, 0), .0052, .0012, LENS, .0004, (0, 90, 0), m=m); box((.0069, .008, .0085), (.0005, .003, .0018), mat("#58e07c", .8), 0, m=m)


def wheel(name, hand):
    """메카넘 휠: 바퀴살 허브와 45° 배럴 롤러 9개. 축 = y."""
    group(name)
    RIM, RUB = mat("#f0b81a", .4), mat("#25292c", .12)
    for s in (1, -1):
        lathe([(.0075, -.0012), (.0215, -.0012), (.0225, 0), (.0215, .0012), (.0075, .0012)], RIM, 36, (0, s * .0125, 0), (90, 0, 0))
        for i in range(9):
            a = 2 * math.pi * i / 9
            cyl((.0125 * math.cos(a), s * .0139, .0125 * math.sin(a)), .0026, .0006, RUB, 0, (90, 0, 0), n=14)
    cyl((0, 0, 0), .0085, .031, RIM, .0012, (90, 0, 0)); cyl((0, 0, 0), .0038, .0325, METAL, .0004, (90, 0, 0), n=6)
    cyl((0, 0, 0), .0155, .02, mat("#c99410", .3), .0006, (90, 0, 0))
    prof = [(.0035, -.0168), (.0058, -.0162)] + [(.0082 - .0024 * (t / 5) ** 2, .0162 * t / 5) for t in range(-4, 5)] + [(.0058, .0162), (.0035, .0168)]
    for i in range(9):
        a = 2 * math.pi * i / 9
        R = Matrix.Rotation(-a, 4, "Y") @ Matrix.Translation((.0243, 0, 0)) @ Matrix.Rotation(hand * math.radians(45), 4, "X") @ Matrix.Rotation(math.radians(90), 4, "X")
        lathe(prof, RUB, 14, m=R)


# ---------------------------------------------------------------- 작업자 (키 29 cm = 1.75 m)
SKIN, VEST, REF = mat("#dca57f", .25), mat("#ee5f14", .15), mat("#eef04a", .55)
NAVY, HAT, BOOT = mat("#27364f", .12), mat("#ffc814", .65), mat("#4d3220", .3)


def worker():
    group("body")
    lathe([(0, .108), (.023, .109), (.0275, .116), (.0268, .128), (.0245, .137)], NAVY, 32)                      # 골반
    torso = [(.0245, .128), (.0262, .137), (.0278, .152), (.0305, .17), (.0325, .186), (.031, .197), (.0225, .2055), (.0125, .2095), (.0, .21)]
    lathe(torso, VEST, 36)
    for r, z in ((.0278, .1395), (.0302, .1615)):                                                               # 반사띠
        lathe([(r - .0008, z - .0042), (r + .0011, z - .004), (r + .0016, z + .004), (r - .0004, z + .0043)], REF, 36)
    for o in GROUPS[cur]:                                                                                       # 앞뒤로 납작하게
        o.matrix_world = Matrix.Scale(.72, 4, (1, 0, 0)) @ Matrix.Scale(1.18, 4, (0, 1, 0))
    for s in (1, -1):                                                                                           # 어깨띠
        tube([(.0205, s * .016, .164), (.0232, s * .0168, .184), (.0165, s * .0162, .203), (0, s * .0158, .2085), (-.0165, s * .0162, .203), (-.0232, s * .0168, .184), (-.0205, s * .016, .164)], .0033, REF)
    box((.0222, 0, .172), (.0014, .0016, .058), mat("#8a8f93", .7), .0004)
    cyl((.0, 0, .2125), .0098, .014, SKIN)
    ball((.0015, 0, .2345), .02, SKIN, (.98, .9, 1.12)); ball((.021, 0, .2325), .0036, SKIN, (1, .8, 1))
    for s in (1, -1):
        ball((0, s * .0182, .233), .0046, SKIN, (.8, .5, 1.1)); ball((.0184, s * .0066, .238), .0021, mat("#1b1b1d", .9))
    tube([(.0186, -.0055, .2235), (.0202, 0, .2222), (.0186, .0055, .2235)], .0008, mat("#9c5a45", .1))
    ball((-.001, 0, .2415), .0262, HAT, (1.06, .96, .98), cut=.02)                                               # 안전모
    lathe([(.0245, .2405), (.0305, .2398), (.0312, .2408), (.0305, .2418), (.0245, .2432)], HAT, 40)
    o = lathe([(.018, .24), (.0385, .2375), (.0392, .2385), (.0385, .2395), (.018, .2435)], HAT, 40)             # 앞챙
    o.matrix_world = Matrix.Translation((.004, 0, .0012)) @ Matrix.Scale(.8, 4, (0, 1, 0))
    tube([(.0245, 0, .2505), (.0145, 0, .2655), (-.001, 0, .2692), (-.0165, 0, .2655), (-.0265, 0, .2505)], .0026, HAT)

    group("leg")                                                                                                # 원점 = 고관절
    tube([(0, 0, .004), (.001, 0, -.028), (.0025, 0, -.056)], .0155, NAVY); tube([(.0025, 0, -.052), (.0, 0, -.078), (-.0015, 0, -.099)], .0128, NAVY)
    lathe([(.0, -.0935), (.0142, -.0935), (.015, -.0965), (.0142, -.0995), (0, -.0995)], NAVY, 24)
    tube([(-.0015, 0, -.096), (-.0015, 0, -.109)], .0118, BOOT); ball((.0085, 0, -.1115), .0135, BOOT, (1.75, .98, .72)); box((.0065, 0, -.1186), (.046, .0265, .0052), mat("#241a14", .1), .002)

    group("arm")                                                                                                # 원점 = 어깨, 늘어뜨린 팔
    ball((0, 0, -.001), .0132, VEST); tube([(0, 0, -.001), (-.0012, .001, -.022), (.0, .002, -.043)], .0102, VEST)
    tube([(.0, .002, -.041), (.004, .0015, -.058), (.0095, 0, -.075)], .0084, VEST); lathe([(.0084, -.004), (.0094, -.004), (.0094, .004), (.0084, .004)], REF, 20, (.0002, .0015, -.045))
    ball((.0115, 0, -.0825), .0088, mat("#8f7a55", .15), (.95, .75, 1.15))

    group("armc")                                                                                               # 자재를 든 팔
    ball((0, 0, -.001), .0132, VEST); tube([(0, 0, -.001), (-.002, .001, -.022), (.001, .0015, -.044)], .0102, VEST)
    tube([(.0, .0015, -.042), (.018, .003, -.056), (.047, .0055, -.071)], .0084, VEST); ball((.0555, .0055, -.076), .009, mat("#8f7a55", .15), (1.25, .7, .95))

    group("load")
    CARD = mat("#b98650", .08)
    box((0, 0, 0), (.086, .136, .07), CARD, .0016); box((0, 0, .0353), (.0865, .02, .0006), mat("#dcb98a", .5), 0); box((.0, 0, 0), (.0868, .02, .05), mat("#dcb98a", .5), .0004)
    for s in (1, -1):
        box((0, s * .034, .0354), (.084, .064, .0008), mat("#c39159", .08), .0002)
    box((-.0434, .038, -.006), (.0006, .03, .022), mat("#efe9dc", .1), 0)


# ---------------------------------------------------------------- 차량 (1:6 승용차), 라바콘
def car():
    group("car")
    PAINT, GLASS, TRIM = mat("#7d95a8", .9), mat("#141c23", 1.0), mat("#1d2124", .25)
    L = .375
    lower = [(-L, .045), (L - .01, .04), (L, .058), (L - .003, .094), (L - .028, .112), (L - .12, .128), (.145, .134), (-.225, .138), (-L + .055, .137), (-L + .008, .126), (-L - .002, .09)]
    b = prism(lower, .3, PAINT, .011, .94, 4)
    for x in (-.232, .235):                                                                                    # 바퀴 자리 파내기
        for s in (1, -1):
            bpy.ops.mesh.primitive_cylinder_add(vertices=48, radius=.061, depth=.09, location=(x, s * .15, .052), rotation=(math.pi / 2, 0, 0))
            c = bpy.context.object; c.hide_render = True
            m = b.modifiers.new("arch", "BOOLEAN"); m.object, m.operation, m.solver = c, "DIFFERENCE", "EXACT"
            c["cutter"] = True
    prism([(.148, .131), (-.255, .135), (-.17, .197), (-.13, .207), (.0, .209), (.045, .2)], .268, GLASS, .01, .8, 4)   # 유리
    prism([(.052, .199), (.018, .2095), (-.135, .2085), (-.178, .1965), (-.15, .2035), (.02, .2055)], .222, PAINT, .003, .97, 2)
    for s in (1, -1):
        for a, b2 in (((.15, .1345), (.044, .204)), ((-.045, .137), (-.05, .208)), ((-.252, .139), (-.166, .2015))):   # 기둥
            tube([(a[0], s * .1335, a[1]), ((a[0] + b2[0]) / 2, s * .1225, (a[1] + b2[1]) / 2), (b2[0], s * .108, b2[1])], .0045, PAINT)
        ball((.118, s * .155, .15), .017, PAINT, (.75, 1, .62)); box((.0, s * .1505, .062), (.33, .006, .012), TRIM, .003)
        for x in (.045, -.1):
            box((x, s * .1465, .115), (.026, .004, .005), PAINT, .002)
        box((L - .017, s * .104, .0975), (.03, .062, .015), mat("#f4f8fb", 1.0), .005, rot=(0, 22, s * 14)); box((-L + .004, s * .108, .112), (.014, .062, .018), mat("#c4231b", .9), .004)
    box((L - .001, 0, .078), (.008, .14, .022), TRIM, .004); box((L - .002, 0, .05), (.012, .24, .012), TRIM, .003); box((-L, 0, .062), (.01, .23, .02), TRIM, .004)
    for x, r in ((L + .003, 0), (-L - .003, 0)):
        box((x, 0, .062 if x > 0 else .09), (.002, .062, .014), mat("#f3f3ee", .3), .0006)
    for x in (-.232, .235):
        for s in (1, -1):
            lathe([(.034, -.017), (.047, -.0165), (.0515, -.012), (.052, 0), (.0515, .012), (.047, .0165), (.034, .017)], mat("#1a1c1e", .12), 44, (x, s * .131, .052), (90, 0, 0))
            cyl((x, s * .131, .052), .0355, .026, mat("#3a4045", .4), .001, (90, 0, 0), n=40)
            for i in range(5):
                a = math.radians(72 * i)
                box((x + .018 * math.cos(a), s * .1455, .052 + .018 * math.sin(a)), (.034, .004, .0095), mat("#c9ced2", .9), .0015, rot=(0, -72 * i, 0))
            cyl((x, s * .1465, .052), .008, .005, mat("#c9ced2", .9), .001, (90, 0, 0), n=20)


def cone():
    group("cone")
    OR = mat("#f04e12", .35)
    box((0, 0, .004), (.078, .078, .008), mat("#23272a", .15), .003)
    lathe([(.0315, .0078), (.0285, .0105), (.0225, .042)], OR); lathe([(.0232, .042), (.0184, .067), (.0177, .067)], mat("#f6f6f2", .5)); lathe([(.0181, .067), (.0157, .08)], OR)
    lathe([(.0163, .08), (.0132, .097), (.0126, .097)], mat("#f6f6f2", .5)); lathe([(.0129, .097), (.0074, .126), (.0062, .1285), (.0045, .1285), (.0045, .12)], OR)


robot(); wheel("wl", -1); wheel("wr", 1)          # 위에서 봤을 때 롤러가 X자
group("lamp"); box((.036, 0, .1105), (.012, .062, .0085), mat("#ffffff", .3), .0025)
worker(); car(); cone()


# ---------------------------------------------------------------- 내보내기: 삼각형 + 법선 + 색 + 광택, 틈새는 어둡게(AO)
def export(name):
    dg = bpy.context.evaluated_depsgraph_get()
    tris, V, F = [], [], []
    for o in GROUPS[name]:
        e = o.evaluated_get(dg); me = e.to_mesh(); me.calc_loop_triangles()
        M = o.matrix_world; N = M.to_3x3().inverted().transposed(); flip = M.determinant() < 0; base = len(V)
        V += [M @ v.co for v in me.vertices]
        nor = me.corner_normals
        for t in me.loop_triangles:
            m = o.material_slots[t.material_index].material if o.material_slots else None
            idx, loops = list(t.vertices), list(t.loops)
            if flip:
                idx.reverse(); loops.reverse()
            F.append([base + i for i in idx])
            tris.append([(V[base + i], (N @ nor[l].vector).normalized(), m) for i, l in zip(idx, loops)])
        e.to_mesh_clear()
    bvh = BVHTree.FromPolygons(V, F); rnd = random.Random(1)
    dirs = [Vector((math.cos(a) * math.sqrt(1 - z * z), math.sin(a) * math.sqrt(1 - z * z), z)) for z, a in [((i + .5) / 20, i * 2.39996) for i in range(20)]]
    reach = {"car": .09, "robot": .035, "wl": .02, "wr": .02}.get(name, .03)
    cache, out, order, ids = {}, bytearray(), {}, []
    scale = max(max(abs(c) for c in v) for v in V)
    def ao(p, n):
        k = (tuple(round(c, 5) for c in p), tuple(round(c, 1) for c in n))
        if k not in cache:
            q = n.to_track_quat("Z", "Y"); hit = sum((1 - (h[3] / reach)) for d in dirs for h in [bvh.ray_cast(p + n * .0004, q @ d, reach)] if h[0])
            cache[k] = 1 - .8 * hit / len(dirs)
        return cache[k]
    for t in tris:
        for p, n, m in t:
            a = ao(p, n); rgb = [min(255, max(0, round(255 * c * a ** .45))) for c in m["rgb"]]
            rec = struct.pack("<4h4b4B", *[round(c / scale * 32767) for c in p], 0, *[round(c * 127) for c in n], 0, *rgb, round(255 * m["gloss"]))
            if rec not in order:
                order[rec] = len(order); out += rec
            ids.append(order[rec])
    big = len(order) > 65535
    print(f"{name:6s} 삼각형 {len(tris):6d}  꼭짓점 {len(order):6d}")
    return dict(s=scale, v=base64.b64encode(bytes(out)).decode(), i=base64.b64encode(struct.pack(f"<{len(ids)}{'I' if big else 'H'}", *ids)).decode(), big=big)


bpy.context.view_layer.update()
data = {n: export(n) for n in GROUPS}
with open(os.path.join(HERE, "models.json"), "w") as f:
    json.dump(data, f, separators=(",", ":"))
print("models.json %.0f KB" % (os.path.getsize(os.path.join(HERE, "models.json")) / 1024))

# ---------------------------------------------------------------- 보기 좋게 늘어놓아 .blend 저장
def place(name, loc, src=None, rot=0):
    e = bpy.data.objects.new(src or name, None); bpy.context.collection.objects.link(e)
    for o in GROUPS[name]:
        q = o if src is None else o.copy()
        if src is not None:
            bpy.context.collection.objects.link(q)
        w = o["w"] if "w" in o else [c for r in o.matrix_world for c in r]
        o["w"] = w
        q.parent = e; q.matrix_parent_inverse = Matrix(); q.matrix_basis = Matrix([list(w)[i:i + 4] for i in range(0, 16, 4)])
    e.matrix_world = Matrix.Translation(loc) @ Matrix.Rotation(math.radians(rot), 4, "Z") if not isinstance(loc, Matrix) else loc
place("robot", (0, 0, 0)); place("lamp", (0, 0, 0))
for k, (x, y, n) in enumerate([(.075, .071, "wl"), (.075, -.071, "wr"), (-.075, .071, "wr"), (-.075, -.071, "wl")]):
    place(n, (x, y, .0325), None if k < 2 else f"{n}{k}")
W = Vector((.05, -.36, 0)); place("body", W)
for k, s in enumerate((1, -1)):
    place("leg", W + Vector((0, s * .019, .12)), None if k == 0 else "leg2"); place("armc", W + Vector((.004, s * .046, .196)), None if k == 0 else "armc2")
place("load", W + Vector((.107, 0, .108))); place("car", (0, .42, 0)); place("cone", (.24, -.17, 0))
sc = bpy.context.scene; sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN")); sun.data.energy, sun.data.angle = 3.2, .1; sun.rotation_euler = (math.radians(42), 0, math.radians(35)); sc.collection.objects.link(sun)
wd = bpy.data.worlds.new("w"); wd.use_nodes = True; sc.world = wd; next(n for n in wd.node_tree.nodes if n.type == "BACKGROUND").inputs[0].default_value = (.5, .55, .62, 1)
bpy.ops.mesh.primitive_plane_add(size=6); bpy.context.object.data.materials.append(mat("#8f9497", 0))
cam = bpy.data.objects.new("camera", bpy.data.cameras.new("camera")); sc.collection.objects.link(cam); sc.camera = cam; cam.location = (.95, -1.0, .62)
cam.rotation_euler = (Vector((.02, -.04, .08)) - cam.location).to_track_quat("-Z", "Y").to_euler(); cam.data.lens = 45
for o in list(bpy.data.objects):
    if "cutter" in o:
        o.hide_set(True)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(HERE, "models.blend"), compress=True)
if os.environ.get("SHOT"):
    sc.render.engine = "CYCLES"; sc.cycles.samples = 24; sc.cycles.use_denoising = True; sc.view_settings.view_transform = "Standard"
    sc.render.resolution_x, sc.render.resolution_y = 1500, 1000; sc.render.filepath = os.environ["SHOT"]; bpy.ops.render.render(write_still=True)
