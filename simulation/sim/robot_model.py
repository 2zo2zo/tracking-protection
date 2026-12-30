"""로봇 3D 모델 (Raspbot V2 치수 도면 기준).

도면에 적힌 치수: 길이 208.74, 폭 165.83, 높이 127.05, 축간거리 117.20, 윗덮개 길이 80,
윗덮개 높이 50, 앞 상자 높이 30, 카메라 받침 폭 51.14 mm.
나머지는 이 치수로 비율을 구해 그림에서 잰 값이다 (오차 약 1 mm).
좌표는 로봇 좌표(원점 = 길이·폭의 중앙, x = 앞, y = 왼쪽), z는 바닥에서의 높이, 단위 m.
"""
import math

from sim import shapes

DARK, METAL, BLACK = (0.13, 0.14, 0.16, 1), (0.58, 0.61, 0.65, 1), (0.04, 0.05, 0.08, 1)
YELLOW, WHITE, GREEN = (0.98, 0.76, 0.10, 1), (0.88, 0.89, 0.90, 1), (0.08, 0.40, 0.20, 1)

LED_OFF = (0.28, 0.28, 0.30, 1)


def build(cfg, parent):
    v = cfg["SIM"]["VIEW_3D"]
    length, width = cfg["ROBOT_LENGTH"], cfg["ROBOT_WIDTH"]
    robot = parent.attachNewNode("robot")

    def add(node, color, x, y, z, hpr=(0, 0, 0)):
        node.reparentTo(robot)
        node.setColor(*color)
        node.setPosHpr(x, y, z, *hpr)
        return node

    along_x, along_y = (0, 0, 90), (0, 90, 0)     # 원기둥 축을 x, y 방향으로 눕히기

    # 차체
    add(shapes.box(0.180, 0.0907, 0.0285), DARK, -0.009, 0, 0.0308)
    # 앞 상자(높이 30)와 앞 초음파
    add(shapes.box(0.0494, 0.0589, 0.030), YELLOW, 0.0490, 0, 0.0601)
    us_x, us_z = cfg["FRONT_US_X"], cfg["FRONT_US_Z"]
    for y in (0.0129, -0.0129):
        add(shapes.cylinder(0.0081, 0.0076), METAL, us_x - 0.0038, y, us_z, along_x)
        add(shapes.cylinder(0.0062, 0.0004), BLACK, us_x, y, us_z, along_x)
    # 카메라 받침(폭 51.14)과 전방 카메라
    add(shapes.prism([(0.0780, 0.036, 0.062), (0.0900, 0.042, 0.068), (0.1080, 0.050, 0.060)], 0.030), DARK, 0, 0, 0)
    housing = add(shapes.prism([(0.0900, 0.062, 0.078), (0.1020, 0.056, 0.078), (0.1130, 0.047, 0.080),
                      (0.1200, 0.047, 0.084), (0.12705, 0.047, 0.078)], 0.05114), YELLOW, 0, 0, 0)
    cam_x, cam_z = cfg["FRONT_CAM_X"], cfg["FRONT_CAM_Z"]
    plate = add(shapes.box(0.0036, 0.0358, 0.0350), GREEN, 0.0842, 0, cam_z)
    barrel = add(shapes.cylinder(0.0071, 0.0180), BLACK, cam_x - 0.0090, 0, cam_z, along_x)
    glass = add(shapes.cylinder(0.0040, 0.0004), (0.20, 0.30, 0.55, 1), cam_x, 0, cam_z, along_x)
    head = robot.attachNewNode("camera-head")      # 서보로 도는 부분
    head.setPos(cfg["SIM"]["CAMERA_MOUNT"]["PIVOT_X"], 0, cam_z)
    for part in (housing, plate, barrel, glass):
        part.wrtReparentTo(head)
    robot.setPythonTag("camera-head", head)
    # 윗덮개(길이 80, 높이 50): 허리가 들어간 모양
    add(shapes.prism([(0.0494, -0.0533, 0.0068), (0.0648, -0.0617, 0.0155), (0.0783, -0.0538, 0.0076),
                      (0.0930, -0.0633, 0.0167), (0.0997, -0.0633, 0.0167)], 0.0839), WHITE, 0, 0, 0)
    for y in (0.0421, -0.0421):                    # 옆면 통풍구
        for z, lean in ((0.0855, 1), (0.0640, -1)):
            for i in range(9):
                add(shapes.box(0.0022, 0.0004, 0.0095), DARK, -0.0465 + 0.0058 * i, y, z, (0, 0, 25 * lean))
    # 앞쪽 라인 센서 판
    add(shapes.box(0.0160, 0.0700, 0.0016), GREEN, 0.0865, 0, 0.0185)
    for y in (0.0300, 0.0042, -0.0038, -0.0300):
        add(shapes.cylinder(0.0032, 0.0085), BLACK, 0.0885, y, 0.0135)
    # 뒤끝 돌기: 전체 길이의 뒤쪽 끝
    add(shapes.ball(0.0035), METAL, -length / 2 + 0.0035, 0, 0.0301)

    # 메카넘휠
    r, thick = v["WHEEL_RADIUS"], v["WHEEL_WIDTH"]
    for sx in (1, -1):
        for sy in (1, -1):
            hub = robot.attachNewNode("wheel")
            hub.setPos(cfg["WHEEL_CENTER_X"] + sx * cfg["WHEELBASE"] / 2, sy * (width - thick) / 2, r)
            hub.setP(90)
            for radius, w, color in ((r * 0.80, thick * 0.92, DARK), (r * 0.62, thick * 0.96, METAL),
                                     (r * 0.18, thick, BLACK)):
                part = shapes.cylinder(radius, w)
                part.reparentTo(hub)
                part.setColor(*color)
            for i in range(9):
                turn = hub.attachNewNode("roller")
                turn.setH(i * 40)
                barrel = shapes.lathe([(0, -thick * .52), (r * .12, -thick * .50), (r * .20, 0),
                                       (r * .12, thick * .50), (0, thick * .52)], smooth=True, seg=14)
                barrel.reparentTo(turn)
                barrel.setColor(0.20, 0.21, 0.23, 1)
                barrel.setPos(r * 0.80, 0, 0)
                barrel.setP(45 * sx * sy)

    # 팀에서 붙이는 부품. 도면에 없어 위치는 config.yaml의 값이고, 받침 모양은 어림한 것이다.
    rear_x, rear_z = cfg["REAR_CAM_X"], cfg["REAR_CAM_Z"]
    post = max(-0.0590, rear_x + 0.0105)           # 카메라 기판 바로 앞, 윗덮개 위
    add(shapes.box(post - rear_x - 0.004, 0.010, 0.003), METAL, (rear_x + 0.004 + post) / 2, 0, rear_z - 0.010)
    top = 0.0997                                   # 윗덮개의 높이. 카메라가 더 높으면 기둥을 세운다
    if rear_z - 0.010 > top:
        add(shapes.box(0.006, 0.010, rear_z - 0.010 - top), METAL, post, 0, (rear_z - 0.010 + top) / 2)
    add(shapes.box(0.0020, 0.0250, 0.0240), GREEN, rear_x + 0.0065, 0, rear_z)
    add(shapes.cylinder(0.0045, 0.0055), BLACK, rear_x + 0.00275, 0, rear_z, along_x)
    for x in (0.0129, -0.0129):
        add(shapes.cylinder(0.0081, 0.0076), METAL, cfg["RIGHT_US_X"] + x, cfg["RIGHT_US_Y"] + 0.0038,
            cfg["RIGHT_US_Z"], along_y)
    add(shapes.box(0.0420, 0.0020, 0.0200), GREEN, cfg["RIGHT_US_X"], cfg["RIGHT_US_Y"] + 0.0086, cfg["RIGHT_US_Z"])
    count = cfg["BOARD"]["LED_COUNT"]               # 후면 LED 바
    step = 0.0760 / count
    leds = [add(shapes.box(0.0030, step * 0.86, 0.0080), LED_OFF, -0.1000, 0.0380 - step * (i + 0.5), 0.0400)
            for i in range(count)]
    robot.setPythonTag("leds", leds)

    arrow = add(shapes.sector(math.radians(28), 0.036, 1), (0.13, 0.32, 0.72, 1), -0.005, 0, 0.1003)
    arrow.setH(180)     # 파란 화살촉 = 앞 (화면 표시용)
    return robot
