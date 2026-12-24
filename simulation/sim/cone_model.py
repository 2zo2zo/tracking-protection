"""시연용 라바콘의 3D 모형: 네모난 판 위에 흰 띠 두 개를 두른 잘린 원뿔."""
from sim import shapes

BANDS = (0, 0.255, 0.405, 0.637, 0.788, 1)      # 색이 바뀌는 높이(몸통의 비율). 사진에서 잼. 홀수 번째 칸이 흰 띠
WHITE = (0.93, 0.93, 0.94, 1)


def build(cfg, parent):
    c = cfg["SIM"]["CONE"]
    color, thick, tall = (*c["COLOR"], 1), c["BASE_THICKNESS"], c["HEIGHT"] - c["BASE_THICKNESS"]
    r1, r2 = c["BOTTOM_DIAMETER"] / 2, c["TOP_DIAMETER"] / 2
    root = parent.attachNewNode("cone")

    def add(node, paint, z=0.0):
        node.reparentTo(root)
        node.setColor(*paint)
        node.setZ(z)

    add(shapes.box(c["BASE"], c["BASE"], thick), color, thick / 2)
    add(shapes.lathe([(r1 + 0.005, 0), (0, 0)]), WHITE, thick + 0.0003)       # 몸통 둘레에 보이는 흰 종이
    for i, (low, high) in enumerate(zip(BANDS, BANDS[1:])):
        ends = [(r1 + (r2 - r1) * k, thick + tall * k) for k in (low, high)]
        add(shapes.lathe(ends), WHITE if i % 2 else color)
    add(shapes.lathe([(r2, 0), (0, 0)]), WHITE, c["HEIGHT"])
    return root
