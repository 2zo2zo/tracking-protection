import numpy as np


class GroundH:
    def __init__(self, path, key="H"):
        z = np.load(path)
        self.H, self.w, self.h = z[key], int(z["img_w"]), int(z["img_h"])
        self.sign = np.sign(self.H[2] @ [self.w / 2, self.h - 1, 1])

    def point(self, u, v):
        x, y, k = self.H @ [u, v, 1.0]
        if k * self.sign <= 1e-6:
            return None
        return float(x / k), float(y / k)

    def box(self, x1, y1, x2, y2, edge=4):
        if y2 >= self.h - edge:
            return None
        return self.point((x1 + x2) / 2, y2)
