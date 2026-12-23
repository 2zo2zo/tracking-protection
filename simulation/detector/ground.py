"""화면의 한 점이 바닥의 어디인지 계산한다.

카메라의 위치, 방향, 화각(config.yaml)만으로 구하므로 렌즈 왜곡은 없다고 본다.
실물에서는 체커보드 보정(설계서의 calib_front.yaml, calib_rear.yaml)으로 바꿔야 한다.
"""
import math


class Ground:
    def __init__(self, cfg, camera, width, height):
        name = camera.upper()
        self.x, self.z = cfg[name + "_CAM_X"], cfg[name + "_CAM_Z"]
        self.side = 1 if camera == "front" else -1
        self.focal = width / 2 / math.tan(math.radians(cfg[name + "_FOV_DEG"] / 2))
        self.center = width / 2, height / 2
        pitch = math.radians(cfg[name + "_CAM_PITCH_DEG"])      # 위로 들면 +
        self.c, self.s = math.cos(pitch), math.sin(pitch)
        yaw = math.radians(cfg.get(name + "_CAM_YAW_DEG", 0))   # 왼쪽으로 틀어져 달렸으면 +
        self.yaw_c, self.yaw_s = math.cos(yaw), math.sin(yaw)

    def locate(self, u, v):
        """픽셀 (u, v)에 보이는 바닥의 로봇 좌표 (x, y) m. 지평선 위면 None."""
        right, up = (u - self.center[0]) / self.focal, (self.center[1] - v) / self.focal
        ahead, rise = self.c - up * self.s, self.s + up * self.c
        if rise > -0.01:
            return None
        k = self.z / -rise
        x, y = k * ahead, -k * right
        return (self.x + self.side * (x * self.yaw_c - y * self.yaw_s),
                self.side * (x * self.yaw_s + y * self.yaw_c))
