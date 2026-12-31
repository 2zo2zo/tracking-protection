"""팀의 coordinate.py가 구한 차선 위치를 line_state로 바꾼다 (설계서 "① 라인 추적" 3~4번).

ZeroMQ, 카메라, 시계를 쓰지 않는다.
"""
import math

import messages


class LineFollowCore:
    def __init__(self, cfg, virtual=False):
        """virtual = 가상 카메라. 보정값의 원점이 렌즈 바로 아래라 *_CALIB_LENS를 쓰지 않는다."""
        if cfg["WORK_LANE"] not in (1, 2):
            raise RuntimeError(f"config.yaml의 WORK_LANE은 1이나 2여야 합니다: {cfg['WORK_LANE']!r}")
        self.line_on_right = cfg["WORK_LANE"] == 1      # 1차로에서 작업하면 라인이 로봇 오른쪽에 있다
        self.half_width = cfg["ROBOT_WIDTH"] / 2
        # 추적 라인의 가운데(트랙 y = 0)에서 차로 가운데까지, 그리고 이웃한 두 차로의 간격
        self.to_center = cfg["LANE_WIDTH"] / 2 + cfg["LINE_WIDTH"]
        self.period = cfg["LANE_WIDTH"] + cfg["LINE_WIDTH"]
        # 카메라마다 (앞을 보면 1, 뒤를 보면 -1), 보정값의 원점의 로봇 좌표. detector/ground.py의 CalibGround와 같다
        self.cameras = {}
        for camera, side in (("front", 1), ("rear", -1)):
            name = camera.upper()
            ahead, right = (0.0, 0.0) if virtual else cfg["DETECTOR"].get(name + "_CALIB_LENS", (0.0, 0.0))
            self.cameras[camera] = side, cfg[name + "_CAM_X"] - side * ahead, side * right

    def line_state(self, camera, robot, t):
        """robot = 그 카메라의 영상으로 구한 coordinate.py의 결과(ok, y, psi_deg), t = 촬영 시각.

        y는 보정값의 원점이 차선 가운데에서 카메라가 보는 쪽의 왼쪽으로 떨어진 거리, psi_deg는 왼쪽으로 틀어진 각도다.
        """
        if not robot["ok"]:
            return messages.make_line_state(False, camera, None, None, t)
        side, x, y = self.cameras[camera]
        angle = math.radians(robot["psi_deg"])
        center = side * robot["y"] - x * math.sin(angle) - y * math.cos(angle)      # 로봇 중심의 위치로 옮긴다
        # 라인에 붙어 있으면 옆 차로로 잘못 보기도 한다. 로봇 중심은 작업 차로 안에 있으므로 한 차로씩 되돌린다
        if self.line_on_right:
            to_line = -((self.to_center + center) % self.period)
        else:
            to_line = (self.to_center - center) % self.period
        return messages.make_line_state(True, camera, to_line - self.half_width * math.cos(angle), angle, t)


class Chooser:
    """전방 카메라를 먼저 쓰고, 전방에서 라인을 못 찾으면 후방 카메라를 쓴다.

    트랙 끝에 가까우면 앞에 남은 라인이 짧아 찾지 못한다. 그때는 뒤쪽 라인이 길게 보인다.
    """

    def __init__(self, max_age):
        self.max_age = max_age
        self.seen = {"front": -math.inf, "rear": -math.inf}     # 카메라마다 라인을 마지막으로 찾은 촬영 시각

    def needs(self, camera, t):
        """시각 t에 찍은 이 카메라의 영상에서 라인을 찾아야 하는지."""
        return camera == "front" or t - self.seen["front"] > self.max_age

    def use(self, msg):
        """이 line_state를 보낼지. 한쪽에서 못 찾았어도 다른 쪽이 찾고 있으면 못 찾았다고 알리지 않는다."""
        if msg["valid"]:
            self.seen[msg["camera"]] = msg["t"]
            return True
        return all(msg["t"] - t > self.max_age for t in self.seen.values())
