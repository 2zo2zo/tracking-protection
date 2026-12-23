"""키보드 조종: behavior_manager 대신 cmd·state를 보낸다 (sim 3D 창과 keyboard_cmd가 함께 쓴다)."""
import math

import messages
from bus import Publisher


def drive(forward, left, turn, k):
    """방향(-1~1)을 설정 속도의 (vx, vy, wz)로 바꾼다. k는 config의 KEYBOARD_CMD."""
    vx = forward * (k["VX_FORWARD"] if forward > 0 else k["VX_BACKWARD"])
    return vx, left * k["VY"], turn * k["WZ"]


def screen_to_robot(right, up, quarter):
    """화면 방향을 로봇의 (앞, 왼쪽)으로 바꾼다.

    quarter = 로봇 앞에서 시선 방향까지 90도 단위 회전 수. 0이면 로봇 뒤에서 앞을 보는 시점.
    """
    c, s = round(math.cos(quarter * math.pi / 2)), round(math.sin(quarter * math.pi / 2))
    return up * c + right * s, up * s - right * c


class Teleop:
    def __init__(self, cfg):
        k = cfg["KEYBOARD_CMD"]
        self.pub = Publisher(cfg, "behavior_manager")
        self.state_every = round(k["CMD_HZ"] / k["STATE_HZ"])
        self.count, self.direction = 0, "forward"

    def tick(self, cmd):
        """CMD_HZ마다 한 번 부른다."""
        before = self.direction
        if cmd[0]:
            self.direction = "forward" if cmd[0] > 0 else "backward"
        if self.count % self.state_every == 0 or self.direction != before:   # 방향이 바뀌면 바로 알린다
            mode = "patrol" if any(cmd) else "idle"
            self.pub.send("state", messages.make_state(mode, self.direction))
        self.pub.send("cmd", messages.make_cmd(*cmd))
        self.count += 1

    def close(self):
        self.pub.send("cmd", messages.make_cmd(0, 0, 0))
        self.pub.close()
