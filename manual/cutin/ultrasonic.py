# 오른쪽 초음파 센서 읽기 (라즈봇 V2 확장보드)

REG_H, REG_L = 0x1b, 0x1a     # 거리 상위·하위 바이트 [mm]


class Ultrasonic:
    """만들면 센서가 켜지고, read()로 거리를 읽음. 끝나면 close()."""
    def __init__(self):
        from Raspbot_Lib import Raspbot     # 로봇에만 있음 (PC에서는 여기서 에러 → CutIn에 가짜 센서를 넘길 것)
        self._bot = Raspbot()
        self._bot.Ctrl_Ulatist_Switch(1)

    def read(self):
        """로봇 오른쪽 면에서 물체까지 거리 [m]. 못 읽으면 None."""
        hi, lo = self._bot.read_data_array(REG_H, 1), self._bot.read_data_array(REG_L, 1)
        if not hi or not lo:
            return None
        mm = (hi[0] << 8) | lo[0]
        return mm / 1000 if mm else None    # 0 = 아직 안 잰 값

    def close(self):
        self._bot.Ctrl_Ulatist_Switch(0)
