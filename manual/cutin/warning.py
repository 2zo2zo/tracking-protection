# 옆 접근 경고 : 오른쪽에 무언가 너무 가까우면 빨간 LED를 깜빡임 (바퀴 정지는 cutin.py가 함)
import time

from .config import WARN_DIST, WARN_BLINK


class SideWarning:
    def __init__(self, set_led=None):
        """set_led: LED를 켜고(True) 끄는(False) 함수 (PC 테스트용). 없으면 로봇의 LED를 직접 켬."""
        if set_led is None:
            from Raspbot_Lib import Raspbot     # 로봇에만 있음
            bot = Raspbot()
            set_led = lambda on: bot.Ctrl_WQ2812_ALL(int(on), 0)     # 0 = 빨강
        self._set_led = set_led
        self._on = False
        self._since = None        # 가까워진 시간 [s]. None = 가깝지 않음

    def update(self, side_d):
        """매 프레임 호출. 너무 가까우면 True. 못 잰 프레임(None)은 직전 상태를 유지 (바로 앞에 붙으면 센서가 못 잴 수 있음)."""
        now = time.monotonic()
        if side_d is not None:
            if side_d > WARN_DIST:
                self._since = None
            elif self._since is None:
                self._since = now
        near = self._since is not None
        self._light(near and (now - self._since) % (2 * WARN_BLINK) < WARN_BLINK)
        return near

    def _light(self, on):
        if on != self._on:                      # 바뀔 때만 보냄
            self._on = on
            self._set_led(on)

    def close(self):
        """LED 끄기."""
        self._since = None
        self._light(False)
