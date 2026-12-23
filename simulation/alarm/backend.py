"""alarm의 출력 장치. 모두 apply(color, beep, status)와 close()를 가진다.

color = LED 색 번호(RED, YELLOW) 또는 None(꺼짐), beep = 부저를 켤지, status = 지금 패턴의 설명.
"""
import sys

RED, YELLOW = 0, 3      # Raspbot_Lib의 색 번호
COLOR_NAMES = {None: "꺼짐", RED: "빨강", YELLOW: "노랑"}


class ConsoleBackend:
    """보드 없이 화면에 글자로 보여준다. 패턴이 바뀔 때마다 한 줄, 터미널이면 지금 상태도 그 아래에."""

    def __init__(self):
        self.status = None
        self.live = sys.stdout.isatty()

    def apply(self, color, beep, status):
        start, end = ("\r", "\x1b[K") if self.live else ("", "")      # 터미널이면 아랫줄을 덮어쓴다
        if status != self.status:
            self.status = status
            print(f"{start}[alarm] {status}{end}", flush=True)
        if self.live:
            print(f"{start}  LED {COLOR_NAMES[color]}  부저 {'켜짐' if beep else '꺼짐'}{end}", end="", flush=True)

    def close(self):
        print("\n[alarm] 종료" if self.live else "[alarm] 종료", flush=True)


class BoardBackend:
    """확장 보드의 LED 바와 부저. 시뮬레이터에서는 sim/parts의 가상 Raspbot_Lib이 대신한다.

    보드와 통신하지 못하면 OSError가 난다.
    """

    def __init__(self, cfg):
        from Raspbot_Lib import Raspbot
        self.bot, self.on = Raspbot(), cfg["BOARD"]["BUZZER_ON"]

    def apply(self, color, beep, status=None):
        self.bot.Ctrl_WQ2812_ALL(0 if color is None else 1, color or 0)
        self.bot.Ctrl_BEEP_Switch(self.on if beep else 1 - self.on)

    def close(self):
        try:
            self.apply(None, False)
        except OSError:
            pass
