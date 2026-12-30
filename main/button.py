# 김예은 : 버튼·키 입력과 실행 반복

# 12.29 screen.py에서 분리

# main.py가 부름. 창에서 버튼을 누르거나 1 = STOP, 2 = MODE 1 (MANUAL), 3 = MODE 2 (AUTO), 스페이스바 = 긴급 정지, q = 종료
# 그리기는 screen.py, 카메라, 좌표 계산, 주행은 control.py
import os
import sys
import time

import cv2

from control import MODES
from screen import Screen


class Button:
    def __init__(self, control):
        self.control, self.screen = control, Screen(control)

    def click(self, event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN:
            x1, y1, x2, y2 = self.screen.estop
            if x1 <= x <= x2 and y1 <= y <= y2:
                bot = self.control.bot
                if not bot.on:
                    bot.press()
                elif time.monotonic() - bot.press_t > 1.0:      # 급해서 두 번 누른 것이 해제가 되지 않게
                    bot.release()
                return
            for m, (x1, y1, x2, y2) in self.screen.buttons.items():
                if x1 <= x <= x2 and y1 <= y <= y2:
                    self.control.set_mode(m)

    def run(self):
        """창을 닫거나 q를 누를 때까지 돌음."""
        window = os.name == "nt" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
        web = "--web" in sys.argv                    # 모니터 없이 웹으로만 볼 때: python main/main.py --web
        if not window:
            print("[button] 연결된 모니터(데스크톱)가 없음 → " + ("화면 없이 웹으로 봄" if web else "화면 없이 초음파·모드만 보냄 (웹으로 보려면 --web)")
                  + " (Ctrl+C로 종료)", flush=True)
        title = "main"
        try:
            self.control.set_mode("STOP")
            if window or web:
                self.control.start()
            if window:
                cv2.namedWindow(title)
                cv2.setMouseCallback(title, self.click)
            while True:
                self.control.step()
                if not window:
                    time.sleep(0.02)
                    continue
                cv2.imshow(title, self.screen.render())
                key = cv2.waitKey(15) & 0xFF
                if key == ord("q") or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if key == ord(" "):                  # 긴급 정지만 함. 해제는 버튼으로
                    self.control.bot.press()
                if chr(key) in "123":
                    self.control.set_mode(MODES[int(chr(key)) - 1])
        finally:
            self.control.close()
            if window:
                cv2.destroyAllWindows()
