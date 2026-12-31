# 김예은 : 긴급 정지. 모든 기능보다 먼저

# 12.30 최초 생성

# control.py가 바퀴 보드를 이것으로 감싸서 씀 → 모드 1, 모드 2가 무슨 값을 보내도 여기를 지나야 바퀴로 감
# 누르면 해제할 때까지 바퀴에는 0만 보냄. 해제해도 모드는 STOP이라 다시 골라야 움직임
# 누르는 곳: 로봇 화면의 EMERGENCY 버튼·스페이스바 (button.py), 웹의 긴급 정지 버튼 (REQUEST_ESTOP)
# 웹 신호는 main과 따로 도는 스레드가 받으므로 main이 느리거나 멈춰도 바로 정지함
import threading
import time

from communication.interface import recv, send
from communication.MQ import MQ
from communication.topics import REQUEST_ESTOP, STATUS_ESTOP

SEND_EVERY = 0.1     # 상태를 보내고, 정지 중이면 바퀴에 0을 다시 보내는 간격 [s]
FRESH = 0.5          # 웹에서 해제를 누른 지 이보다 오래됐으면 무시 [s]. 정지는 늦게 와도 받음


class EStop(threading.Thread):
    """바퀴 보드(Raspbot)처럼 쓰는 것. 바퀴 말고는 보드에 그대로 넘김."""

    def __init__(self, bot):
        super().__init__(daemon=True, name="estop")
        self.bot, self.lock, self.closed = bot, threading.Lock(), threading.Event()
        self.on = False              # 긴급 정지 중인지
        self.pressed = False         # 눌린 뒤 control.py가 아직 모드를 STOP으로 안 바꿨는지. 바꾸기 전에는 해제해도 바퀴가 안 움직임
        self.press_t, self.seq = 0.0, None      # 마지막으로 누른 시간, 마지막으로 처리한 웹 요청 번호

    def __getattr__(self, name):
        return getattr(self.__dict__["bot"], name)

    def Ctrl_Muto(self, m, v):
        with self.lock:
            self.bot.Ctrl_Muto(m, 0 if self.on or self.pressed else v)

    def press(self):
        with self.lock:
            if not self.on:
                print("[stop] 긴급 정지", flush=True)
            self.on = self.pressed = True
            self.press_t = time.monotonic()
            self.zero()

    def release(self):
        with self.lock:
            if self.on:
                print("[stop] 긴급 정지 해제 (모드를 다시 골라야 움직임)", flush=True)
            self.on = False

    def zero(self):
        for m in range(4):
            self.bot.Ctrl_Muto(m, 0)

    def run(self):
        while not self.closed.is_set():
            try:
                self.work()
            except Exception as e:                   # 통신이 고장 나도 다시 연결. 정지 상태는 그대로 유지
                print(f"[stop] {e}", flush=True)
                self.closed.wait(0.5)

    def work(self):
        mq, cache, next_send = MQ((REQUEST_ESTOP,)), {}, 0.0
        try:
            while not self.closed.is_set():
                mq.sub.poll(20)                      # 요청이 오면 바로 깨어남
                r = recv(mq, cache, REQUEST_ESTOP)
                if r is not None and None not in r.values() and r["seq"] != self.seq:
                    self.seq, next_send = r["seq"], 0.0
                    if r["on"]:
                        self.press()
                    elif time.monotonic() - r["t"] <= FRESH:
                        self.release()
                now = time.monotonic()
                if now >= next_send:
                    next_send = now + SEND_EVERY
                    with self.lock:
                        if self.on:
                            self.zero()
                    send(mq, STATUS_ESTOP, t=now, on=self.on, seq=self.seq)
        finally:
            mq.close()

    def close(self):
        self.closed.set()
        if self.is_alive():
            self.join(2.0)
