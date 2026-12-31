"""motor: cmd를 받아 바퀴 4개를 돌리고, 추정 위치 odom을 보낸다.

실행: python -m motor
"""
import math
import signal
import sys
import time

import messages
from bus import Publisher, Subscriber
from config import load_config
from motor.drive import Drive


def run(cfg, going=lambda: True):
    from Raspbot_Lib import Raspbot     # 실물에서는 제조사 라이브러리, 시뮬레이터에서는 sim/parts
    bot, drive = Raspbot(), Drive(cfg)
    pub, sub = Publisher(cfg, "motor"), Subscriber(cfg, ("cmd",))
    period = 1 / cfg["MOTOR"]["HZ"]
    cmd, cmd_time, warned = (0.0, 0.0, 0.0), -math.inf, -math.inf
    last = due = time.monotonic()
    try:
        while going():
            due = max(due + period, time.monotonic() - 0.1)     # 조금 늦으면 따라잡고, 많이 늦으면 건너뛴다
            left = 1.0
            while left > 0:                 # 늦었어도 쌓인 메시지는 한 번 읽는다
                left = due - time.monotonic()
                for _, m in sub.poll(max(0.0, left)):
                    try:
                        new = tuple(float(m[k]) for k in ("vx", "vy", "wz"))
                    except (KeyError, TypeError, ValueError):
                        continue
                    if all(map(math.isfinite, new)):
                        cmd, cmd_time = new, time.monotonic()
            now = time.monotonic()
            if now - cmd_time > cfg["CMD_TIMEOUT"]:
                cmd = (0.0, 0.0, 0.0)
            drive.integrate(now - last)     # 지금까지는 이전 명령으로 움직였다
            last = now
            try:
                for i, pwm in enumerate(drive.set(*cmd)):
                    bot.Ctrl_Muto(i, pwm)
            except OSError as e:            # 보드 통신이 잠깐 끊겨도 꺼지지 않고 다시 시도한다
                if now - warned > 1:
                    print(f"[motor] 보드 통신 오류: {e}", flush=True)
                    warned = now
            pub.send("odom", messages.make_odom(drive.x, drive.y, drive.yaw))
    finally:
        for i in range(4):                  # 보드는 마지막 명령을 계속 유지하므로 꼭 멈춘다
            try:
                bot.Ctrl_Muto(i, 0)
            except OSError:
                pass
        pub.close()
        sub.close()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        run(load_config())
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        sys.exit(str(e))
