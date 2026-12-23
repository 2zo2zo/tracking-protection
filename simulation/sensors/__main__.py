"""sensors: 앞 초음파(확장 보드)와 우측 초음파(GPIO)를 읽어 ultrasonic을 보낸다.

실행: python -m sensors
"""
import signal
import sys
import time

import messages
from bus import Publisher
from config import load_config


def valid(d, s):
    """잴 수 있는 범위의 거리만 남긴다. 아니면 None."""
    return d if s["MIN_DISTANCE"] <= d < s["MAX_DISTANCE"] * 0.99 else None


def read_front(bot):
    """앞 초음파 거리(m). 위, 아래 바이트를 따로 읽으므로 그 사이에 값이 바뀌면 다시 읽는다."""
    high = bot.read_data_array(0x1B, 1)[0]
    for _ in range(3):
        low = bot.read_data_array(0x1A, 1)[0]
        again = bot.read_data_array(0x1B, 1)[0]
        if again == high:
            break
        high = again
    return (high << 8 | low) / 1000


def run(cfg, going=lambda: True):
    from gpiozero import DistanceSensor     # 시뮬레이터에서는 둘 다 sim/parts
    from Raspbot_Lib import Raspbot
    s = cfg["SENSORS"]
    bot, pub = Raspbot(), Publisher(cfg, "sensors")
    right = DistanceSensor(echo=s["RIGHT_ECHO_PIN"], trigger=s["RIGHT_TRIGGER_PIN"],
                           max_distance=s["MAX_DISTANCE"], queue_len=s["RIGHT_QUEUE"])
    period, due, warned, ready = 1 / s["HZ"], time.monotonic(), -1.0, False
    try:
        while going():
            due = max(due + period, time.monotonic() - 0.1)     # 조금 늦으면 따라잡고, 많이 늦으면 건너뛴다
            time.sleep(max(0.0, due - time.monotonic()))
            values = [None, None]
            for i, read in enumerate((lambda: read_front(bot), lambda: right.distance)):
                try:
                    if i == 0 and not ready:
                        bot.Ctrl_Ulatist_Switch(1)
                        ready = True
                    values[i] = valid(read(), s)
                except OSError as e:        # 읽지 못한 쪽만 null로 보낸다
                    if time.monotonic() - warned > 1:
                        print(f"[sensors] 센서 읽기 오류: {e}", flush=True)
                        warned = time.monotonic()
                    ready = ready and i != 0
            pub.send("ultrasonic", messages.make_ultrasonic(*values))
    finally:
        try:
            bot.Ctrl_Ulatist_Switch(0)
        except OSError:
            pass
        right.close()
        pub.close()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        run(load_config())
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        sys.exit(str(e))
