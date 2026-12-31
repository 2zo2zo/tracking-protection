# 사람·차량·라바콘 인식 단독 테스트 : 카메라 → dataset/coneleng.py → 라바콘은 ZeroMQ로 보내고 다시 받은 값을, 사람과 차량은 찾은 그대로 화면에 표시

# 12.24 최초 생성

# 실행 (로봇, 레포 최상위) : python3 test_code/cone_test.py    끝내기 : q 또는 Ctrl+C
# main.py처럼 카메라를 쓰는 프로그램은 먼저 끌 것
import sys
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))   # 레포 최상위

from communication import broker
from communication.interface import recv
from communication.MQ import MQ
from communication.topics import CONES
from dataset.coneleng import ConeLength

CAMERA = 0      # 전방 USB 카메라 번호


def look_front():
    """거리 보정값을 만든 각도로 카메라를 돌림."""
    try:
        from Raspbot_Lib import Raspbot
    except ImportError:
        print("Raspbot_Lib이 없어 카메라 각도를 맞추지 못함 → 거리가 틀릴 수 있음")
        return
    bot = Raspbot()
    bot.Ctrl_Servo(1, 90)    # 팬
    bot.Ctrl_Servo(2, 10)    # 틸트


def draw(frame, data, fps, others):
    for label, score, (x1, y1, x2, y2) in others:
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 200, 0), 2)
        cv2.putText(frame, f"{label} {score:.2f}", (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 0), 2)
    for c in data["cones"]:
        x1, y1, x2, y2 = c["bbox"]
        text = "too close?" if c["d"] is None else f"{c['d'] * 100:.0f}cm"
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 140, 255), 2)
        cv2.putText(frame, f"{text} {c['score']:.2f}", (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    cv2.putText(frame, f"FPS {fps:.1f}  count {len(data['cones'])}", (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)


def main():
    broker.start()
    mq, cache, cone, cap = MQ((CONES,)), {}, None, None
    try:
        look_front()
        cone = ConeLength()
        cap = cv2.VideoCapture(CAMERA)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        last, told = time.monotonic(), 0.0
        while True:
            ok, frame = cap.read()
            if not ok:
                print("카메라 영상이 없음 (다른 프로그램이 쓰는 중인지 확인)")
                break
            cone.find(mq, frame, time.monotonic())
            got = recv(mq, cache, CONES)            # ZeroMQ를 거쳐 돌아온 값
            now = time.monotonic()
            fps, last = 1 / max(1e-6, now - last), now
            if now - told > 1:
                told = now
                print("받은 값:", got, flush=True)
            if got:
                draw(frame, got, fps, [d for d in cone.seen if d[0] != "cone"])
            cv2.imshow("cone_test", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    except KeyboardInterrupt:
        pass
    finally:
        if cap is not None:
            cap.release()
        if cone is not None:
            cone.close()
        cv2.destroyAllWindows()
        mq.close()
        broker.stop()


if __name__ == "__main__":
    main()
