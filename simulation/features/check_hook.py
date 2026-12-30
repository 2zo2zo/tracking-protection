"""통합 자동 검증 때 main의 키보드를 대신 누르고, main이 화면에 보이는 상태를 읽어 시뮬레이터에 알린다.

main의 판단과 바퀴 명령에는 손대지 않는다. main 창의 cv2.waitKey가 불릴 때 상태를 읽기만 하고, 정해진 키를 답으로 준다.
"""
import sys
import time


def state_of(c, count):
    """main/control.py의 Control에서 읽은 지금 상태."""
    risk = c.vehicle_risk
    return dict(mode=c.mode, ready=c.views["front"].ready, cut=c.cut.state, target=c.cut.target_id, ppc=c.follow.why,
                guard=c.guard.mode, why=c.guard.why, drive=c.auto.tracker.state, direction=c.auto.tracker.direction,
                risk=None if risk is None else risk["level"], ttc=None if risk is None else risk["ttc"],
                error=" / ".join(w.error for w in (*c.cams.values(), c.person) if w.error),
                front=count["front"][0], rear=count["rear"][0], cone=count["cone"][0], busy=sum(t for _, t in count.values()))


def kind_of(labels, frame):
    """무엇으로 셀지. 라바콘만 찾는 모델은 후방 영상도 640으로 줄여 받으므로, 영상의 폭보다 먼저 본다."""
    return "cone" if list(labels) == ["cone"] else {640: "front", 1280: "rear"}[frame.shape[1]]


def install():
    import cv2
    import hailo_yolo
    from sim.board import ask
    count = {"front": [0, 0.0], "rear": [0, 0.0], "cone": [0, 0.0]}      # [탐지 횟수, 걸린 시간의 합]
    detect, wait = hailo_yolo.HailoYolo.detect, cv2.waitKey

    def timed(self, frame):
        start = time.monotonic()
        found = detect(self, frame)
        one = count[kind_of(self.labels, frame)]
        one[0], one[1] = one[0] + 1, one[1] + time.monotonic() - start
        return found

    def wait_key(*args):
        pressed = wait(*args)
        control = getattr(sys._getframe(1).f_locals.get("self"), "control", None)
        if control is None or not hasattr(control, "vehicle_risk"):
            return pressed
        key = ask("check", **state_of(control, count))
        return ord(key) if key else pressed

    hailo_yolo.HailoYolo.detect, cv2.waitKey = timed, wait_key
