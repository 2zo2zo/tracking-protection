"""시뮬레이터에서 고른 YOLO 모델로 찾기 (config.yaml의 SIM: PARTS: YOLO_MODELS). detector와 가상 hailo_yolo가 쓴다.

고르는 곳은 시뮬레이터 창의 YOLO 버튼(Y 키)이고, 프로그램을 끄지 않아도 바로 바뀐다. 실물 로봇에서는 쓰지 않는다.
합친 모델은 COCO 80종 뒤에 라바콘(80번)을 더한 것이고, 비율을 지켜 넣는다.
"""
import time

import numpy as np

from sim.board import ROOT, ask

CONE = 80
ASK_PERIOD, RETRY = 0.5, 5.0        # 초, 고른 모델을 물어보는 간격과 시뮬레이터가 답하지 않을 때 다시 물어보는 간격


def choices(cfg):
    """고를 수 있는 모델 {이름: ONNX 파일이나 None(따로 학습한 모델들)}. 파일이 없는 것은 뺀다."""
    return {n: f for n, f in cfg["SIM"]["PARTS"]["YOLO_MODELS"].items() if f is None or (ROOT / f).is_file()}


def first(cfg):
    """켤 때의 모델."""
    names, name = choices(cfg), cfg["SIM"]["PARTS"]["YOLO_START"]
    if name not in names:
        raise RuntimeError(f"config.yaml의 YOLO_START를 쓸 수 없습니다: {name} (쓸 수 있는 것: {', '.join(names)})")
    return name


class Chosen:
    """영상 하나에서 찾는다. 합친 모델을 골랐으면 그것으로, 아니면 usual로.

    names = 합친 모델에서 쓸 {번호: 이름}, conf와 groups = 종류마다의 신뢰도 기준과 겹친 박스를 지울 묶음, who = 알림에 쓸 이름.
    """

    def __init__(self, cfg, yolo, usual, names, conf, groups, who):
        self.files, self.name, self.due = choices(cfg), first(cfg), 0.0
        self.yolo, self.usual, self.names, self.conf, self.groups, self.who = yolo, usual, names, conf, list(groups), who
        self.d, self.nets = cfg["DETECTOR"], {}

    def _look(self):
        now = time.monotonic()
        if now < self.due:
            return
        try:
            name, self.due = ask("yolo"), now + ASK_PERIOD
        except OSError:
            self.due = time.monotonic() + RETRY
            return
        if name in self.files and name != self.name:
            self.name = name
            print(f"[{self.who}] YOLO 모델을 바꿈: {name}", flush=True)

    def __call__(self, image):
        self._look()
        file = self.files[self.name]
        if file is None:
            return self.usual(image)
        if file not in self.nets:
            self.nets[file] = self.yolo.open_onnx(file, self.d["THREADS"])
        net, (h, w) = self.nets[file], image.shape[:2]
        nh, nw = net.get_inputs()[0].shape[2:]
        canvas, left, top, k = self.yolo.letterbox(image, nw, nh)
        found = self.yolo.find(net, np.ascontiguousarray(canvas[..., ::-1]), self.names, self.conf, self.groups, self.d["IOU"])
        return [(n, s, self.yolo.clip([(b[0] - left) / k, (b[1] - top) / k, (b[2] - left) / k, (b[3] - top) / k], w, h))
                for n, s, b in found]
