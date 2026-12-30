"""PC용 가상 hailo_yolo. 실물 로봇에서는 교수님 자료(raspbot_setup)의 hailo_yolo.py가 AI HAT+로 돌린다.

쓰는 법과 결과의 모양이 같다: HailoYolo(hef_path, score_th, labels).detect(BGR 영상) -> [(이름, 신뢰도, (x1, y1, x2, y2)), ...]
PC는 .hef를 실행할 수 없어 짝이 되는 ONNX 모델을 쓴다 (config.yaml의 SIM: PARTS: HEF_MODELS).
화면의 YOLO 버튼으로 합친 모델을 고르면, 부른 종류를 모두 합친 모델에서 찾는다 (sim/models.py). 코드는 그대로 둔다.
짝이 없으면 일반 YOLO와 라바콘 모델을 둘 다 돌려, 사람, 차량, 라바콘을 합쳐 학습한 모델인 것처럼 답한다.
"""
import importlib.util
import time
from pathlib import Path

import cv2

from sim.board import ROOT, load_config     # config로 부르면 실행하는 코드의 config.py와 섞인다
from sim.models import CONE, Chosen

# 파일 위치로 부른다. 실행하는 코드에 detector라는 폴더가 있어도 섞이지 않게
_spec = importlib.util.spec_from_file_location("_sim_yolo", ROOT / "detector" / "yolo.py")
_yolo = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_yolo)

COCO = ["person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light",
        "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
        "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
        "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
        "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
        "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
        "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone",
        "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
        "hair drier", "toothbrush"]


class HailoYolo:
    def __init__(self, hef_path=None, score_th=0.5, labels=None):
        cfg = load_config()
        self.d, pairs = cfg["DETECTOR"], cfg["SIM"]["PARTS"]["HEF_MODELS"]
        self.labels, self.score_th = list(labels or COCO), score_th
        self.period = 1 / cfg["PI"]["DETECTOR_FPS"]     # 칩보다 빠르게 답하지 않는다
        self.hef_path = str(hef_path or "default")
        name = Path(self.hef_path).name
        if name in pairs:
            self.finders = [self._model(pairs[name], dict(enumerate(self.labels)), fill=True)]
            using = pairs[name]
        else:
            using = self._stand_in(name, pairs["default"])
        if all(k in COCO or k == "cone" for k in self.labels):
            names = {COCO.index(k) if k in COCO else CONE: k for k in self.labels}
            usual = self.finders
            self.finders = [Chosen(cfg, _yolo, lambda image: [x for find in usual for x in find(image)], names,
                                   [self.score_th] * len(names), range(len(names)), "hailo_yolo")]
        print(f"[시뮬레이터] AI HAT+ 모델 {name} 대신 {using}을(를) PC에서 씁니다.", flush=True)

    def _model(self, onnx, names, fill=False):
        """ONNX 모델 하나로 찾는 함수. names = {종류 번호: 이름}, fill = 이름이 없는 번호는 실물처럼 숫자로 부른다."""
        net = _yolo.open_onnx(onnx, self.d["THREADS"])
        if fill:
            names = {i: names.get(i, str(i)) for i in range(net.get_outputs()[0].shape[1] - 4)}
        n = len(names)
        return lambda image: _yolo.find(net, image, names, [self.score_th] * n, range(n), self.d["IOU"])

    def _stand_in(self, name, default):
        """합친 모델이 아직 없을 때: 모델 두 개의 결과를 합친다."""
        unknown = [k for k in self.labels if k not in COCO and k != "cone"]
        if unknown:
            raise RuntimeError(f"시뮬레이터에 {name}의 짝이 되는 모델이 없습니다 (모르는 종류: {', '.join(unknown)}).\n"
                               "ONNX 파일을 simulation/models에 넣고 config.yaml의 SIM: PARTS: HEF_MODELS에 적으세요.")
        self.finders, used = [], []
        common = {COCO.index(k): k for k in self.labels if k != "cone"}
        if common:
            self.finders.append(self._model(default, common))
            used.append(default)
        if "cone" in self.labels:
            self.finders.append(_yolo.ConeYolo({**self.d, "CONE_CONF": self.score_th}))
            used.append(self.d["CONE_MODEL"])
        return " + ".join(used)

    def detect(self, frame_bgr):
        start = time.monotonic()
        found = [(label, score, tuple(int(v) for v in box)) for find in self.finders for label, score, box in find(frame_bgr)]
        time.sleep(max(0.0, self.period - (time.monotonic() - start)))
        return found

    def close(self):
        self.finders = []


def nearest(dets, label, img_h):
    """label 중 가장 큰 박스의 높이 / 화면 높이. 없으면 0."""
    return max(((y2 - y1) / img_h for name, _, (_, y1, _, y2) in dets if name == label), default=0.0)


def put(img, text, y=20):
    cv2.putText(img, text, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)


def draw(img, dets, color=(0, 255, 0)):
    for label, score, (x1, y1, x2, y2) in dets:
        cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
        cv2.putText(img, f"{label} {score:.2f}", (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
