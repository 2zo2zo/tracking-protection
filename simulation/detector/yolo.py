"""YOLO 실행: PC는 onnxruntime, 로봇은 AI HAT+(Hailo). 둘 다 [(종류, 신뢰도, [x1, y1, x2, y2] px), ...]를 준다."""
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
COCO = {0: "person", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck"}     # 설계서가 정한 종류만


def clip(box, w, h):
    return [max(0.0, box[0]), max(0.0, box[1]), min(float(w), box[2]), min(float(h), box[3])]


def letterbox(image, nw, nh):
    """비율을 지키고 남는 곳은 회색으로 채운 RGB 그림과 (왼쪽 여백, 위 여백, 배율)."""
    h, w = image.shape[:2]
    k = min(nw / w, nh / h)
    iw, ih = round(w * k), round(h * k)
    left, top = (nw - iw) // 2, (nh - ih) // 2
    canvas = np.full((nh, nw, 3), 114, np.uint8)
    canvas[top:top + ih, left:left + iw] = cv2.cvtColor(cv2.resize(image, (iw, ih)), cv2.COLOR_BGR2RGB)
    return canvas, left, top, k


def open_onnx(name, threads):
    import onnxruntime as ort
    path = ROOT / name
    if not path.is_file():
        raise RuntimeError(f"YOLO 모델이 없습니다: {name}")
    options = ort.SessionOptions()
    options.intra_op_num_threads = threads
    return ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])


class OnnxYolo:
    def __init__(self, d):
        self.net = open_onnx(d["ONNX_MODEL"], d["THREADS"])
        self.input = self.net.get_inputs()[0]
        self.conf, self.iou = d["CONF"], d["IOU"]

    def __call__(self, image):
        h, w = image.shape[:2]
        nh, nw = self.input.shape[2:]
        blob = cv2.dnn.blobFromImage(image, 1 / 255, (nw, nh), swapRB=True)
        out = self.net.run(None, {self.input.name: blob})[0][0]     # (4 + 종류 80, 후보)
        scores = out[[4 + c for c in COCO]]
        best = scores.argmax(0)
        conf = scores.max(0)
        keep = conf >= self.conf
        if not keep.any():
            return []
        x, y, bw, bh = out[:4, keep] * np.array([[w / nw], [h / nh]] * 2)
        boxes = np.stack([x - bw / 2, y - bh / 2, bw, bh], 1)
        best, conf, names = best[keep], conf[keep], list(COCO.values())
        # 자동차와 트럭처럼 비슷한 종류가 한 물체에 겹쳐 나오지 않게, 사람과 차량으로만 나눠 겹친 박스를 지운다
        picked = cv2.dnn.NMSBoxesBatched(boxes.tolist(), conf.tolist(), (best > 0).astype(int).tolist(),
                                         self.conf, self.iou)
        return [(names[best[i]], float(conf[i]),
                 clip([boxes[i][0], boxes[i][1], boxes[i][0] + boxes[i][2], boxes[i][1] + boxes[i][3]], w, h))
                for i in np.array(picked).ravel()]


class ConeYolo:
    """라바콘만 찾도록 따로 학습한 모델. 학습할 때처럼 비율을 지켜 넣는다."""

    def __init__(self, d):
        self.net = open_onnx(d["CONE_MODEL"], d["THREADS"])
        self.input = self.net.get_inputs()[0]
        self.conf, self.iou = d["CONE_CONF"], d["CONE_IOU"]

    def __call__(self, image):
        h, w = image.shape[:2]
        nh, nw = self.input.shape[2:]
        canvas, left, top, k = letterbox(image, nw, nh)
        blob = canvas.astype(np.float32).transpose(2, 0, 1)[None] / 255
        out = self.net.run(None, {self.input.name: blob})[0][0]     # (4 + 종류 1, 후보)
        out = out[:, out[4] >= self.conf]
        if not out.size:
            return []
        x, y, bw, bh, conf = out
        boxes = np.stack([(x - bw / 2 - left) / k, (y - bh / 2 - top) / k, bw / k, bh / k], 1)
        picked = cv2.dnn.NMSBoxes(boxes.tolist(), conf.tolist(), self.conf, self.iou)
        return [("cone", float(conf[i]),
                 clip([boxes[i][0], boxes[i][1], boxes[i][0] + boxes[i][2], boxes[i][1] + boxes[i][3]], w, h))
                for i in np.array(picked).ravel()]


class HailoYolo:
    """실물 로봇용. PC에는 칩이 없어 아직 실행해 보지 못했다. 로봇에서 꼭 확인할 것."""

    def __init__(self, d):
        from picamera2.devices import Hailo
        self.net = Hailo(d["HEF_MODEL"])
        self.size = self.net.get_input_shape()[:2]
        self.conf = d["CONF"]

    def __call__(self, image):
        h, w = image.shape[:2]
        nh, nw = self.size
        canvas, left, top, k = letterbox(image, nw, nh)
        return self.parse(self.net.run(canvas), (nw, nh, left, top, k), w, h)

    def parse(self, result, fit, w, h):
        """칩 안에서 겹친 박스까지 지운 결과: 종류별 [y1, x1, y2, x2, 신뢰도] (0~1)."""
        nw, nh, left, top, k = fit
        found = []
        for c, name in COCO.items():
            for y1, x1, y2, x2, conf in result[c]:
                if conf >= self.conf:
                    box = [(x1 * nw - left) / k, (y1 * nh - top) / k, (x2 * nw - left) / k, (y2 * nh - top) / k]
                    found.append((name, float(conf), clip(box, w, h)))
        return found


def load(d):
    """(YOLO, PC에서 도는가). BACKEND가 auto면 Hailo를 쓸 수 있을 때 Hailo를 쓴다. 라바콘은 PC에서만 찾는다."""
    if d["BACKEND"] in ("auto", "hailo"):
        try:
            net = HailoYolo(d)
            print("[detector] 라바콘 인식 꺼짐: Hailo용으로 변환한 라바콘 모델이 아직 없습니다", flush=True)
            return net, False
        except ImportError:
            if d["BACKEND"] == "hailo":
                raise RuntimeError("picamera2의 Hailo 모듈이 없습니다. 로봇에 hailo-all 패키지가 있는지 확인하세요.") from None
    net = OnnxYolo(d)
    if not d.get("CONE_MODEL"):
        return net, True
    cones = ConeYolo(d)
    return lambda image: net(image) + cones(image), True
