"""YOLO 실행: PC는 onnxruntime, 로봇은 AI HAT+(Hailo). 둘 다 [(종류, 신뢰도, [x1, y1, x2, y2] px), ...]를 준다."""
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
COCO = {0: "person", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck"}     # 설계서가 정한 종류만
COCO_CONE = "coco+cone"      # 종류를 이렇게 적으면 COCO 80종 뒤에 라바콘(80번)을 더한 81종 모델
GROUPS = {"person": 0, "cone": 1}       # 겹친 박스를 따로 지울 묶음. 나머지는 차량


def classes_of(labels):
    """쓸 종류 {번호: 이름}. labels = 모델을 학습한 순서의 이름들, 없으면 COCO 80종."""
    if not labels:
        return COCO
    if labels == COCO_CONE:
        return {**COCO, 80: "cone"}
    wrong = [k for k in labels if k != "cone" and k not in COCO.values()]
    if wrong:
        raise RuntimeError(f"모델의 종류 이름을 알 수 없습니다: {', '.join(map(str, wrong))} (config.yaml의 DETECTOR)")
    return dict(enumerate(labels))


def limits(d, classes):
    """종류마다의 신뢰도 기준."""
    return [d["CONE_CONF"] if name == "cone" else d["CONF"] for name in classes.values()]


def check_count(classes, labels, count):
    want = 81 if labels == COCO_CONE else len(classes)
    if labels and want != count:
        raise RuntimeError(f"모델의 종류는 {count}가지인데 config.yaml의 DETECTOR에는 {want}가지가 적혀 있습니다.")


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


def find(net, image, classes, conf, groups, iou):
    """ONNX 모델로 찾는다. classes = {번호: 이름}, conf와 groups = 종류마다의 신뢰도 기준과 겹친 박스를 지울 묶음."""
    h, w = image.shape[:2]
    feed = net.get_inputs()[0]
    nh, nw = feed.shape[2:]
    blob = cv2.dnn.blobFromImage(image, 1 / 255, (nw, nh), swapRB=True)
    out = net.run(None, {feed.name: blob})[0][0]     # (4 + 종류, 후보)
    scores = out[[4 + c for c in classes]]
    best, top = scores.argmax(0), scores.max(0)
    keep = top >= np.array(conf)[best]
    if not keep.any():
        return []
    x, y, bw, bh = out[:4, keep] * np.array([[w / nw], [h / nh]] * 2)
    boxes = np.stack([x - bw / 2, y - bh / 2, bw, bh], 1)
    best, top, names = best[keep], top[keep], list(classes.values())
    picked = cv2.dnn.NMSBoxesBatched(boxes.tolist(), top.tolist(), [int(groups[b]) for b in best], 0.0, iou)
    return [(names[best[i]], float(top[i]),
             clip([boxes[i][0], boxes[i][1], boxes[i][0] + boxes[i][2], boxes[i][1] + boxes[i][3]], w, h))
            for i in np.array(picked).ravel()]


class OnnxYolo:
    def __init__(self, d):
        labels = d.get("ONNX_LABELS")
        self.classes = classes_of(labels)
        self.net, self.iou = open_onnx(d["ONNX_MODEL"], d["THREADS"]), d["IOU"]
        check_count(self.classes, labels, self.net.get_outputs()[0].shape[1] - 4)
        # 자동차와 트럭처럼 비슷한 종류가 한 물체에 겹쳐 나오지 않게, 차량은 한 묶음으로 겹친 박스를 지운다
        self.conf, self.groups = limits(d, self.classes), [GROUPS.get(name, 2) for name in self.classes.values()]

    def __call__(self, image):
        return find(self.net, image, self.classes, self.conf, self.groups, self.iou)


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
        self.classes = classes_of(d.get("HEF_LABELS"))
        self.net = Hailo(str(ROOT / d["HEF_MODEL"]))
        self.size = self.net.get_input_shape()[:2]
        self.conf = limits(d, self.classes)
        self.labels = d.get("HEF_LABELS")

    def __call__(self, image):
        h, w = image.shape[:2]
        nh, nw = self.size
        canvas, left, top, k = letterbox(image, nw, nh)
        return self.parse(self.net.run(canvas), (nw, nh, left, top, k), w, h)

    def parse(self, result, fit, w, h):
        """칩 안에서 겹친 박스까지 지운 결과: 종류별 [y1, x1, y2, x2, 신뢰도] (0~1)."""
        nw, nh, left, top, k = fit
        check_count(self.classes, self.labels, len(result))
        found = []
        for (c, name), limit in zip(self.classes.items(), self.conf):
            for y1, x1, y2, x2, conf in result[c]:
                if conf >= limit:
                    box = [(x1 * nw - left) / k, (y1 * nh - top) / k, (x2 * nw - left) / k, (y2 * nh - top) / k]
                    found.append((name, float(conf), clip(box, w, h)))
        return found


def load(d):
    """(YOLO, PC에서 도는가). BACKEND가 auto면 Hailo를 쓸 수 있을 때 Hailo를 쓴다."""
    if d["BACKEND"] in ("auto", "hailo"):
        try:
            net = HailoYolo(d)
            if "cone" not in net.classes.values():
                print("[detector] 라바콘 인식 꺼짐: HEF_MODEL에 라바콘이 없습니다. 합친 모델이면 config.yaml의 HEF_LABELS를 적으세요", flush=True)
            return net, False
        except ImportError:
            if d["BACKEND"] == "hailo":
                raise RuntimeError("picamera2의 Hailo 모듈이 없습니다. 로봇에 hailo-all 패키지가 있는지 확인하세요.") from None
    net = OnnxYolo(d)
    if not d.get("CONE_MODEL") or "cone" in net.classes.values():
        return net, True
    cones = ConeYolo(d)
    return lambda image: net(image) + cones(image), True
