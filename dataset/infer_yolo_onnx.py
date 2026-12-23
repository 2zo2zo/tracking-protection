#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
infer_yolo_onnx.py — 데이터 트랙 ④ 직접 학습한 YOLO(best.onnx)를 라즈봇 CPU로 실행 (ESC 종료)
  NPU(AI HAT+)로 빠르게 돌리려면: 강사가 연구실 PC에서 best.onnx → best.hef 로 변환
  → from hailo_yolo import HailoYolo;  HailoYolo(hef_path="best.hef", labels=LABELS)
※ 키트 검증 전 초안 (Ultralytics YOLOv8 ONNX 출력 (1, 4 + 클래스 수, 후보 수) 기준)
"""
import os
import sys
import time

import cv2
import numpy as np
import onnxruntime as ort

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # 상위 폴더의 hailo_yolo
from hailo_yolo import draw, put

MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "best_cone.onnx")
LABELS = ["cone"]     # data.yaml 의 names 순서 그대로
SCORE_TH, IOU_TH = 0.5, 0.45

sess = ort.InferenceSession(MODEL, providers=["CPUExecutionProvider"])
inp = sess.get_inputs()[0]
S = inp.shape[2] if isinstance(inp.shape[2], int) else 640     # 학습 때 imgsz


def detect(frame):
    """BGR 프레임 → [(label, score, (x1, y1, x2, y2))] — hailo_yolo 와 같은 형식"""
    h, w = frame.shape[:2]
    # 레터박스: 비율을 유지한 채 S×S 정사각형 안에 넣고 남는 곳은 회색(114)으로 채움 (학습 때와 같은 방식)
    r = S / max(h, w)
    nh, nw = int(round(h * r)), int(round(w * r))
    top, left = (S - nh) // 2, (S - nw) // 2
    pad = np.full((S, S, 3), 114, np.uint8)
    pad[top:top + nh, left:left + nw] = cv2.resize(frame, (nw, nh))
    # BGR → RGB, 0~1, (1, 3, S, S)
    x = pad[:, :, ::-1].astype(np.float32).transpose(2, 0, 1)[None] / 255.0
    out = sess.run(None, {inp.name: x})[0][0].T          # (후보 수, 4 + 클래스 수)
    scores = out[:, 4:]
    cid, sc = scores.argmax(1), scores.max(1)
    keep = sc > SCORE_TH
    b, cid, sc = out[keep, :4], cid[keep], sc[keep]
    # (중심 x, 중심 y, 너비, 높이) 입력 픽셀 → 원본 프레임의 (x, y, 너비, 높이)
    bx = (b[:, 0] - b[:, 2] / 2 - left) / r
    by = (b[:, 1] - b[:, 3] / 2 - top) / r
    boxes = np.stack([bx, by, b[:, 2] / r, b[:, 3] / r], 1).tolist()
    idx = cv2.dnn.NMSBoxes(boxes, sc.tolist(), SCORE_TH, IOU_TH)   # 겹친 박스 정리
    dets = []
    for i in np.array(idx).reshape(-1):
        x0, y0, bw, bh = boxes[i]
        label = LABELS[cid[i]] if cid[i] < len(LABELS) else str(cid[i])
        dets.append((label, float(sc[i]), (int(x0), int(y0), int(x0 + bw), int(y0 + bh))))
    return dets


if __name__ == "__main__":
    cap = cv2.VideoCapture(0)
    t0, n = time.time(), 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            dets = detect(frame)
            n += 1
            draw(frame, dets)
            put(frame, f"CPU ONNX  FPS {n / (time.time() - t0):.1f}")
            cv2.imshow("infer_yolo_onnx", frame)
            if cv2.waitKey(1) & 0xFF == 27:
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()
