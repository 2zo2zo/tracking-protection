"""전방 카메라 한 대의 전처리와 모드 1 추종을 연결한다."""
import logging
from time import monotonic

import cv2
import numpy as np

from coordinate.coordinate import CoordinateProcessor
from .floor_offset import forward_offset
from .PPC import Config, Mode1Controller, Result, finite


class Mode1Pipeline:
    def __init__(self, processor: CoordinateProcessor, config=Config(), *, clock=monotonic):
        self.processor = processor
        # 실시간 pitch 보정 전 원본 행렬로만 보정값을 선택한다.
        self.offset = forward_offset(processor.lane_det.H0, processor.img_size)
        self.controller = Mode1Controller(config)
        self.clock = clock
        self.last_capture = None

    def step(self, frame, detections, *, captured_at, ack_id=None, done_id=None) -> Result:
        """한 프레임씩 처리한다. detections에는 작업자 박스만 전달한다."""
        now = self.clock()
        data = None
        error = None
        if frame is None:
            error = "no_frame"
        elif (not finite(captured_at, now)
              or not 0 <= now - captured_at <= self.controller.cfg.max_age):
            error = "invalid_time"
        elif self.last_capture is not None and captured_at <= self.last_capture:
            error = "out_of_order"
        else:
            self.last_capture = captured_at
            try:
                result = self.processor.process(frame, detections, t=captured_at)
                data = result.to_dict()
                # to_dict rounds to milliseconds, possibly into the future.
                data["t"] = result.t
                # 제어기에 전달하는 복사본만 보정한다. 후방 좌표를 전방으로 바꾸지 않는다.
                worker = data["primary"]
                if worker and finite(worker["x"]) and worker["x"] > 0:
                    worker["x"] += self.offset
            except (cv2.error, np.linalg.LinAlgError, ValueError, TypeError,
                    IndexError, KeyError, AttributeError, ArithmeticError):
                logging.exception("Mode 1 coordinate processing failed")
                data = None
                error = "coordinate_error"

        # Include processing latency. Forward handover signals even on lost frames.
        output = self.controller.update(data, now=self.clock(), ack_id=ack_id, done_id=done_id)
        if error:
            return Result("STOP", error, request_id=output.request_id)
        return output
