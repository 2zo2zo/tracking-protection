"""Pi 실습용 Hailo YOLO 사람 검출. 기본값은 모터 미연결."""
import argparse
import math
import sys
import signal
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Condition, Thread
from pathlib import Path
from time import monotonic

import cv2
import numpy as np

if __package__:
    from .PPC import Mode1Controller, overlaps, select_worker
    from .floor_offset import BOARD_OFFSET, floor_offsets
else:
    from PPC import Mode1Controller, overlaps, select_worker
    from floor_offset import BOARD_OFFSET, floor_offsets


class PreviewHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        last = None
        self.connection.settimeout(5)
        try:
            while True:
                with self.server.changed:
                    if not self.server.changed.wait_for(lambda: self.server.jpeg is not last, 5):
                        return
                    last = self.server.jpeg
                if last is None:
                    return
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                 + f"Content-Length: {len(last)}\r\n\r\n".encode()
                                 + last + b"\r\n")
        except OSError:
            return  # Browser closed or connection timed out.


class PreviewServer(ThreadingHTTPServer):
    def __init__(self, port=8765):
        super().__init__(("127.0.0.1", port), PreviewHandler)
        self.changed = Condition()
        self.jpeg = None
        Thread(target=self.serve_forever, daemon=True).start()

    def publish(self, frame):
        ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with self.changed:
                self.jpeg = data.tobytes()
                self.changed.notify_all()

    def close(self):
        self.shutdown()
        with self.changed:
            self.jpeg = None
            self.changed.notify_all()
        self.server_close()


def person_boxes(detections, shape, threshold):
    """실습용 (label, score, xyxy) 결과에서 사람만 선별한다."""
    h, w = shape[:2]
    boxes = []
    for label, score, bbox in detections:
        name = str(label).lower().replace("_", " ").replace("-", " ").strip()
        if name not in {"person", "사람"}:
            continue
        score = float(score)
        x1, y1, x2, y2 = map(float, bbox)
        if not (threshold <= score <= 1 and all(map(math.isfinite, (x1, y1, x2, y2)))):
            continue
        box = [max(0, round(x1)), max(0, round(y1)), min(w-1, round(x2)), min(h-1, round(y2))]
        if box[2] > box[0] and box[3] > box[1]:
            boxes.append(dict(bbox=box, score=score))
    return boxes


def visible_contact(bbox, shape):
    # 상체가 위쪽에서 잘려도 발 위치는 사용할 수 있다.
    h, w = shape[:2]
    x1, _, x2, y2 = bbox
    return x1 > 0 and x2 < w - 1 and y2 < h - 3


def floor_position(bbox, shape, calibration, offsets=None):
    """고정 카메라의 보정 행렬로 바닥 접점을 기체 기준 (전방, 좌측) m로 변환."""
    H, size = calibration
    h, w = shape[:2]
    if (w, h) != size:
        raise ValueError(f"보정 해상도 {size}와 영상 해상도 {(w, h)}가 다릅니다.")
    x1, _, x2, y2 = bbox
    if not visible_contact(bbox, shape):
        return None
    right, forward, scale = H @ np.array([(x1 + x2) / 2, y2, 1.0])
    if abs(scale) < 1e-9:
        return None
    x, y = forward / scale, -right / scale
    if not (math.isfinite(x) and math.isfinite(y) and x > 0):
        return None
    dx, dy = floor_offsets(H, size) if offsets is None else offsets
    return float(x + dx), float(y + dy)


def rearmost_person(boxes, shape, floor, offsets, previous=None, *, rechecking=False):
    """기존 대상의 접점을 먼저 확인하고 유효한 후보 중 전방 X가 가장 작은 사람을 고른다."""
    candidates = [(box, floor_position(box["bbox"], shape, floor, offsets))
                  for box in boxes]
    return select_worker(candidates, previous, rechecking=rechecking)


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=int, default=0)
    parser.add_argument("--score", type=float, default=.35)
    parser.add_argument("--web", action="store_true", help="SSH 터널용 127.0.0.1:8765 영상 미리보기")
    parser.add_argument("--show", action="store_true", help="VNC/데스크톱 창 표시 (q 종료)")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--floor", metavar="NPZ", help="차선 없이 기체 기준 사람의 발 위치만 표시")
    modes.add_argument("--calib", help="프로젝트 루트에서 -m 실행 시 좌표 및 제어 출력도 확인")
    follow = parser.add_mutually_exclusive_group()
    follow.add_argument("--run-trial", action="store_true", help="SPACE로 실차 추종 (--floor, --show 필요)")
    follow.add_argument("--follow-preview", action="store_true", help="--floor 좌표로 추종 명령만 표시")
    follow.add_argument("--check-trial", action="store_true", help="모터 없이 실차 시험 조건 진단")
    retry = parser.add_mutually_exclusive_group()
    retry.add_argument("--auto-resume", action="store_true", help="검출 유실, 범위 이탈, 영상 지연 후 유효 좌표 3회 연속 확인 시 자동 재개")
    retry.add_argument("--retry-once", action="store_true", help="미검출 시 정지 후 연속 3회 재검출되면 1회 재출발")
    duration = parser.add_mutually_exclusive_group()
    duration.add_argument("--continuous", action="store_true", help="전체 시간 제한 없이 연속 추종 (전방 ±6cm, 좌우 ±4cm)")
    duration.add_argument("--trial-seconds", type=int, choices=(1, 2, 5), help="최초 RUN부터 시험 제한 시간 (기본 1초, 5초는 고정 표적용)")
    parser.add_argument("--lateral-only", action="store_true", help="일반 바닥 시험에서 좌우 이동만 허용")
    parser.add_argument("--allow-reverse", action="store_true",
                        help="연속 시험에서 30cm 이상 44cm 미만 접근 시 직선 후진 허용 (누적 1초, 후방 감지 없음)")
    parser.add_argument("--rearmost", action="store_true", help="--floor에서 전방 X가 가장 작은 사람 한 명 선택")
    parser.add_argument("--lane-yaw", action="store_true", help="빨간 차선으로 전진·횡이동 중 회전 보정")
    parser.add_argument("--yaw-zero-deg", type=float, default=0.0, help="차체가 차선과 평행할 때 측정한 psi [도]")
    args = parser.parse_args()
    if args.lane_yaw and not args.continuous:
        parser.error("--lane-yaw에는 --continuous가 필요합니다.")
    if args.yaw_zero_deg and (not args.lane_yaw or not -5 <= args.yaw_zero_deg <= 5):
        parser.error("--yaw-zero-deg는 --lane-yaw에서 ±5도까지 지정하세요.")
    if args.rearmost and not args.floor:
        parser.error("--rearmost에는 --floor NPZ가 필요합니다.")
    trial_mode = args.run_trial or args.check_trial
    if args.lateral_only and not (trial_mode or args.follow_preview):
        parser.error("--lateral-only는 일반 바닥 추종 시험에서만 사용하세요.")
    if args.continuous and (not trial_mode or args.lateral_only):
        parser.error("--continuous는 --check-trial 또는 --run-trial에서 양축 추종에 사용하세요.")
    if args.trial_seconds is not None and not trial_mode:
        parser.error("--trial-seconds는 --check-trial 또는 --run-trial과 함께 사용하세요.")
    if args.allow_reverse and not args.continuous:
        parser.error("--allow-reverse에는 --continuous가 필요합니다.")
    if args.auto_resume and not args.continuous:
        parser.error("--auto-resume에는 --continuous가 필요합니다.")
    if args.retry_once and not trial_mode:
        parser.error("--retry-once는 --check-trial 또는 --run-trial과 함께 사용하세요.")
    if trial_mode and not args.show:
        parser.error("시험 모드에는 --show가 필요합니다.")
    if args.follow_preview or trial_mode:
        if not args.floor:
            parser.error("추종에는 --floor NPZ가 필요합니다.")
        if __package__:
            from .PPC import Config, floor_preview
            from .motor_command import motor_command
        else:
            from PPC import Config, floor_preview
            from motor_command import motor_command
        cfg = Config()
    if not 0 < args.score <= 1:
        parser.error("--score 범위는 0 초과 1 이하입니다.")

    sys.path.append(str(Path.home() / "raspbot_examples"))
    from hailo_yolo import HailoYolo

    floor = None
    if args.floor:
        with np.load(args.floor) as d:
            floor = d["H"], (int(d["img_w"]), int(d["img_h"]))
        offsets = floor_offsets(*floor)
        dx, dy = offsets
        print(f"Floor offset: X={dx*100:+.1f} Y={dy*100:+.1f} cm")
        if Path(args.floor).name == "calib_board.npz" and offsets != BOARD_OFFSET:
            print("실습판 보정 행렬이 측정 기록과 달라 실습판 오프셋을 적용하지 않았습니다.")
            if args.run_trial:
                parser.error("실차 시험 중단. --check-trial로 좌표를 확인하세요.")
    lane_detector = None
    if args.lane_yaw:
        if __package__:
            from coordinate.coordinate import LaneDetector
        else:
            from coordinate import LaneDetector
        lane_detector = LaneDetector(*floor)
    pipeline = None
    if args.calib:
        from coordinate.coordinate import CoordinateProcessor
        from manual.driving.mode1_pipeline import Mode1Pipeline
        from manual.driving.motor_command import motor_command
        pipeline = Mode1Pipeline(CoordinateProcessor(calib=args.calib))

        print(f"X offset: {pipeline.offset*100:+.1f} cm")

    # 사람, 차량, 라바콘을 합친 모델 (81종): 0 = 사람, 80 = 라바콘
    hef = Path(__file__).resolve().parents[2] / "dataset" / "yolov8n_cone81_640.hef"
    model = HailoYolo(hef_path=str(hef), score_th=args.score, labels=["person"] + [str(i) for i in range(1, 80)] + ["cone"])
    web = None
    trial = None
    cam = cv2.VideoCapture(args.source)
    try:
        if not cam.isOpened():
            raise SystemExit(f"/dev/video{args.source} 열기 실패. --source 번호와 카메라 사용 여부를 확인하세요.")
        cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        if args.web:
            web = PreviewServer()
            print("Pi 로컬 영상 http://127.0.0.1:8765/ (SSH 터널로 접속)")
        next_web = next_log = 0
        if trial_mode:
            mecanum = None
            if args.run_trial:
                import mecanum
            signal.signal(signal.SIGHUP, interrupt)
            signal.signal(signal.SIGTERM, interrupt)
            cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            trial = Mode1Controller.for_floor(
                mecanum, retry_once=args.retry_once, seconds=args.trial_seconds,
                continuous=args.continuous, auto_resume=args.auto_resume,
                allow_reverse=args.allow_reverse, lane_yaw=args.lane_yaw)
            label = "TRIAL" if args.run_trial else "DRY"
            if args.continuous:
                label += " CONT"
            if args.auto_resume:
                label += " AUTO"
            if args.allow_reverse:
                label += " REV"
                print("후진 허용 (후방 감지 없음, 누적 1초 제한)", flush=True)
            if args.lateral_only:
                label += " Y-ONLY"
            previous = None
            duration_text = "전체 시간 제한 없음" if trial.continuous else f"최대 {trial.seconds}초"
            print(label, f"SPACE 시작, {duration_text}, q / Esc / Ctrl+C 종료", flush=True)
        else:
            print("사람 검출 시작 (모터 미연결, Ctrl+C 종료)", flush=True)
        last_box = None
        while True:
            t = monotonic()
            ok, frame = cam.read()
            if not ok:
                raise SystemExit("카메라 프레임 수신 실패")
            detections = list(model.detect(frame))
            boxes = person_boxes(detections, frame.shape, args.score)
            pos = None
            measurement = []
            target = None
            switched = False
            if args.rearmost and boxes:
                rechecking = trial is not None and trial.rechecking
                target, pos, switched = rearmost_person(
                    boxes, frame.shape, floor, offsets, last_box, rechecking=rechecking)
                if target is None:
                    status = "TARGET / FEET LOST" if last_box is not None else "CHECK FEET / EDGES"
                else:
                    status = (f"REARMOST 1/{len(boxes)} score={target['score']:.2f}"
                              f" X={pos[0]*100:.1f} Y={pos[1]*100:+.1f} cm")
            elif len(boxes) == 1:
                box = boxes[0]
                x1, y1, x2, y2 = box["bbox"]
                status = f"PERSON {box['score']:.2f} feet=({(x1+x2)/2:.1f}, {y2})"
                if not visible_contact(box["bbox"], frame.shape):
                    status += " | CHECK FEET / EDGES"
                elif last_box is not None and not overlaps(last_box, box["bbox"]):
                    status += " | TARGET CHANGED"
                else:
                    target = box
                    measurement = [box]
                    if floor is not None:
                        pos = floor_position(box["bbox"], frame.shape, floor, offsets)
                        status += (f" X={pos[0]*100:.1f} Y={pos[1]*100:+.1f} cm"
                                   if pos else " | INVALID FLOOR POINT")
            elif boxes:
                status = "MULTIPLE PEOPLE"
            else:
                labels = sorted({str(label) for label, _, _ in detections})
                status = "NO PERSON | " + ", ".join(labels)
            lane_text = ""
            yaw_error = None
            if lane_detector is not None:
                if frame.shape[1::-1] != floor[1]:
                    raise ValueError("차선 보정 해상도와 카메라 해상도가 다릅니다.")
                lane = lane_detector.detect(frame)
                lane_text = "NO LANE"
                if lane.ok and lane.psi is not None and math.isfinite(lane.psi):
                    psi = math.degrees(lane.psi)
                    yaw_error = psi - args.yaw_zero_deg
                    lane_text = f"{lane.mode} psi={psi:+.1f} err={yaw_error:+.1f} deg"
            control = ""
            if trial:
                missed = not boxes or (args.rearmost and target is None)
                state, applied = trial.update(
                    pos, t, missed=missed, switched=switched, yaw_error=yaw_error,
                    lateral_only=args.lateral_only)
                last_box = trial.next_box(last_box, target, pos, switched, state)
                elapsed = (monotonic() - t) * 1000
                control = f"{label} {state} cmd={applied} {elapsed:.0f}ms"
                if (state, applied) != previous:
                    next_log = 0
                    previous = (state, applied)
            elif args.follow_preview:
                result = floor_preview(pos, captured_at=t, now=monotonic(),
                                       cfg=cfg, lateral_only=args.lateral_only,
                                       allow_reverse=args.allow_reverse)
                cmd = motor_command(result, allow_reverse=args.allow_reverse)
                control = f"DRY RUN {result.state} {result.reason} cmd={cmd}"
            if pipeline:
                # 두 명 이상 보이면 어느 것도 새 측정으로 전달하지 않는다.
                result = pipeline.step(frame, measurement, captured_at=t)
                status += f" | {result.state} {result.reason} cmd={motor_command(result)}"
            if t >= next_log:
                print(" | ".join(filter(None, (status, control, lane_text))), flush=True)
                next_log = t + .25
            if args.show or (web and t >= next_web):
                for box in boxes:
                    x1, y1, x2, y2 = box["bbox"]
                    color = (40, 220, 80) if box is target else (160, 160, 160)
                    cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                    cv2.circle(frame, ((x1+x2)//2, y2), 4, (0, 0, 255), -1)
                cv2.putText(frame, status, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .46, (0, 230, 255), 1)
                if control:
                    cv2.putText(frame, control, (8, 48), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 230, 255), 2)
                if lane_text:
                    cv2.putText(frame, lane_text, (8, 72), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 0), 2)
                if web and t >= next_web:
                    web.publish(frame)
                    next_web = t + .1
            if args.show:
                cv2.imshow("Person preview", frame)
                key = cv2.waitKey(1) & 255
                if key in (ord("q"), ord("Q"), 27):
                    break
                # 창 닫기 버튼을 눌러도 다음 imshow가 창을 다시 열지 않도록 한다.
                if cv2.getWindowProperty("Person preview", cv2.WND_PROP_VISIBLE) < 1:
                    break
                if trial and key == ord(" "):
                    trial.arm()
    except KeyboardInterrupt:
        pass
    finally:
        if trial:
            trial.close()
        cam.release()
        if web:
            web.close()
        if args.show:
            cv2.destroyAllWindows()
        if callable(getattr(model, "close", None)):
            model.close()


if __name__ == "__main__":
    main()
