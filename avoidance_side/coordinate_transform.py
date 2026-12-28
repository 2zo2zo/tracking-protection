"""Validate the upstream worker batch and run our risk selector and guard.
Load and validate existing front and rear calibrations; no calibration estimation,
ID tracking or duplicate coordinate conversion.
All coordinates are already in the common lane frame, X relative to robot.
"""
from dataclasses import dataclass
import math
from pathlib import Path
import importlib.util
import sys
import time
import config as cfg
from prediction_side import PredictionSide, SelectedWorker, select_most_dangerous
from cutin_side import CutinSide


def _repository_root(module_dir):
    """Support both repo/avoidance_side and repo/auto/avoidance_side."""
    here = Path(module_dir).resolve()
    return here.parent.parent if here.parent.name == "auto" else here.parent


def resolve_front_calibration(path=None):
    """Find the active calibration beside the team's coordinate.py.

    Standalone avoidance_side copies are supported. Never silently fall back
    to any differently named older calibration.
    """
    here = Path(__file__).resolve().parent
    name = Path(cfg.FRONT_CALIBRATION if path is None else path)
    if name.is_absolute():
        candidates = (name,)
    elif path is not None and name.is_file():
        candidates = (name,)
    else:
        candidates = (_repository_root(here) / "coordinate" / name, here / name)
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    raise FileNotFoundError(
        f"front calibration missing: {name}; expected {candidates[0]}"
    )


def load_front_calibration(path=None):
    """Read the supplied pixel-to-ground homography without changing it."""
    import numpy as np
    filename = resolve_front_calibration(path)
    with np.load(filename, allow_pickle=False) as d:
        H = np.asarray(d["H"], dtype=float)
        w, h = d["img_w"], d["img_h"]
        if w.ndim != 0 or h.ndim != 0 or w.dtype.kind not in "iu" or h.dtype.kind not in "iu":
            raise ValueError("invalid calibration resolution metadata")
        size = (int(w), int(h))
    if H.shape != (3, 3) or not np.isfinite(H).all() or np.linalg.matrix_rank(H) != 3:
        raise ValueError("invalid calibration homography")
    if size != tuple(cfg.COORDINATE_IMAGE_SIZE):
        raise ValueError(f"calibration resolution {size} differs from configured {cfg.COORDINATE_IMAGE_SIZE}")
    return H, size


@dataclass(frozen=True)
class RearCalibration:
    H: object
    H_worker: object
    image_size: tuple
    path: Path


def resolve_rear_calibration(path=None):
    """Find the rear calibration, never substitute a front file."""
    here = Path(__file__).resolve().parent
    name = Path(cfg.REAR_CALIBRATION if path is None else path)
    if name.is_absolute():
        candidates = (name,)
    elif path is not None and name.is_file():
        candidates = (name,)
    else:
        candidates = (_repository_root(here) / "coordinate" / name, here / name)
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    raise FileNotFoundError(f"rear calibration missing: {name}; expected {candidates[0]}")


def load_rear_calibration(path=None):
    """Read both supplied rear matrices; enforce the rear image resolution."""
    import numpy as np
    filename = resolve_rear_calibration(path)
    with np.load(filename, allow_pickle=False) as d:
        matrices = []
        for key in ("H", "H_worker"):
            a = np.asarray(d[key], dtype=float)
            if a.shape != (3, 3) or not np.isfinite(a).all() or np.linalg.matrix_rank(a) != 3:
                raise ValueError(f"invalid rear calibration matrix {key}")
            matrices.append(a)
        w, h = d["img_w"], d["img_h"]
        if w.ndim != 0 or h.ndim != 0 or w.dtype.kind not in "iu" or h.dtype.kind not in "iu":
            raise ValueError("invalid rear resolution metadata")
        size = (int(w), int(h))
    if size != tuple(cfg.REAR_COORDINATE_IMAGE_SIZE):
        raise ValueError(f"rear calibration resolution {size} differs from configured {cfg.REAR_COORDINATE_IMAGE_SIZE}")
    return RearCalibration(matrices[0], matrices[1], size, filename)


def project_rear_pixel(calibration, u, v, *, frame_size, worker=False):
    """Project a rear pixel into calibration-local ground coordinates.

    H_worker is explicitly selected for worker-foot diagnostics; otherwise H.
    No sign flip, chassis offset, camera fusion or control authorization.
    The physical meaning of both axes must be checked against known points.
    """
    import numpy as np
    if tuple(frame_size) != calibration.image_size:
        raise ValueError("rear image resolution mismatch")
    u, v = float(u), float(v)
    w, h = calibration.image_size
    if not all(map(math.isfinite, (u, v))) or not (0 <= u < w and 0 <= v < h):
        raise ValueError("rear pixel outside image")
    H = calibration.H_worker if worker else calibration.H
    point = H @ np.asarray([u, v, 1.0])
    if not np.isfinite(point).all() or abs(point[2]) < 1e-9:
        raise ValueError("rear pixel near projective horizon")
    a, b = point[:2] / point[2]
    if not all(map(math.isfinite, (a, b))):
        raise ValueError("invalid projected rear point")
    return float(a), float(b)


def rear_display_to_calibration_pixel(u, v, *, frame_size):
    """Upright (180-degree rotated) detection pixel -> unrotated NPZ pixel."""
    w, h = frame_size
    u, v = float(u), float(v)
    if not all(map(math.isfinite, (u, v))) or not (0 <= u < w and 0 <= v < h):
        raise ValueError("rear display pixel outside image")
    if tuple(frame_size) != tuple(cfg.REAR_COORDINATE_IMAGE_SIZE):
        raise ValueError("rear display resolution mismatch")
    if cfg.REAR_CALIBRATION_USES_ROTATED_IMAGE is None:
        raise ValueError("rear calibration image orientation unverified")
    if cfg.REAR_CALIBRATION_USES_ROTATED_IMAGE is False:
        return w - 1 - u, h - 1 - v
    return u, v


def rear_local_to_robot(a, b):
    """For explicitly verified rear-local axes: a right, b viewing direction."""
    if (cfg.REAR_COORDINATE_FRAME_VERIFIED is not True or
            cfg.REAR_CAMERA_OFFSET_X is None or cfg.REAR_CAMERA_OFFSET_Y is None):
        raise ValueError("rear frame/offset unverified")
    a, b, dx, dy = map(float, (a, b, cfg.REAR_CAMERA_OFFSET_X, cfg.REAR_CAMERA_OFFSET_Y))
    if not all(map(math.isfinite, (a,b,dx,dy))):
        raise ValueError("invalid rear coordinate")
    # Rear views -chassis X; its right (+a) is chassis left (+Y).
    return dx-b, dy+a


def load_coordinate_provider():
    """Use the team's coordinate/coordinate.py, or existing standalone copy."""
    here = Path(__file__).resolve().parent
    paths = (_repository_root(here) / "coordinate" / "coordinate.py", here / "coordinate.py")
    filename = next((p for p in paths if p.is_file()), None)
    if filename is None:
        raise FileNotFoundError("coordinate.py missing (team coordinate folder or standalone copy)")
    key = "_avoidance_coordinate_provider"
    existing = sys.modules.get(key)
    if existing is not None and Path(existing.__file__).resolve() == filename.resolve():
        return existing
    spec = importlib.util.spec_from_file_location(key, filename)
    if spec is None or spec.loader is None:
        raise ImportError(f"cannot load {filename}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[key] = module
    try:
        spec.loader.exec_module(module)
    except BaseException:
        sys.modules.pop(key, None)
        raise
    return module


def field(obj, name):
    return obj.get(name) if isinstance(obj, dict) else getattr(obj, name, None)


def finite(*values):
    return all(math.isfinite(float(v)) for v in values)


@dataclass(frozen=True)
class CoordinateDecision:
    valid: bool
    reason: str
    worker_id: int | None
    worker_position: tuple | None
    robot_position: tuple | None
    prediction: object
    control: object
    selected: SelectedWorker | None = None

    def selected_output(self):
        return None if self.selected is None else self.selected.to_dict()


class CoordinateResultBridge:
    """Select a worker and pass that exact upstream data into guard control."""

    def __init__(self, prediction, controller, *, max_alignment_deg,
                 frame_verified=False, require_both_lanes=True):
        self.prediction, self.controller = prediction, controller
        self.max_alignment_deg = max_alignment_deg
        self.frame_verified = frame_verified is True
        self.require_both_lanes = bool(require_both_lanes)
        if (not any(abs(prediction.line_y-e) <= 1e-9 for e in
                    (cfg.LEFT_TAPE_OUTER_Y, cfg.RIGHT_TAPE_OUTER_Y))
                or abs(prediction.line_y-controller.line) > 1e-9
                or prediction.side != controller.side):
            raise ValueError("inconsistent outer-edge geometry")

    @classmethod
    def from_config(cls):
        if cfg.ROAD_LINE is None or cfg.ROAD_SIDE is None:
            raise ValueError("confirm physical edge and traffic side")
        pred = PredictionSide(cfg.ROAD_LINE, cfg.ROAD_SIDE,
                              cfg.CLEAR_DISTANCE, cfg.CLEAR_HOLD, cfg.MAX_AGE)
        cut = CutinSide(line_y=cfg.ROAD_LINE, road_side=cfg.ROAD_SIDE,
                        robot_length=cfg.ROBOT_LENGTH, robot_width=cfg.ROBOT_WIDTH,
                        worker_radius=cfg.WORKER_RADIUS, margin=cfg.MIN_MARGIN,
                        allowance=cfg.PATH_ALLOWANCE)
        return cls(pred, cut, max_alignment_deg=cfg.COORDINATE_MAX_ALIGNMENT_DEG,
                   frame_verified=cfg.COORDINATE_FRAME_VERIFIED,
                   require_both_lanes=cfg.COORDINATE_REQUIRE_BOTH_LANES)

    def update(self, observations, robot, *, now_ts, area_clear):
        """Proposed team interface: list of observations and matching robot pose.

        Each worker: {t,id,x,y,distance,will_enter_20cm,valid,src}
        Optional: predicted_distance/prediction_horizon.
        Robot: {t,ok,y,psi_deg,lane_width,lane_mode}.
        area_clear must be externally validated for the entire corridor.
        """
        t = field(robot, "t")

        def reject(reason, selected=None):
            q = self.prediction.update(None, t, None, now_ts, detected=False)
            c = self.controller.update(q, None, robot_valid=False, area_clear=False)
            return CoordinateDecision(False, reason,
                None if selected is None else selected.id,
                None if selected is None else (selected.x, selected.y),
                None, q, c, selected)

        try:
            if not self.frame_verified:
                return reject("coordinate_frame_unverified")
            limit = float(self.max_alignment_deg)
            if not math.isfinite(limit) or not 0 <= limit < 90:
                return reject("alignment_limit_unverified")
            if type(area_clear) is not bool:
                return reject("unknown_area_clear")
            if not finite(t, now_ts):
                return reject("invalid_timestamp")
            t, now = map(float, (t, now_ts))
            if not 0 <= now-t <= self.prediction.max_age:
                return reject("stale_or_unsynchronized_snapshot")
            try:
                selected, candidates = select_most_dangerous(
                    observations, now_ts=now, max_age=self.prediction.max_age,
                    snapshot_t=t
                )
            except (TypeError, ValueError, OverflowError) as exc:
                return reject(str(exc))
            if field(robot, "ok") is not True:
                return reject("lane_not_detected", selected)
            if self.require_both_lanes and field(robot, "lane_mode") != "both":
                return reject("both_lane_edges_required", selected)
            ry, psi = float(field(robot, "y")), float(field(robot, "psi_deg"))
            if not finite(ry, psi) or abs(psi) > limit:
                return reject("robot_not_aligned_with_lane", selected)
            width = field(robot, "lane_width")
            if self.require_both_lanes and width is None:
                return reject("missing_lane_width", selected)
            if width is not None and (not finite(width) or
                abs(float(width)-cfg.LANE_WIDTH) >
                cfg.LANE_WIDTH*cfg.COORDINATE_LANE_WIDTH_TOL):
                return reject("inconsistent_lane_width", selected)
        except (TypeError, ValueError, OverflowError):
            return reject("invalid_external_snapshot")

        r = (0., ry)
        p = (selected.x, selected.y)
        # A priority change during NORMAL is allowed with fresh consecutive
        # frames. During active protection it needs an explicit safe handoff,
        # so retain the existing STOP latch rather than chase a new target.
        previous_id = self.prediction.worker_id
        last_t = self.prediction.last_t
        if (previous_id is not None and previous_id != selected.id
                and not self.controller.active and not self.controller.fault
                and last_t is not None and 0 < t-last_t <= self.prediction.max_age):
            self.prediction.reset()
        q = self.prediction.update(
            p, t, selected.id, now,
            distance=selected.distance,
            will_enter_20cm=selected.will_enter_20cm,
            predicted_distance=selected.predicted_distance,
            prediction_horizon=selected.prediction_horizon,
            detected=True
        )
        others = tuple((w.x, w.y) for w in candidates if w.id != selected.id)
        c = self.controller.update(q, r, robot_valid=True, area_clear=area_clear,
                                   other_workers=others)
        return CoordinateDecision(q.distance is not None, q.reason, selected.id,
                                  p, r, q, c, selected)


def adapt_coordinate_result(result, *, line_y, road_side,
                            camera_origin_offset=(0., 0.),
                            approach_distance=cfg.APPROACH_DISTANCE,
                            min_closing=cfg.APPROACH_MIN_SPEED):
    """Adapt the supplied coordinate.py output (front camera) to our contract.

    CoordinateProcessor already outputs x along lane (origin at camera),
    y relative to lane centre, and vx/vy in that lane frame. Do NOT apply a
    second BEV, y sign flip, or add robot.y to worker.y. The optional offset
    is the camera origin relative to chassis centre in *lane* axes, metres.
    For preview only, unknown offset may be passed as zero and labelled.
    Real motion needs verified offset and frame; this method supplies neither
    absolute longitudinal pose nor a calibrated enter_prob.
    """
    if road_side not in (-1,1) or not finite(line_y, approach_distance, min_closing):
        raise ValueError('invalid_approach_config')
    if not math.isclose(float(line_y),road_side*cfg.BOARD_WIDTH/2,abs_tol=1e-9):
        raise ValueError('road_line_not_matching_outer_edge')
    if approach_distance<=.20 or min_closing<0:
        raise ValueError('invalid_approach_thresholds')
    t=float(field(result,'t'))
    dx,dy=map(float,camera_origin_offset)
    if not finite(t,dx,dy): raise ValueError('invalid_snapshot_or_offset')
    raw_robot=field(result,'robot')
    robot={k:field(raw_robot,k) for k in ('ok','y','psi_deg','lane_width','lane_mode')}
    if robot['ok'] is not True or robot['lane_mode']!='both':
        raise ValueError('both_lane_edges_required')
    if not finite(robot['y'],robot['psi_deg'],robot['lane_width']):
        raise ValueError('invalid_robot_pose')
    robot['y']=float(robot['y'])-dy
    robot['t']=t
    workers=field(result,'workers')
    if workers is None: raise ValueError('missing_workers')
    rows=[]
    for w in workers:  # primary deliberately NOT used
        wid=field(w,'id'); src=field(w,'src')
        x,y,vx,vy=map(float,(field(w,'x'),field(w,'y'),field(w,'vx'),field(w,'vy')))
        if not finite(x,y,vx,vy): raise ValueError('invalid_worker_pose')
        distance=road_side*(line_y-y)
        closing=road_side*vy
        move=('to_line' if closing>min_closing else 'away' if closing<-min_closing
              else 'along' if abs(vx)>min_closing else 'still')
        zone=('block' if distance<=.20 else 'approach' if distance<=approach_distance and move=='to_line' else 'observe')
        # This coordinate provider supplies velocity but no enter_prob. Use a
        # simple approach trigger; do not fabricate a probability or trajectory.
        rows.append(dict(t=t,id=wid,x=x+dx,y=y,distance=distance,vx=vx,vy=vy,
                         zone=zone,move=move,enter_prob=None,src=src,
                         visible=src=='meas',valid=src=='meas',
                         will_enter_20cm=zone=='approach'))
    return rows,robot


# ---------------------------------------------------------------------------
# Team communication integration.
# No GPIO, camera capture, motor driver, or MQ instance is created here.
# ---------------------------------------------------------------------------
def _required_message(obj, label):
    if not isinstance(obj, dict):
        raise ValueError(f"missing_or_invalid_{label}")
    return obj


def _fresh_timestamp(msg, now_ts, max_age, label):
    t = float(msg.get("t", msg.get("timestamp")))
    if not math.isfinite(t) or not 0 <= now_ts-t <= max_age+1e-9:
        raise ValueError(f"stale_or_invalid_{label}_timestamp")
    return t


def _alias(msg, *names):
    for name in names:
        if name in msg:
            return msg[name]
    return None


def _worker_rows(message):
    msg = _required_message(message, "worker_message")
    if "workers" in msg:
        rows = msg["workers"]
        if not isinstance(rows, list):
            raise ValueError("worker_batch_required")
        if msg.get("complete", True) is not True:
            raise ValueError("partial_worker_batch")
        return msg, rows
    # The provided flat WORKER example is supported only when the upstream
    # producer explicitly certifies that it represents the entire scene.
    if msg.get("complete") is True and _alias(msg, "worker_id", "id") is not None:
        return msg, [msg]
    raise ValueError("complete_worker_batch_required")


def adapt_mq_workers(messages, robot, *, now_ts, line_y, road_side, max_age,
                     distance_tolerance):
    """Normalize already-calibrated MQ data into the existing guard contract.

    Proposed extra metadata (not asserted to be in the team's current API):
      t/timestamp, coordinate_frame, visible or valid+src,
      will_enter_20cm (or zone/move), workers list (or complete=True single).
    worker_x/y/d aliases match the provided team example. dy/confidence are
    retained, but never interpreted as velocity/probability without agreement.
    All snapshots must already be synchronized and IDs globally consistent.
    """
    if road_side not in (-1,1):
        raise ValueError("invalid_road_side")
    now=float(now_ts)
    if not math.isfinite(now) or not math.isfinite(max_age) or max_age <= 0:
        raise ValueError("invalid_message_clock")
    robot = _required_message(robot, "robot")
    ts = _fresh_timestamp(robot, now, max_age, "robot")
    ry, psi = map(float, (robot.get("y"), robot.get("psi_deg")))
    if not finite(ry, psi, line_y, distance_tolerance) or distance_tolerance < 0:
        raise ValueError("invalid_robot_pose")
    theta=math.radians(psi)
    result=[]
    ids=set()
    for message, expected_camera in messages:
        msg, rows = _worker_rows(message)
        mt = _fresh_timestamp(msg, now, max_age, "worker")
        if abs(mt-ts)>1e-9:
            raise ValueError("unsynchronized_worker_robot_snapshot")
        for item in rows:
            w = _required_message(item, "worker")
            wt = float(w.get("t", w.get("timestamp", mt)))
            if not math.isfinite(wt) or abs(wt-mt)>1e-9:
                raise ValueError("unsynchronized_worker_row")
            wid = _alias(w,"worker_id","id")
            if type(wid) is not int or wid in ids:
                raise ValueError("invalid_or_duplicate_global_worker_id")
            # Explicitly reject predictions, invisible or invalid measurements.
            src = w.get("src")
            visible = w.get("visible")
            valid = w.get("valid")
            if (visible is False or valid is False or
                    (src is not None and src!="meas") or
                    not (visible is True or (valid is True and src=="meas"))):
                raise ValueError("worker_measurement_not_verified")
            camera = w.get("camera", msg.get("camera", expected_camera))
            if camera not in ("front","rear","fused"):
                raise ValueError("unknown_camera_source")
            if expected_camera is not None and camera != expected_camera:
                raise ValueError("camera_topic_mismatch")
            frame = w.get("coordinate_frame", msg.get("coordinate_frame"))
            if camera in ("rear","fused") and frame in ("lane","robot") and cfg.MQ_REAR_COMMON_FRAME_VERIFIED is not True:
                raise ValueError("upstream_rear_common_frame_unverified")
            x,y,d = map(float, (_alias(w,"worker_x","x"),
                               _alias(w,"worker_y","y"),
                               _alias(w,"worker_d","dist_to_line","distance")))
            if not finite(x,y,d):
                raise ValueError("invalid_worker_coordinates")
            if frame == "lane":
                lx,ly=x,y  # Already robot-relative X, lane-centre Y; no homography.
            elif frame in ("robot","rear_local_ab"):
                if frame=="rear_local_ab":
                    if camera!="rear":
                        raise ValueError("rear_frame_camera_mismatch")
                    x,y=rear_local_to_robot(x,y)
                lx=x*math.cos(theta)-y*math.sin(theta)
                ly=ry+x*math.sin(theta)+y*math.cos(theta)
            else:
                raise ValueError("unknown_or_unregistered_coordinate_frame")
            # Signed distance to the selected outer tape edge must agree.
            if abs(road_side*(line_y-ly)-d)>distance_tolerance+1e-9:
                raise ValueError("worker_distance_coordinate_mismatch")
            forecast=w.get("will_enter_20cm")
            if type(forecast) is not bool:
                zone,move=w.get("zone"),w.get("move")
                if zone not in ("observe","approach","block") or move not in ("to_line","away","along","still"):
                    raise ValueError("missing_external_forecast_or_zone_move")
                # Team-defined approach category; no use of confidence as probability.
                forecast=zone=="approach" and move=="to_line" and 0<d<=cfg.APPROACH_DISTANCE+1e-9
            result.append(dict(t=ts,id=wid,x=lx,y=ly,distance=d,
                will_enter_20cm=forecast,valid=True,src="meas",camera=camera,
                dy=w.get("dy"),confidence=w.get("confidence"),
                predicted_distance=w.get("predicted_distance"),
                prediction_horizon=w.get("prediction_horizon")))
            ids.add(wid)
    if not result:
        raise ValueError("empty_worker_batch")
    return result


def _topic_from_module(topics, name):
    if name is None:
        return None
    if not isinstance(name,str) or not hasattr(topics,name):
        raise ValueError(f"unconfirmed_topic:{name}")
    return getattr(topics,name)


class TeamMQReader:
    """Read the actual interface.recv API and its publication-time cache.

    Publication time is only transport freshness, not camera acquisition time.
    Preserve the payload untouched; guard inputs still need their source t.
    The caller owns the MQ instance and must use it on its owning thread.
    """
    def __init__(self, mq, cache, recv_fn, *, clock=time.monotonic, check_fn=None):
        self.mq, self.cache, self.recv_fn, self.clock = mq, cache, recv_fn, clock
        self.check_fn = check_fn

    def read(self, topic):
        data = self.recv_fn(self.mq, self.cache, topic,
                            timeout=cfg.MQ_TRANSPORT_TIMEOUT)
        msg = self.cache.get(topic)
        age = None
        if isinstance(msg, dict):
            try:
                age = self.clock() - float(msg["timestamp"])
                if not math.isfinite(age):
                    age = None
            except (TypeError, ValueError, KeyError, OverflowError):
                pass
        fresh = (data is not None and age is not None
                 and 0 <= age <= cfg.MQ_TRANSPORT_TIMEOUT)
        errors = []
        if fresh and self.check_fn is not None:
            if not isinstance(data, dict):
                errors = ["payload is not an object"]
            else:
                try:
                    errors = list(self.check_fn(topic, data))
                except (KeyError, TypeError, ValueError, AttributeError) as exc:
                    errors = [f"schema check failed: {exc}"]
        return {"topic": topic, "fresh": fresh,
                "schema_valid": None if not fresh or self.check_fn is None else not errors,
                "schema_errors": errors, "publication_age_s": age,
                "data": data if fresh and not errors else None}

    def receive(self, mq, cache, topic):
        if mq is not self.mq or cache is not self.cache:
            raise ValueError("MQ reader instance/cache mismatch")
        return self.read(topic)["data"]


def merge_tracking_workers(messages, *, now_ts, line_y, road_side,
                           max_age=cfg.MQ_MAX_AGE,
                           horizon=cfg.MQ_TRACKING_FORECAST_HORIZON,
                           distance_tolerance=cfg.MQ_TRACKING_LINE_TOLERANCE):
    """Join four strict tracking payloads by identical t and identical ID set.

    X and Y are already in the common frame. Never reuse perception IDs or
    apply camera offsets/rotation again. Invisible workers remain in the batch
    but cannot authorize a measured position or release.
    """
    from prediction_side import entry_time_20cm

    def number(value):
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value)):
            raise ValueError("invalid_tracking_number")
        return float(value)

    now, line, max_age, horizon, distance_tolerance = map(
        number, (now_ts, line_y, max_age, horizon, distance_tolerance))
    if (road_side not in (-1, 1) or max_age <= 0 or horizon <= 0
            or distance_tolerance < 0):
        raise ValueError("invalid_tracking_configuration")
    batches = {}
    snapshot_t = None
    for name in cfg.MQ_TRACKING_TOPIC_NAMES:
        message = messages.get(name)
        if not isinstance(message, dict):
            raise ValueError("missing_tracking_topic:" + name)
        t = number(message.get("t"))
        if not 0 <= now - t <= max_age + 1e-9:
            raise ValueError("stale_tracking_topic:" + name)
        if snapshot_t is None:
            snapshot_t = t
        elif t != snapshot_t:
            raise ValueError("unsynchronized_tracking_topics")
        rows = message.get("workers")
        if not isinstance(rows, list):
            raise ValueError("invalid_tracking_worker_list:" + name)
        index = {}
        for row in rows:
            if not isinstance(row, dict) or type(row.get("id")) is not int:
                raise ValueError("invalid_tracking_id:" + name)
            if row["id"] in index:
                raise ValueError("duplicate_tracking_id:" + name)
            index[row["id"]] = row
        if batches and set(index) != set(next(iter(batches.values()))):
            raise ValueError("tracking_id_sets_differ")
        batches[name] = index

    position, visible, distance, line_time = (batches[n] for n in cfg.MQ_TRACKING_TOPIC_NAMES)
    observations = []
    for wid, row in position.items():
        x, y = number(row.get("x")), number(row.get("y"))
        seen = visible[wid].get("visible")
        if type(seen) is not bool:
            raise ValueError("unknown_worker_visibility")
        d = number(distance[wid].get("dist_to_line"))
        if d < 0:
            raise ValueError("negative_reported_line_distance")
        if "time_to_line" not in line_time[wid]:
            raise ValueError("missing_worker_line_time")
        ttl = line_time[wid]["time_to_line"]
        if ttl is not None:
            ttl = number(ttl)
            if ttl < 0:
                raise ValueError("negative_worker_line_time")
        # Coordinates are only a consistency/sign check, not a substitute
        # for the tracker distance. Tracker distance may be zero after crossing.
        signed_geometry = road_side * (line - y)
        if (abs(abs(signed_geometry) - d) > distance_tolerance
                and not (signed_geometry <= 0 and d == 0)):
            raise ValueError("tracking_line_reference_mismatch")
        if ttl == 0 and signed_geometry > distance_tolerance:
            raise ValueError("inconsistent_crossing_status")
        signed_distance = -d if signed_geometry <= 0 else d
        if ttl == 0:
            signed_distance = min(0.0, signed_distance)
        entry = entry_time_20cm(signed_distance, ttl)
        observations.append(dict(t=snapshot_t, id=wid, x=x, y=y,
            distance=signed_distance, dist_to_line=d, visible=seen,
            time_to_line=ttl, time_to_20cm=entry,
            valid=seen, src="meas" if seen else "pred",
            will_enter_20cm=entry is not None and entry <= horizon + 1e-9,
            prediction_horizon=horizon))
    return observations


def tracking_payload_preview(states, *, now_ts, line_y, road_side):
    """Read-only diagnostics; no motor, publication, auto release or ID fusion."""
    try:
        messages = {}
        for name in cfg.MQ_TRACKING_TOPIC_NAMES:
            state = states.get(name, {})
            if state.get("fresh") is not True or state.get("schema_valid") is not True:
                raise ValueError("waiting_for:" + name)
            messages[name] = state["data"]
        rows = merge_tracking_workers(messages, now_ts=now_ts, line_y=line_y,
                                      road_side=road_side)
    except (TypeError, ValueError, KeyError, OverflowError) as exc:
        return dict(valid=False, reason=str(exc), workers=[], selected=None,
                    motion_authorized=False)
    try:
        selected, _ = select_most_dangerous(rows, now_ts=now_ts, max_age=cfg.MQ_MAX_AGE)
        return dict(valid=True, reason="tracking_ready", workers=rows,
                    selected=selected.to_dict(), motion_authorized=False)
    except (TypeError, ValueError, OverflowError) as exc:
        return dict(valid=False, reason=str(exc), workers=rows, selected=None,
                    motion_authorized=False)


def team_payload_preview(states, *, line_y=None, road_side=None, now_ts=None):
    """Passive preview of the strict WORKERS/LANE/ULTRASONICS/TARGET schema.

    No synthesized acquisition timestamp, velocity, heading or corridor-clear.
    Candidates are ranked by *current signed distance only* when a boundary
    is configured. TARGET's velocity belongs only to its own ID.
    This is not a motion decision or a certified sensor-valid flag.
    """
    def payload(name):
        state = states.get(name, {})
        if not isinstance(state, dict) or state.get("fresh") is not True:
            return {}
        if state.get("schema_valid") is False:
            return {}
        data = state.get("data")
        return data if isinstance(data, dict) else {}

    def number(v):
        return (isinstance(v, (int, float)) and not isinstance(v, bool)
                and math.isfinite(v))

    workers, lane = payload("WORKERS"), payload("LANE")
    sonar, target = payload("ULTRASONICS"), payload("TARGET")
    rows, ids, batch_valid = [], set(), True
    items = workers.get("workers")
    if not isinstance(items, list):
        batch_valid = False
    else:
        for row in items:
            if (not isinstance(row, dict) or type(row.get("id")) is not int
                    or row["id"] in ids or not number(row.get("x"))
                    or not number(row.get("y"))):
                batch_valid = False
                break
            ids.add(row["id"])
            x, y = float(row["x"]), float(row["y"])
            rec = dict(id=row["id"], x=x, y=y,
                       left_outer_signed_distance=cfg.LEFT_TAPE_OUTER_Y-y,
                       right_outer_signed_distance=y-cfg.RIGHT_TAPE_OUTER_Y)
            if (road_side in (-1,1) and number(line_y)
                    and math.isclose(line_y, road_side*cfg.BOARD_WIDTH/2, abs_tol=1e-9)):
                rec["signed_distance"] = road_side*(line_y-y)
                rec["in_20cm_zone"] = rec["signed_distance"] <= .20
            rows.append(rec)
    nearest = None
    if not batch_valid:
        rows = []
    elif rows and all("signed_distance" in row for row in rows):
        nearest = min(rows, key=lambda r:(r["signed_distance"],r["id"]))["id"]

    right_m = sonar.get("side_d")
    # 4 m is the sensor limit and cannot establish a clear measurement;
    # zero is ambiguous and must not be treated as valid clearance.
    right_cm = float(right_m)*100.0 if number(right_m) and 0 <= right_m <= 4 else None
    near = None if right_cm is None or right_cm >= 400 else right_cm <= cfg.ULTRASONIC_ALERT_DISTANCE_CM

    return dict(worker_batch_valid=batch_valid, workers=rows,
                tracking=(tracking_payload_preview(states, now_ts=now_ts,
                           line_y=line_y, road_side=road_side) if now_ts is not None else None),
                nearest_by_signed_distance_id=nearest,
                ranking="current_signed_distance_only",
                robot_y=lane.get("robot_y"), robot_d=lane.get("robot_d"),
                lane_detected=lane.get("lane_detected"),
                target=target or None,
                right_reported_distance_cm=right_cm,
                reported_near_5cm=near,
                source_measurement_validated=False,
                motion_authorized=False)


class MQGuardAdapter:
    """Receive with recv(mq, cache, topic); emit a proposal, never drive motors.

    Construct once inside behavior_manager with the existing MQ and cache.
    Pass explicit real topics or use from_team() after configuring topic names.
    The manager owns clock synchronization, actuators, command arbitration and
    watchdog. Publish only when the team explicitly confirms the output schema.
    """

    def __init__(self, bridge, *, mq, cache, recv_fn, worker_topic=None,
                 worker_topics=None, robot_topic=None, ultrasonic_topic=None,
                 output_topic=None, send_fn=None, publish=False, tracking_topics=None):
        if not callable(recv_fn):
            raise TypeError("recv_fn must be callable")
        if (worker_topic is None) == (worker_topics is None):
            raise ValueError("specify combined WORKER or separate camera topics")
        if worker_topics is not None:
            if set(worker_topics)!={"front","rear"} or any(v is None for v in worker_topics.values()):
                raise ValueError("front_and_rear_topics_required")
            if worker_topics["front"]==worker_topics["rear"]:
                raise ValueError("distinct_camera_topics_required")
        if publish and (output_topic is None or not callable(send_fn)):
            raise ValueError("confirmed_output_topic_and_send_required")
        self.bridge,self.mq,self.cache,self.recv=bridge,mq,cache,recv_fn
        self.worker_topic,self.worker_topics=worker_topic,worker_topics
        self.robot_topic,self.ultrasonic_topic=robot_topic,ultrasonic_topic
        self.output_topic,self.send,self.publish=output_topic,send_fn,publish
        self.last_ts=None
        self.tracking_topics=tracking_topics
        if tracking_topics is not None and set(tracking_topics) != set(cfg.MQ_TRACKING_TOPIC_NAMES):
            raise ValueError("four_tracking_topics_required")

    @classmethod
    def from_team(cls, bridge, *, mq, cache, send_fn=None, publish=False):
        """Use real team's modules, but never guess MQ constructor or topics."""
        from communication.interface import recv
        from communication import topics
        present = [hasattr(topics,name) for name in cfg.MQ_TRACKING_TOPIC_NAMES]
        if any(present) and not all(present):
            raise ValueError("incomplete_tracking_topic_schema")
        ft=_topic_from_module(topics,cfg.MQ_FRONT_WORKER_TOPIC_NAME)
        rt=_topic_from_module(topics,cfg.MQ_REAR_WORKER_TOPIC_NAME)
        separate=None if ft is None and rt is None else {"front":ft,"rear":rt}
        if publish:
            # Topic is known; speed units, coordinate frame and receiver behavior
            # remain unspecified. Never publish an unverified motion message.
            raise ValueError("no guard output topic in current FIELDS; receiver contract required")
        reader = TeamMQReader(mq, cache, recv, check_fn=getattr(topics, "check", None))
        # Strict FIELDS omits source timestamps and heading. step() will reject
        # that incomplete input, never synthesize fields to enable drive.
        return cls(bridge,mq=mq,cache=cache,recv_fn=reader.receive,
            worker_topic=None if separate is not None else _topic_from_module(topics,cfg.MQ_WORKER_TOPIC_NAME),
            worker_topics=separate,robot_topic=_topic_from_module(topics,cfg.MQ_ROBOT_TOPIC_NAME),
            ultrasonic_topic=_topic_from_module(topics,cfg.MQ_ULTRASONIC_TOPIC_NAME),
            output_topic=_topic_from_module(topics,cfg.MQ_GUARD_OUTPUT_TOPIC_NAME),
            send_fn=send_fn,publish=publish,
            tracking_topics={name:getattr(topics,name) for name in cfg.MQ_TRACKING_TOPIC_NAMES}
            if all(hasattr(topics,name) for name in cfg.MQ_TRACKING_TOPIC_NAMES) else None)

    def step(self, *, now_ts, robot=None, area_clear=None, ultrasonic=None):
        """Return one validated command proposal using a shared acquisition clock.

        robot/area_clear/ultrasonic may be supplied by behavior_manager directly
        instead of distinct topics. No cached message gets a fabricated time.
        Unknown or near right sensor blocks motion for this integration path.
        """
        try:
            now=float(now_ts)
        except (TypeError,ValueError,OverflowError):
            now=float("nan")
        control=self.bridge.controller
        reason=None
        decision=None
        warning=None
        try:
            if not math.isfinite(now) or (self.last_ts is not None and now<self.last_ts):
                raise ValueError("invalid_adapter_clock")
            self.last_ts=now
            if ultrasonic is None and self.ultrasonic_topic is not None:
                ultrasonic=self.recv(self.mq,self.cache,self.ultrasonic_topic)
            warning=control.update_right_warning_from_message(ultrasonic,now_ts=now)
            if self.tracking_topics is not None:
                tracking_messages={name:self.recv(self.mq,self.cache,topic)
                                   for name,topic in self.tracking_topics.items()}
                if cfg.MQ_TRACKING_FRAME_VERIFIED is not True:
                    raise ValueError("tracking_frame_or_clock_unverified")
                observations=merge_tracking_workers(tracking_messages, now_ts=now,
                    line_y=self.bridge.prediction.line_y, road_side=self.bridge.prediction.side,
                    max_age=min(cfg.MQ_MAX_AGE,self.bridge.prediction.max_age))
                messages=[]
            elif self.worker_topics is None:
                message=self.recv(self.mq,self.cache,self.worker_topic)
                messages=[(message,None)]
                if isinstance(message,dict):
                    if robot is None: robot=message.get("robot")
                    if area_clear is None: area_clear=message.get("area_clear")
            else:
                messages=[(self.recv(self.mq,self.cache,topic),camera)
                          for camera,topic in self.worker_topics.items()]
            if robot is None and self.robot_topic is not None:
                robot=self.recv(self.mq,self.cache,self.robot_topic)
            if isinstance(robot,dict):
                robot=dict(robot)
                if "ok" not in robot and type(robot.get("lane_detected")) is bool:
                    robot["ok"]=robot["lane_detected"]
                if area_clear is None:
                    area_clear=robot.get("area_clear")
            if type(area_clear) is not bool:
                raise ValueError("missing_corridor_clear_status")
            if not warning.sensor_valid:
                raise ValueError("right_ultrasonic_unknown_or_stale")
            if warning.proximity_detected:
                raise ValueError("right_ultrasonic_near")
            if self.tracking_topics is None:
                observations=adapt_mq_workers(messages,robot,now_ts=now,
                    line_y=self.bridge.prediction.line_y,road_side=self.bridge.prediction.side,
                    max_age=min(cfg.MQ_MAX_AGE,self.bridge.prediction.max_age),
                    distance_tolerance=control.allowance)
            decision=self.bridge.update(observations,robot,now_ts=now,area_clear=area_clear)
            c=decision.control
            reason=decision.reason if not decision.valid else c.reason
        except Exception as exc:
            # No implicit fallback to NORMAL; preserve STOP latch.
            reason=str(exc) or type(exc).__name__
            q=self.bridge.prediction.update(None,None,None,now,detected=False)
            c=control.update(q,None,robot_valid=False,area_clear=False)
        if warning is None and math.isfinite(now):
            try:
                warning=control.update_right_warning(None,now_ts=now)
            except ValueError:
                pass
        selected=None if decision is None else decision.selected
        cmd=(0,0,0) if c.mode in ("NORMAL","STOP","RELEASE") else tuple(c.cmd)
        output=dict(t=now if math.isfinite(now) else None, mode=c.mode, reason=reason,
            valid=bool(decision is not None and decision.valid and c.mode!="STOP"),
            worker_id=None if selected is None else selected.id,
            worker_x=None if selected is None else selected.x,
            worker_y=None if selected is None else selected.y,
            worker_d=None if selected is None else selected.distance,
            target_x=None if c.target is None else c.target[0],
            target_y=None if c.target is None else c.target[1],
            pwm_x=cmd[0],pwm_y=cmd[1],pwm_z=cmd[2],alarm=c.alarm,
            takeover=c.takeover,
            right_distance_cm=None if warning is None else warning.distance_cm,
            right_sensor_valid=False if warning is None else warning.sensor_valid,
            proximity_detected=None if warning is None else warning.proximity_detected,
            buzzer_on=False if warning is None else warning.buzzer_on,
            red_led_on=False if warning is None else warning.red_led_on,
            proposal_only=True,motion_authorized=False)
        if self.publish:
            # External receiver must understand proposal_only, not treat as final drive.
            self.send(self.mq,self.output_topic,**output)
        return output
