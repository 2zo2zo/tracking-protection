"""Validate the upstream worker batch and run our risk selector and guard.
Load and validate existing front calibration; no calibration estimation,
ID tracking or duplicate coordinate conversion.
All coordinates are already in the common lane frame, X relative to robot.
"""
from dataclasses import dataclass
import math
from pathlib import Path
import importlib.util
import sys
import config as cfg
from prediction_side import PredictionSide, SelectedWorker, select_most_dangerous
from cutin_side import CutinSide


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
        candidates = (here.parent / "coordinate" / name, here / name)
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


def load_coordinate_provider():
    """Use the team's coordinate/coordinate.py, or existing standalone copy."""
    here = Path(__file__).resolve().parent
    paths = (here.parent / "coordinate" / "coordinate.py", here / "coordinate.py")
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
