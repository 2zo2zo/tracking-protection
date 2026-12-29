"""Risk selection and guard requests using upstream observations only.

No ID tracking, coordinate transformation, distance calculation or forecast.
"""
from dataclasses import dataclass
import math
from numbers import Integral

CUTIN_DISTANCE = 0.20


def entry_time_20cm(distance, time_to_line):
    """Convert upstream line arrival time to 20cm entry time [s].

    Constant closing rate assumption; None means not approaching. This is
    a decision threshold conversion, not a new worker tracking model.
    """
    if (isinstance(distance, bool) or not isinstance(distance, (int, float))
            or not math.isfinite(distance)):
        raise ValueError("invalid_worker_distance")
    if time_to_line is not None and (
            isinstance(time_to_line, bool)
            or not isinstance(time_to_line, (int, float))
            or not math.isfinite(time_to_line) or time_to_line < 0):
        raise ValueError("invalid_line_time")
    if distance <= CUTIN_DISTANCE + 1e-9 or time_to_line == 0:
        return 0.0
    if time_to_line is None:
        return None
    return time_to_line * ((distance - CUTIN_DISTANCE) / distance)


def _field(obj, key):
    return obj.get(key) if isinstance(obj, dict) else getattr(obj, key, None)


@dataclass(frozen=True)
class SelectedWorker:
    t: float
    id: int
    x: float
    y: float
    distance: float
    will_enter_20cm: bool
    risk_level: str
    priority: int
    predicted_distance: float | None = None
    prediction_horizon: float | None = None

    def to_dict(self):
        """Data transmitted to the next guard/control module, metres."""
        return dict(t=self.t, id=self.id, x=self.x, y=self.y,
                    distance=self.distance, risk_level=self.risk_level,
                    will_enter_20cm=self.will_enter_20cm)


def select_most_dangerous(observations, *, now_ts, max_age=.25,
                          snapshot_t=None, danger_distance=CUTIN_DISTANCE):
    """Return selected worker plus validated batch; no risk input is inferred.

    Rank: crossed line > within the configured danger distance >
    externally forecast entry > normal.
    Within a tier, smaller signed supplied distance wins; exact ties use ID.
    An invalid/missing/stale observation invalidates the entire batch because
    it could belong to the most at-risk worker. Empty batch is not proof of
    a clear scene. Coordinates and all distances come from upstream.
    """
    now = float(now_ts)
    if not math.isfinite(now) or not math.isfinite(max_age) or max_age <= 0:
        raise ValueError("invalid_selection_time")
    if isinstance(danger_distance, bool):
        raise ValueError("invalid_danger_distance")
    try:
        danger_distance = float(danger_distance)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("invalid_danger_distance") from exc
    if not math.isfinite(danger_distance) or danger_distance <= 0:
        raise ValueError("invalid_danger_distance")
    if snapshot_t is not None and not math.isfinite(float(snapshot_t)):
        raise ValueError("invalid_selection_time")
    if observations is None or isinstance(observations, (dict, str, bytes)):
        raise ValueError("worker_batch_required")
    candidates, ids = [], set()
    for obs in observations:
        wid = _field(obs, "id")
        if not isinstance(wid, Integral) or isinstance(wid, bool) or wid in ids:
            raise ValueError("invalid_or_duplicate_worker_id")
        if _field(obs, "valid") is not True or _field(obs, "src") != "meas":
            raise ValueError("no_fresh_worker_measurement")
        if type(_field(obs, "will_enter_20cm")) is not bool:
            raise ValueError("missing_external_forecast")
        t, x, y, d = map(float, (_field(obs, k) for k in ("t", "x", "y", "distance")))
        if not all(map(math.isfinite, (t,x,y,d))):
            raise ValueError("invalid_worker_observation")
        if snapshot_t is None:
            snapshot_t = t
        if not 0 <= now-t <= max_age + 1e-9 or abs(t-float(snapshot_t)) > 1e-9:
            raise ValueError("stale_or_unsynchronized_snapshot")
        forecast = _field(obs,"will_enter_20cm")
        pd, ph = _field(obs,"predicted_distance"), _field(obs,"prediction_horizon")
        pd = None if pd is None else float(pd)
        ph = None if ph is None else float(ph)
        if ((pd is not None and not math.isfinite(pd))
                or (ph is not None and (not math.isfinite(ph) or ph <= 0))):
            raise ValueError("invalid_external_forecast")
        if d <= 0:
            rank, level = 0, "LINE_CROSSED"
        elif d <= danger_distance + 1e-9:
            rank, level = 1, "DANGER"
        elif forecast:
            rank, level = 2, "WARNING"
        else:
            rank, level = 3, "NORMAL"
        candidates.append(SelectedWorker(t, int(wid), x, y, d, forecast,
                                         level, rank, pd, ph))
        ids.add(wid)
    if not candidates:
        raise ValueError("empty_worker_batch")
    selected = min(candidates, key=lambda w: (w.priority, w.distance, w.id))
    return selected, tuple(candidates)


@dataclass(frozen=True)
class PredictionResult:
    distance: float | None
    cutin_request: bool
    clear_confirmed: bool
    stop_request: bool
    reason: str
    worker_position: tuple | None = None
    worker_id: int | None = None
    predicted_distance: float | None = None
    prediction_horizon: float | None = None


class PredictionSide:
    """Keep a selected risk active until measured retreat and clear hold pass."""
    def __init__(self, line_y, road_side, clear_distance=.25,
                 clear_hold=.5, max_age=.25, *, approach_distance=None,
                 activation_distance=CUTIN_DISTANCE):
        if (road_side not in (-1, 1)
                or not all(map(math.isfinite, (line_y, clear_distance,
                                               clear_hold, max_age,
                                               activation_distance)))
                or activation_distance <= 0
                or clear_distance <= activation_distance
                or clear_hold < 0 or max_age <= 0):
            raise ValueError("invalid geometry or timing")
        if approach_distance is not None and (
                not math.isfinite(approach_distance) or approach_distance <= clear_distance):
            raise ValueError("invalid approach distance")
        self.approach_distance = approach_distance
        self.activation_distance = activation_distance
        self.line_y, self.side = line_y, road_side
        self.clear_distance, self.clear_hold, self.max_age = (
            clear_distance, clear_hold, max_age
        )
        self.reset()

    def reset(self):
        self.last_t = None
        self.worker_id = None
        self.clear_since = None
        self.closest = None
        self.risk_latched = False

    def update(self, worker_pos, timestamp, worker_id, now_ts, *,
               distance=None, will_enter_20cm=None, detected=True,
               predicted_distance=None, prediction_horizon=None):
        def invalid(reason):
            self.clear_since = None
            self.closest = None
            return PredictionResult(None, False, False, True, reason)

        try:
            if (detected is not True or not isinstance(worker_id, Integral)
                    or isinstance(worker_id, bool)):
                return invalid("invalid_detection")
            x, y = map(float, worker_pos)
            t, now, d = map(float, (timestamp, now_ts, distance))
            if not all(map(math.isfinite, (x, y, t, now, d))):
                return invalid("invalid_external_input")
            if not 0 <= now - t <= self.max_age:
                return invalid("stale_detection")
            if self.last_t is not None and t <= self.last_t:
                return invalid("non_increasing_timestamp")
            if type(will_enter_20cm) is not bool:
                return invalid("missing_external_forecast")
            pd = None if predicted_distance is None else float(predicted_distance)
            ph = None if prediction_horizon is None else float(prediction_horizon)
            if ((pd is not None and not math.isfinite(pd))
                    or (ph is not None and (not math.isfinite(ph) or ph <= 0))):
                return invalid("invalid_external_forecast")
        except (ValueError, TypeError, OverflowError):
            return invalid("invalid_external_input")

        # A changed target is a handoff, not an ID tracking/association task.
        changed = self.worker_id is not None and worker_id != self.worker_id
        gap = self.last_t is not None and t - self.last_t > self.max_age
        self.worker_id, self.last_t = int(worker_id), t
        if changed or gap:
            return invalid("id_change_or_gap")

        def result(request, clear, stop, reason):
            return PredictionResult(d, request, clear, stop, reason,
                                    (x, y), int(worker_id), pd, ph)

        if d <= 0:
            self.clear_since = None
            self.closest = None
            self.risk_latched = True
            return result(True, False, True, "line_crossed")

        # Use upstream distance and upstream boolean, without computing
        # distance from coordinates or extrapolating worker motion.
        inside = d <= self.activation_distance + 1e-9
        upstream_request = inside or will_enter_20cm
        if upstream_request:
            self.risk_latched = True
        # A stopped worker has not moved back. Require retreat from the
        # closest observed point, bounding the threshold only when that
        # point lies inside the configured approach zone.
        clear_at = self.clear_distance
        if upstream_request or self.risk_latched or self.closest is not None:
            self.closest = d if self.closest is None else min(self.closest, d)
            retreat = self.clear_distance - self.activation_distance
            clear_at = max(clear_at, self.closest + retreat)
            if (self.approach_distance is not None
                    and self.closest <= self.approach_distance):
                clear_at = min(clear_at, self.approach_distance)
        if not upstream_request and d >= clear_at - 1e-9:
            if self.clear_since is None:
                self.clear_since = t
        else:
            self.clear_since = None
        clear = (self.clear_since is not None
                 and t - self.clear_since >= self.clear_hold - 1e-9)
        if clear:
            self.closest = None
            self.risk_latched = False
        request = upstream_request or (self.risk_latched and not clear)
        inside_reason = ("within_20cm" if self.activation_distance == CUTIN_DISTANCE
                         else "within_guard_distance")
        reason = (inside_reason if inside else
                  "predicted_20cm_entry" if will_enter_20cm else "outside_20cm")
        return result(request, clear, False, reason)
