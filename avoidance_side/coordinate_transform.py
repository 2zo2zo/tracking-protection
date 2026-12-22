"""Pixel -> robot ground plane -> fixed road frame (metres).

Robot frame: x forward, y left; road frame: X along road, Y left.
Ground homographies map UNDISTORTED pixels directly to robot (x,y).
Front/rear extrinsics are included in each homography, not applied twice.
No camera access, localisation, object detection or motor commands here.
"""
from dataclasses import dataclass
from math import cos, sin
import numpy as np


class TransformError(ValueError):
    """Missing calibration or invalid input; never substitute zero."""


def _array(value, shape, label):
    try:
        a = np.asarray(value, dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise TransformError(label) from exc
    if a.shape != shape or not np.isfinite(a).all():
        raise TransformError(label)
    return a


def _points(value, label, minimum=4):
    try:
        a = np.asarray(value, dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise TransformError(label) from exc
    if a.ndim != 2 or a.shape[1] != 2 or len(a) < minimum or not np.isfinite(a).all():
        raise TransformError(label)
    return a


def bbox_ground_point(bbox, image_size):
    """Bottom centre of xyxy box in original image pixels."""
    x1, y1, x2, y2 = _array(bbox, (4,), "invalid_bbox")
    w, h = _array(image_size, (2,), "invalid_image_size")
    # Reject clipped boxes: the true ground contact may be invisible.
    if not (0 < x1 < x2 < w - 1 and 0 < y1 < y2 < h - 1):
        raise TransformError("bbox_outside_or_clipped")
    return np.array([(x1 + x2) / 2, y2])


def robot_to_road(point, robot_pose):
    """robot_pose = (road_X, road_Y, yaw_rad), at image capture time."""
    x, y = _array(point, (2,), "invalid_robot_point")
    X, Y, yaw = _array(robot_pose, (3,), "invalid_robot_pose")
    c, s = cos(yaw), sin(yaw)
    return np.array([X + c*x - s*y, Y + s*x + c*y])


def road_to_robot(point, robot_pose):
    X, Y = _array(point, (2,), "invalid_road_point")
    rx, ry, yaw = _array(robot_pose, (3,), "invalid_robot_pose")
    c, s = cos(yaw), sin(yaw)
    dx, dy = X-rx, Y-ry
    return np.array([c*dx + s*dy, -s*dx + c*dy])


def _homography(value):
    H = _array(value, (3, 3), "missing_or_invalid_homography")
    norm = np.linalg.norm(H)
    if not np.isfinite(norm) or norm == 0 or np.linalg.matrix_rank(H/norm) < 3:
        raise TransformError("singular_homography")
    return H/norm


def _project(H, pixels):
    p = np.column_stack([pixels, np.ones(len(pixels))])
    q = (H @ p.T).T
    # Reject points at/near the projective horizon.
    if not np.isfinite(q).all() or np.any(
        np.abs(q[:, 2]) <= 1e-10 * np.linalg.norm(H[2]) * np.linalg.norm(p, axis=1)
    ):
        raise TransformError("projective_horizon")
    out = q[:, :2] / q[:, 2, None]
    if not np.isfinite(out).all():
        raise TransformError("invalid_projection")
    return out


def _hull(points):
    """Convex hull of calibration pixels, ordered counterclockwise."""
    pts = sorted(set(map(tuple, points)))
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = np.asarray(lower[:-1] + upper[:-1], dtype=float)
    if len(hull) < 3:
        raise TransformError("degenerate_calibration_region")
    return hull


def _inside(point, polygon):
    edge = np.roll(polygon, -1, axis=0) - polygon
    delta = point - polygon
    cross = edge[:, 0]*delta[:, 1] - edge[:, 1]*delta[:, 0]
    return bool(np.all(cross >= -1e-8))


def _normalize(points):
    centre = points.mean(axis=0)
    mean_dist = np.linalg.norm(points-centre, axis=1).mean()
    if mean_dist <= 1e-12:
        raise TransformError("degenerate_calibration_points")
    s = np.sqrt(2)/mean_dist
    T = np.array([[s, 0, -s*centre[0]], [0, s, -s*centre[1]], [0, 0, 1]])
    return (points-centre)*s, T


def fit_homography(pixel_points, ground_points):
    """Fit H from >=4 nondegenerate UNDISTORTED pixel/robot-ground pairs.

    Returns (H, calibration_pixel_hull, fit_rmse_m).
    Fit RMSE is not independent validation; measure withheld points.
    """
    p = _points(pixel_points, "invalid_pixel_points")
    g = _points(ground_points, "invalid_ground_points")
    if len(p) != len(g):
        raise TransformError("calibration_count_mismatch")
    region = _hull(p)
    _hull(g)
    pn, T = _normalize(p)
    gn, U = _normalize(g)
    A = []
    for (u, v), (x, y) in zip(pn, gn):
        A.extend([[-u, -v, -1, 0, 0, 0, x*u, x*v, x],
                  [0, 0, 0, -u, -v, -1, y*u, y*v, y]])
    A = np.asarray(A)
    if np.linalg.matrix_rank(A) < 8:
        raise TransformError("degenerate_calibration_points")
    _, _, Vt = np.linalg.svd(A, full_matrices=True)
    H = _homography(np.linalg.inv(U) @ Vt[-1].reshape(3, 3) @ T)
    # No projective horizon inside the calibrated polygon.
    denominators = np.column_stack([region, np.ones(len(region))]) @ H[2]
    _project(H, region)
    if np.min(denominators) < 0 < np.max(denominators):
        raise TransformError("horizon_inside_calibration_region")
    errors = _project(H, p) - g
    rmse = float(np.sqrt(np.mean(np.sum(errors**2, axis=1))))
    return H, region, rmse


def _undistort(pixels, K, D):
    K = _array(K, (3, 3), "missing_or_invalid_camera_matrix")
    try:
        D = np.asarray(D, dtype=float).reshape(-1)
    except (ValueError, TypeError) as exc:
        raise TransformError("missing_or_invalid_distortion") from exc
    if (len(D) not in (4, 5, 8, 12, 14) or not np.isfinite(D).all()
            or K[0, 0] <= 0 or K[1, 1] <= 0
            or not np.allclose(K[2], [0, 0, 1])):
        raise TransformError("invalid_camera_intrinsics")
    try:
        import cv2
    except ImportError as exc:
        raise TransformError("opencv_required_for_raw_pixels") from exc
    try:
        result = cv2.undistortPoints(
            np.asarray(pixels, dtype=float).reshape(-1, 1, 2), K, D, P=K
        ).reshape(-1, 2)
    except cv2.error as exc:
        raise TransformError("undistortion_failed") from exc
    if not np.isfinite(result).all():
        raise TransformError("undistortion_failed")
    return result


def calibrate_raw_pixels(pixel_points, ground_points, K, D):
    """Raw pixel pairs -> corrected pixels -> H, ROI, fitting RMSE."""
    p = _points(pixel_points, "invalid_pixel_points")
    return fit_homography(_undistort(p, K, D), ground_points)


@dataclass(frozen=True)
class TransformResult:
    valid: bool
    reason: str
    camera: str
    robot_position: tuple | None = None  # worker in robot frame
    road_position: tuple | None = None   # worker in fixed road frame


class CoordinateTransformer:
    def __init__(self, config_module=None):
        if config_module is None:
            if __package__:
                from . import config as config_module
            else:
                import config as config_module
        self.cfg = config_module

    def transform(self, camera, pixel, robot_pose, *, image_size,
                  rectified=False, timestamp=None, pose_timestamp=None,
                  max_pose_skew=None):
        """Result for one ground contact pixel. Raw pixels by default.

        image_size=(width,height) must equal calibration capture size.
        rectified=True requires pixels corrected with same K and P=K.
        Pose and frame timestamps must share a clock. Set a measured
        max_pose_skew or leave at None to require equal timestamps.
        """
        try:
            if camera not in ("front", "rear"):
                raise TransformError("unknown_camera")
            prefix = camera.upper()
            get = lambda key: getattr(self.cfg, prefix + "_" + key, None)
            expected = _array((get("CAMERA_WIDTH"), get("CAMERA_HEIGHT_PX")),
                              (2,), "missing_camera_resolution")
            size = _array(image_size, (2,), "invalid_image_size")
            if not np.array_equal(size, expected):
                raise TransformError("image_size_mismatch")
            if timestamp is None or pose_timestamp is None:
                raise TransformError("missing_frame_or_pose_timestamp")
            t, pt = _array((timestamp, pose_timestamp), (2,), "invalid_timestamp")
            skew = 0.0 if max_pose_skew is None else float(max_pose_skew)
            if not np.isfinite(skew) or skew < 0 or abs(t-pt) > skew:
                raise TransformError("pose_timestamp_mismatch")
            H = _homography(get("HOMOGRAPHY"))
            polygon = _hull(_points(get("CALIBRATION_ROI"), "missing_calibration_roi", minimum=3))
            _project(H, polygon)
            den = np.column_stack([polygon, np.ones(len(polygon))]) @ H[2]
            if np.min(den) < 0 < np.max(den):
                raise TransformError("horizon_inside_calibration_region")
            p = _array(pixel, (2,), "invalid_pixel")
            if not (0 <= p[0] < size[0] and 0 <= p[1] < size[1]):
                raise TransformError("pixel_outside_image")
            if not rectified:
                p = _undistort(p[None, :], get("CAMERA_MATRIX"),
                               get("DIST_COEFFS"))[0]
            if not _inside(p, polygon):
                raise TransformError("outside_calibrated_region")
            local = _project(H, p[None, :])[0]
            road = robot_to_road(local, robot_pose)
            if not np.isfinite(road).all():
                raise TransformError("invalid_road_position")
            return TransformResult(True, "ok", camera, tuple(local), tuple(road))
        except (TransformError, ValueError, TypeError, OverflowError, np.linalg.LinAlgError) as exc:
            return TransformResult(False, str(exc), str(camera))

    def transform_bbox(self, camera, bbox, robot_pose, **kwargs):
        """Box (x1,y1,x2,y2) -> bottom centre -> road position."""
        try:
            pixel = bbox_ground_point(bbox, kwargs.get("image_size"))
        except TransformError as exc:
            return TransformResult(False, str(exc), str(camera))
        return self.transform(camera, pixel, robot_pose, **kwargs)
