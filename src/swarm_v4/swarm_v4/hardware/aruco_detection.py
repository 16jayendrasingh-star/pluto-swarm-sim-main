"""ArUco detection and square-marker pose, ported from the validated D455f tracker (d455f_aruco_ros2).

Function-by-function source (reference file -> here):
  realsense_aruco_json.py   dictionary_for, detector_for, marker_center, detect_markers
  d455f_aruco_swarm.py      long-range detector parameters (process), reread_marker, search, recover_markers,
                            rgb_rectification (-> Rectification), pose_pixels
  swarm_world.py            Pose, square_pose
  d455f_aruco_localization  rotation_distance

The detection logic, thresholds and control flow are the reference's. The only differences come from this camera
being a webcam with an OpenCV lens model, grey frames and (in Docker) OpenCV 4.6:
  * Lens model: the reference reads the RealSense SDK model; here the OpenCV (k1, k2, p1, p2, k3) model of the
    calibration file is used for the same two jobs (ideal pixels for PnP, lens-corrected recovery pass).
  * Grey input: every function accepts a 2-D grey image as well as BGR.
  * OpenCV 4.6: the ArUco shim (state_layer/cv_aruco_compat) has no ArucoDetector.getDictionary(), so the
    dictionary is passed explicitly; Dictionary.identify() is guarded because 4.6 may not expose it.
  * marker_center falls back to the corner mean for a degenerate quad instead of raising (an exception here would
    stop the ROS vision node; the reference catches it one level up and drops the frame).
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import math
import time

import cv2
import numpy as np

from swarm_v4.state_layer import cv_aruco_compat  # noqa: F401  (OpenCV 4.6 ArUco API adapters)


# ----------------------------------------------------------------------------------------------- detection --------
def dictionary_for(name: str):
    if not name.startswith('DICT_') or not hasattr(cv2.aruco, name):
        raise ValueError(f'unknown ArUco dictionary {name!r}')
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def detector_for(dictionary, long_range: bool = True, adaptive_max: int = 53):
    """Reference detector: OpenCV defaults + sub-pixel corners; long-range adds the small-marker tuning.

    adaptive_max=53 is the reference value. hardware/mono_perception passes 43 (windows 3..43 instead of 3..53):
    on synthetic 1080p frames the 53 px window lost a 15 cm floor tag 28 px from the image edge, and dropping it
    changed nothing measurable for the drone markers.
    """
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if long_range:
        parameters.adaptiveThreshWinSizeMin = 3
        parameters.adaptiveThreshWinSizeMax = int(adaptive_max)
        parameters.adaptiveThreshWinSizeStep = 10
        parameters.minMarkerPerimeterRate = .012
        parameters.cornerRefinementWinSize = 3
    return cv2.aruco.ArucoDetector(dictionary, parameters)


def _gray(image):
    return image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)


def marker_center(corners):
    """Projective square centre: intersection of diagonals, not corner mean."""
    points = np.column_stack((np.asarray(corners, dtype=float).reshape(4, 2), np.ones(4)))
    centre = np.cross(np.cross(points[0], points[2]), np.cross(points[1], points[3]))
    if abs(centre[2]) < 1e-8:
        return points[:, :2].mean(axis=0).tolist()          # degenerate quad (reference raises here)
    return (centre[:2] / centre[2]).tolist()


def detect_markers(image, detector):
    corners, ids, _ = detector.detectMarkers(_gray(image))
    if ids is None or len(ids) == 0:
        return []
    ids = np.asarray(ids).ravel()                           # OpenCV 4.x gives (N, 1), 5.x gives (N,)
    counts = Counter(int(i) for i in ids)
    return [{'id': int(i), 'corners': np.asarray(c, dtype=np.float32).reshape(4, 2),
             'center': marker_center(c), 'duplicate': counts[int(i)] > 1}
            for c, i in sorted(zip(corners, ids), key=lambda item: int(item[1]))]


def reread_marker(image, detector, dictionary, predicted, mid):
    """Deskew a small patch, decode the current image, and map its corners back."""
    target = np.float32([[24, 24], [72, 24], [72, 72], [24, 72]])
    transform = cv2.getPerspectiveTransform(np.float32(predicted), target)
    patch = cv2.warpPerspective(image, transform, (96, 96), flags=cv2.INTER_CUBIC)
    for detection in detect_markers(patch, detector):
        if detection['id'] == mid and not detection['duplicate']:
            inverse = cv2.getPerspectiveTransform(target, np.float32(predicted))
            corners = cv2.perspectiveTransform(detection['corners'][None], inverse)[0]
            return dict(detection, corners=corners, center=marker_center(corners))
    # Fit the known pattern to the current pixels and verify its payload again.
    cells = int(getattr(dictionary, 'markerSize', 0)) + 2
    if cells <= 2 or cells > 12:
        return None
    template = np.full((64, 64), 255, np.uint8)
    template[8:56, 8:56] = cv2.aruco.generateImageMarker(dictionary, int(mid), 48)
    gray = np.ascontiguousarray(_gray(patch)[16:80, 16:80])
    try:
        correlation, affine = cv2.findTransformECC(
            template, gray, np.eye(2, 3, dtype=np.float32), cv2.MOTION_AFFINE,
            (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, .001))
    except (cv2.error, TypeError):                           # TypeError: older binding signature
        return None
    if not np.isfinite(correlation) or correlation < .75 or np.linalg.det(affine[:, :2]) <= 0:
        return None
    aligned = cv2.warpAffine(gray, affine, (64, 64), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
    means = cv2.resize(aligned[8:56, 8:56], (cells, cells), interpolation=cv2.INTER_AREA)
    _, bits = cv2.threshold(means, 0, 1, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    if np.ptp(means) < 30 or bits[[0, -1], :].any() or bits[:, [0, -1]].any():
        return None
    try:
        valid, decoded_id, rotation = dictionary.identify(bits[1:-1, 1:-1].copy(), 0.)
    except (AttributeError, cv2.error, TypeError, ValueError):
        return None                                          # OpenCV build without Dictionary.identify
    if not valid or decoded_id != mid or rotation != 0:
        return None
    fitted = cv2.transform((target - 16)[None], affine) + 16
    inverse = cv2.getPerspectiveTransform(target, np.float32(predicted))
    corners = cv2.perspectiveTransform(np.float32(fitted), inverse)[0]
    return dict(id=int(mid), corners=corners, center=marker_center(corners), duplicate=False)


def search(image, detector, dictionary, expected, history, now, full, *, contrast=None, reread_first=True):
    """Use recent image motion to size crops, with immediate full-frame fallback.

    reread_first=True is the reference order (deskewed re-read before the crop detection for markers under 80 px).
    reread_first=False tries the plain crop detection first and keeps the re-read as its fallback: measured on this
    project's ~30 px markers at 1080p, crop corners are more accurate (p95 0.77 vs 1.07 px RMS) and the patch
    re-read near the image border produced a 12 cm position error that the crop detection does not.
    """
    initial = detect_markers(image, detector) if full else []
    if history and (not full or contrast is not None):
        seen = {d['id'] for d in initial}
        detections = list(initial)
        height, width = image.shape[:2]
        for mid in expected:
            if mid in seen or mid not in history:
                continue
            stamp, corners, velocity = history[mid]
            dt = now - stamp
            if dt > (.5 if contrast is not None else .15):
                break
            shift = velocity * dt
            small = contrast is not None and np.max(np.ptp(corners, axis=0)) < 80
            if small and reread_first:
                decoded = reread_marker(image, detector, dictionary, corners + shift, mid)
                if decoded is not None:
                    detections.append(decoded)
                    continue
            padding = 18 + np.linalg.norm(shift) * .5 + 160 * dt
            low = np.floor((corners + shift).min(axis=0) - padding).astype(int)
            high = np.ceil((corners + shift).max(axis=0) + padding).astype(int)
            x, y = np.maximum(low, 0)
            right, bottom = np.minimum(high, [width, height])
            if right - x < 16 or bottom - y < 16:
                break
            candidates = [d for d in detect_markers(image[y:bottom, x:right], detector)
                          if d['id'] == mid and not d['duplicate']]
            if not candidates and small and not reread_first:
                decoded = reread_marker(image, detector, dictionary, corners + shift, mid)
                if decoded is not None:
                    detections.append(decoded)
                    continue
            if not candidates and contrast is not None:
                candidates = [d for d in recover_markers(image[y:bottom, x:right], detector, contrast, None,
                                                         {mid}, upscale=True) if not d['duplicate']]
            if len(candidates) != 1:
                break
            d = candidates[0]
            d['corners'] = d['corners'] + np.array([x, y], dtype=np.float32)
            d['center'] = (np.asarray(d['center']) + [x, y]).tolist()
            detections.append(d)
        else:
            return detections
    if full:
        return detections if history and contrast is not None else initial
    if history and detections:
        seen = {d['id'] for d in detections}
        return detections + [d for d in detect_markers(image, detector) if d['id'] not in seen]
    return detect_markers(image, detector)


class Rectification:
    """Lens-corrected view for the recovery pass (reference: rgb_rectification) with the OpenCV lens model.

    `maps` take each ideal (undistorted) pixel to its native pixel; `native()` maps ideal corners back so that
    telemetry, crop history and pose all stay in native image coordinates.
    """

    def __init__(self, K, D, width: int, height: int):
        self.K = np.asarray(K, float)
        self.D = np.asarray(D, float).ravel()
        self.maps = cv2.initUndistortRectifyMap(self.K, self.D, None, self.K, (int(width), int(height)),
                                                cv2.CV_16SC2)

    @classmethod
    def for_intrinsics(cls, intr):
        if not np.any(np.asarray(intr.dist, float)):
            return None
        return cls(intr.K, intr.D, intr.width, intr.height)

    def native(self, corners):
        corners = np.asarray(corners, float).reshape(-1, 2)
        rays = np.column_stack(((corners[:, 0] - self.K[0, 2]) / self.K[0, 0],
                                (corners[:, 1] - self.K[1, 2]) / self.K[1, 1], np.ones(len(corners))))
        pixels, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), self.K, self.D)
        return pixels.reshape(-1, 2).astype(np.float32)


def recover_markers(image, detector, contrast, rectification, missing, *, upscale=False):
    """Try a contrast-enhanced, lens-corrected decode for missing IDs."""
    gray = _gray(image)
    if rectification is not None:
        gray = cv2.remap(gray, *rectification.maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    recovered = []
    enhanced = contrast.apply(gray)
    corners, ids, rejected = detector.detectMarkers(enhanced)
    ids = None if ids is None or len(ids) == 0 else np.asarray(ids).ravel()
    counts = Counter(int(mid) for mid in ids) if ids is not None else Counter()
    detections = []
    if ids is not None:
        detections = [dict(id=int(mid), corners=np.asarray(c, dtype=np.float32).reshape(4, 2),
                           center=marker_center(c), duplicate=counts[int(mid)] > 1)
                      for c, mid in zip(corners, ids)]
    remaining = set(missing).difference(d['id'] for d in detections)
    if upscale and remaining:
        # Enlarge candidate regions, keeping full-frame retries bounded at HD resolution.
        height, width = enhanced.shape
        candidates = sorted((np.asarray(c, dtype=np.float32).reshape(-1, 1, 2) for c in (rejected or ())),
                            key=cv2.contourArea, reverse=True)
        retry_deadline = time.monotonic() + .010
        retries = 0
        for candidate in candidates:
            x, y, w, h = cv2.boundingRect(candidate)
            if min(w, h) < 8 or max(w, h) > 180 or max(w, h) > 3 * min(w, h):
                continue
            padding = max(8, int(.4 * max(w, h)))
            left, top = max(0, x - padding), max(0, y - padding)
            crop = enhanced[top:min(height, y + h + padding), left:min(width, x + w + padding)]
            scale = 3 if max(w, h) < 40 else 2
            enlarged = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
            for detection in detect_markers(enlarged, detector):
                if detection['id'] in remaining:
                    c = (detection['corners'] + .5) / scale - .5 + np.float32([left, top])
                    detections.append(dict(detection, corners=c, center=marker_center(c)))
                    remaining.remove(detection['id'])
            if remaining:
                native = gray[top:min(height, y + h + padding), left:min(width, x + w + padding)]
                native = cv2.resize(native, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
                native = cv2.addWeighted(native, 1.6, cv2.GaussianBlur(native, (0, 0), 1), -.6, 0)
                for detection in detect_markers(native, detector):
                    if detection['id'] in remaining:
                        c = (detection['corners'] + .5) / 2 - .5 + np.float32([left, top])
                        detections.append(dict(detection, corners=c, center=marker_center(c)))
                        remaining.remove(detection['id'])
            retries += 1
            if not remaining or retries >= 16 or time.monotonic() >= retry_deadline:
                break
    for detection in detections:
        if detection['id'] not in missing:
            continue
        if rectification is not None:
            # Keep telemetry, ROI history and pose in native image coordinates.
            native = rectification.native(detection['corners'])
            detection = dict(detection, corners=native, center=marker_center(native))
        recovered.append(detection)
    return recovered


# ----------------------------------------------------------------------------------------------- pose -------------
@dataclass
class Pose:
    rotation: np.ndarray  # marker axes expressed in optical camera coordinates
    translation: np.ndarray
    error: float          # RMS corner reprojection distance [px]


def pose_pixels(corners, K, D):
    """Convert native pixels to ideal (undistorted) pixels for OpenCV pose estimation."""
    corners = np.asarray(corners, dtype=float).reshape(-1, 2)
    if not np.any(np.asarray(D, float)):
        return corners
    return cv2.undistortPoints(corners.reshape(-1, 1, 2), np.asarray(K, float), np.asarray(D, float),
                               P=np.asarray(K, float)).reshape(-1, 2)


def square_pose(corners, size, matrix, distortion, max_error=2.0, depth_hint=None, *, relative_error=0.0):
    half = size / 2
    square = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
    corners = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    try:
        _, rotations, translations, _ = cv2.solvePnPGeneric(square, corners, matrix, distortion,
                                                            flags=cv2.SOLVEPNP_IPPE_SQUARE)
    except cv2.error:
        rotations, translations = (), ()

    def valid_poses(rotations, translations, error_limit):
        choices = []
        for rv, tv in zip(rotations, translations):
            r, t = cv2.Rodrigues(rv)[0], np.asarray(tv, float).ravel()
            if not np.isfinite(r).all() or not np.isfinite(t).all() or min((square @ r.T + t)[:, 2]) <= 0:
                continue
            projected, _ = cv2.projectPoints(square, rv, tv, matrix, distortion)
            projected = projected.reshape(4, 2)
            error = float(np.sqrt(np.mean(np.sum((projected - corners) ** 2, axis=1))))
            if error <= error_limit and np.dot(r[:, 2], t) < 0:
                score = error if depth_hint is None else error + abs(t[2] - depth_hint) * 20
                choices.append((score, Pose(r, t, error)))
        return [pose for _, pose in sorted(choices, key=lambda item: item[0])]

    poses = valid_poses(rotations, translations, max_error)
    if poses:
        return poses
    # IPPE can degenerate at exact fronto-parallel symmetry. An iterative
    # fit also minimizes the pixel residual when a print has a slight bend.
    try:
        ok, rv, tv = cv2.solvePnP(square, corners, matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE)
    except cv2.error:
        return []
    mean_side = np.mean(np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1))
    error_limit = max(max_error, min(2 * max_error, relative_error * mean_side))
    return valid_poses([rv], [tv], error_limit) if ok else []


def rotation_distance(a, b):
    cosine = (float(np.sum(a * b)) - 1.) / 2.
    return math.degrees(math.acos(max(-1., min(1., cosine))))
