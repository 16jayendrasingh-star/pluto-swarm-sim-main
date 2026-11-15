"""Overhead webcam model: intrinsics from a calibration file, pose from the mount (optionally from floor tags).

World frame: origin at the centre of the floor, x along the 9 ft side, y along the 7 ft side, z up.
Camera frame: OpenCV optical (x right, y down, z forward). A camera looking straight down with `mount_yaw_deg` = 0
has image-right = world +x and image-down = world -y  (R_cw = NADIR, as in the simulator).
World -> camera:  Xc = R_cw @ (Xw - C).

Calibration file formats accepted by load_intrinsics():
  * ROS camera_info YAML  (image_width, image_height, camera_matrix.data, distortion_coefficients.data)
  * OpenCV FileStorage YAML/XML/JSON (camera_matrix | K | cameraMatrix, dist_coeffs | distortion_coefficients | D |
    distCoeffs, image_width, image_height)
  * plain YAML/JSON: {width, height, fx, fy, cx, cy, dist: [...]}  or  {width, height, K: [[..]], D: [...]}
"""
from __future__ import annotations

import json
import math
import os

import cv2
import numpy as np

from swarm_v4.simulation.rgbd_camera import Intrinsics, NADIR, rot_vec
from swarm_v4.state_layer.rgbd_perception import EstimatedCamera


class CalibrationError(ValueError):
    pass


def _matrix(node):
    """dict {rows, cols, data} | nested list | flat list -> numpy array."""
    if isinstance(node, dict) and 'data' in node:
        a = np.asarray(node['data'], float)
        if 'rows' in node and 'cols' in node:
            a = a.reshape(int(node['rows']), int(node['cols']))
        return a
    return np.asarray(node, float)


def _from_mapping(d: dict) -> Intrinsics:
    def pick(*names):
        for n in names:
            if n in d and d[n] is not None:
                return d[n]
        return None

    width, height = pick('image_width', 'width'), pick('image_height', 'height')
    if width is None or height is None:
        raise CalibrationError('calibration file has no image_width / image_height')
    K = pick('camera_matrix', 'K', 'cameraMatrix')
    if K is not None:
        K = _matrix(K).reshape(3, 3)
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    else:
        try:
            fx, fy, cx, cy = (float(d[k]) for k in ('fx', 'fy', 'cx', 'cy'))
        except KeyError as exc:
            raise CalibrationError('calibration file has neither a camera matrix nor fx/fy/cx/cy') from exc
    D = pick('distortion_coefficients', 'dist_coeffs', 'D', 'distCoeffs', 'dist')
    dist = [0.0] * 5 if D is None else [float(v) for v in _matrix(D).ravel()]
    if len(dist) < 4:
        raise CalibrationError('distortion needs at least 4 coefficients (k1, k2, p1, p2)')
    dist = (dist + [0.0])[:5] if len(dist) < 5 else dist[:5]     # k1, k2, p1, p2, k3 (higher orders dropped)
    return Intrinsics(int(width), int(height), float(fx), float(fy), float(cx), float(cy), tuple(dist))


def _from_filestorage(path: str) -> Intrinsics:
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise CalibrationError(f'cannot open calibration file {path}')
    try:
        d = {}
        for name in ('camera_matrix', 'K', 'cameraMatrix', 'dist_coeffs', 'distortion_coefficients', 'D',
                     'distCoeffs'):
            node = fs.getNode(name)
            if not node.empty():
                m = node.mat()
                if m is not None:
                    d[name] = m
        for name in ('image_width', 'image_height', 'width', 'height'):
            node = fs.getNode(name)
            if not node.empty():
                d[name] = node.real()
    finally:
        fs.release()
    return _from_mapping(d)


def check_intrinsics(intr: Intrinsics) -> Intrinsics:
    vals = (intr.fx, intr.fy, intr.cx, intr.cy, *intr.dist)
    if not all(math.isfinite(v) for v in vals):
        raise CalibrationError('calibration contains non-finite values')
    if intr.width < 64 or intr.height < 64 or intr.fx <= 0 or intr.fy <= 0:
        raise CalibrationError('calibration has an impossible image size or focal length')
    if not (0 < intr.cx < intr.width and 0 < intr.cy < intr.height):
        raise CalibrationError('principal point lies outside the image')
    if not 0.5 < intr.fx / intr.fy < 2.0:
        raise CalibrationError('fx and fy differ by more than a factor of two')
    return intr


def load_intrinsics(path: str) -> Intrinsics:
    if not path or not os.path.isfile(path):
        raise CalibrationError(f'calibration file not found: {path!r}')
    with open(path, 'r', encoding='utf-8', errors='replace') as f:
        text = f.read()
    head = text.lstrip()[:20]
    try:
        if head.startswith('%YAML') or head.startswith('<?xml') or '!!opencv-matrix' in text:
            intr = _from_filestorage(path)
        elif head.startswith('{'):
            intr = _from_mapping(json.loads(text))
        else:
            import yaml
            data = yaml.safe_load(text)
            if not isinstance(data, dict):
                raise CalibrationError('calibration file is not a mapping')
            intr = _from_mapping(data)
    except CalibrationError:
        raise
    except Exception as exc:                       # malformed numbers, wrong shapes, YAML errors ...
        raise CalibrationError(f'cannot read calibration file {path}: {exc}') from exc
    return check_intrinsics(intr)


def nominal_intrinsics(width: int, height: int, hfov_deg: float) -> Intrinsics:
    """Pinhole model from the horizontal field of view only (no distortion). A stand-in, not a calibration."""
    f = width / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
    return Intrinsics(int(width), int(height), f, f, (width - 1) / 2.0, (height - 1) / 2.0, (0.0,) * 5)


def scale_intrinsics(intr: Intrinsics, width: int, height: int, tolerance: float = 0.01) -> Intrinsics:
    """Intrinsics for the same lens at another resolution with the SAME aspect ratio (a pure resize).

    A different aspect ratio means the sensor was cropped in an unknown way: refuse rather than guess.
    """
    if (width, height) == (intr.width, intr.height):
        return intr
    sx, sy = width / intr.width, height / intr.height
    if abs(sx / sy - 1.0) > tolerance:
        raise CalibrationError(f'frames are {width}x{height} but the calibration is {intr.width}x{intr.height}: '
                               f'different aspect ratio, the calibration cannot be rescaled')
    return Intrinsics(int(width), int(height), intr.fx * sx, intr.fy * sy,
                      (intr.cx + 0.5) * sx - 0.5, (intr.cy + 0.5) * sy - 0.5, tuple(intr.dist))


def hfov_deg(intr: Intrinsics) -> float:
    return math.degrees(2.0 * math.atan(intr.width / (2.0 * intr.fx)))


def mount_pose(cam_cfg: dict):
    """(C, R_cw) of the configured mount."""
    C = np.array([float(cam_cfg['mount_x_m']), float(cam_cfg['mount_y_m']), float(cam_cfg['mount_height_m'])])
    yaw = math.radians(float(cam_cfg['mount_yaw_deg']))
    c, s = math.cos(yaw), math.sin(yaw)
    Rz_inv = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])       # world -> yaw-aligned
    tx, ty = (math.radians(float(v)) for v in cam_cfg['mount_tilt_deg'])
    return C, rot_vec([tx, ty, 0.0]) @ NADIR @ Rz_inv


def build_camera(cfg: dict, intr: Intrinsics, pose=None, nominal: bool = False) -> EstimatedCamera:
    """EstimatedCamera for the perception code. `pose` = (C, R_cw) overrides the configured mount."""
    C, R_cw = pose if pose is not None else mount_pose(cfg['camera'])
    p = cfg['perception']
    grow = 2.0 if nominal else 1.0                 # a nominal lens model is trusted less
    return EstimatedCamera(intr, np.asarray(C, float), np.asarray(R_cw, float), 0.0,
                           float(p['calib_sigma_xy_m']) * grow, float(p['calib_sigma_z_m']) * grow,
                           {'intrinsics': 'nominal' if nominal else 'calibrated',
                            'extrinsics': 'configured mount' if pose is None else 'floor tags'})


def floor_tag_corners(x: float, y: float, size: float) -> np.ndarray:
    """World corners (z = 0) of a floor tag whose TOP edge faces world +y, in ArUco order TL, TR, BR, BL."""
    h = size / 2.0
    return np.array([[x - h, y + h, 0.0], [x + h, y + h, 0.0], [x + h, y - h, 0.0], [x - h, y - h, 0.0]])


def pose_from_floor_tags(observed: dict, tags: list, tag_size: float, intr: Intrinsics, nominal_pose,
                         max_rms_px: float = 2.5, max_shift_m: float = 0.6, max_tilt_deg: float = 20.0):
    """Camera pose from surveyed floor tags.

    observed : {tag id: 4x2 image corners (averaged over a few frames)}
    Returns (C, R_cw, info) or raises CalibrationError when the result is not trustworthy (too few tags, large
    reprojection error, or a pose far from the configured mount -- which would mean a wrong survey or tag id).
    """
    obj, img = [], []
    for t in tags:
        corners = observed.get(int(t['id']))
        if corners is None:
            continue
        obj.append(floor_tag_corners(float(t['x']), float(t['y']), tag_size))
        img.append(np.asarray(corners, float).reshape(4, 2))
    if not obj:
        raise CalibrationError('no configured floor tag is visible')
    obj, img = np.concatenate(obj), np.concatenate(img)
    C0, R0 = nominal_pose
    rvec0, _ = cv2.Rodrigues(np.asarray(R0, float))
    tvec0 = (-np.asarray(R0, float) @ np.asarray(C0, float)).reshape(3, 1)
    ok, rvec, tvec = cv2.solvePnP(obj, img, intr.K, intr.D, rvec0.copy(), tvec0.copy(), True, cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise CalibrationError('solvePnP failed on the floor tags')
    R, _ = cv2.Rodrigues(rvec)
    C = (-R.T @ tvec).ravel()
    proj, _ = cv2.projectPoints(obj, rvec, tvec, intr.K, intr.D)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(-R[2, 2])))))      # optical axis vs straight down
    shift = float(np.linalg.norm(C - np.asarray(C0, float)))
    info = {'tags_used': len(obj) // 4, 'rms_px': round(rms, 3), 'tilt_deg': round(tilt, 2),
            'shift_from_config_m': round(shift, 3), 'C': [round(float(v), 4) for v in C]}
    if rms > max_rms_px:
        raise CalibrationError(f'floor-tag pose rejected: reprojection error {rms:.2f} px > {max_rms_px} ({info})')
    if shift > max_shift_m or tilt > max_tilt_deg:
        raise CalibrationError(f'floor-tag pose rejected: {shift:.2f} m from the configured mount, tilt '
                               f'{tilt:.1f} deg (wrong tag survey, id or size?) ({info})')
    return C, R, info
