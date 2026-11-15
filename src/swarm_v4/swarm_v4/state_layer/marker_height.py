"""Calibrated ArUco/WhyCon marker-center 3D pose -> ENU drone-height observation.

ArUco detection is optional and uses opencv-contrib-python. WhyCon detection is
NOT bundled: pass its externally-estimated 3D marker-center coordinates via
camera_point_to_packet(). Both must have a calibrated camera extrinsic matrix.

IMPORTANT: Do not interpret raw image pixel y or camera optical depth as world Z.
Camera optical frame typically has x-right, y-down, z-forward.

WHAT THIS FILE DOES:
  Converts a 3-D marker position seen by a calibrated camera (ArUco or WhyCon) into a world-frame
  drone-height Packet for the estimator, and optionally runs OpenCV ArUco detection + pose estimation.

HOW IT WORKS:
  validate_camera_extrinsic() checks the 4x4 camera->map transform; camera_to_world() applies it;
  camera_point_to_packet() adds the marker-to-centre offset (needs the drone attitude if non-zero), rotates
  the camera covariance into the map frame to get sigma_z, and returns a 'cam1' Packet;
  detect_aruco_poses() runs detectMarkers + solvePnP (IPPE_SQUARE) and reports pose + reprojection error.
  NOTE: never treat image pixel y or optical depth as world Z - always go through the extrinsic.
"""

from dataclasses import dataclass
import math
import numpy as np
from .filter_core import Packet


@dataclass(frozen=True)
class ArucoPose:
    marker_id: int
    camera_xyz_m: tuple
    reprojection_rms_px: float


# Check a 4x4 camera->map matrix is finite, homogeneous and a proper rotation.
def validate_camera_extrinsic(T_map_camera):
    T = np.asarray(T_map_camera, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('T_map_camera must be finite 4x4 transform')
    if not np.allclose(T[3, :], [0, 0, 0, 1], atol=1e-5):
        raise ValueError('Homogeneous bottom row invalid')
    R = T[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-3) or np.linalg.det(R) < 0.99:
        raise ValueError('Camera extrinsic rotation must be right-handed and orthonormal')
    return T


# Transform a camera-frame point into the map frame.
def camera_to_world(camera_xyz_m, T_map_camera):
    T = validate_camera_extrinsic(T_map_camera)
    p = np.asarray(camera_xyz_m, dtype=float)
    if p.shape != (3,) or not np.isfinite(p).all():
        raise ValueError('Invalid marker center position')
    return T[:3, :3] @ p + T[:3, 3]


# Marker centre in camera frame -> map-frame height Packet (with covariance and offset handling).
def camera_point_to_packet(
    t_capture_s,
    t_arrival_s,
    camera_xyz_m,
    T_map_camera,
    covariance_camera_m2=None,
    quality=1.0,
    marker_type='whycon',
    seq=0,
    clock_sigma_s=0.001,
    marker_to_center_body_m=(0.0, 0.0, 0.0),
    R_map_body=None,
):
    """Convert 3D marker center (ArUco/WhyCon) to map-frame drone-center Z packet.

    For nonzero marker->drone CG offset in BODY coordinates, a validated attitude
    rotation R_map_body is required. Never apply a fixed Z offset during tilt.
    Pose covariance is rotated into map frame; no translation uncertainty included.
    """
    T = validate_camera_extrinsic(T_map_camera)
    p = camera_to_world(camera_xyz_m, T)
    offset = np.asarray(marker_to_center_body_m, dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError('Invalid drone-center offset')
    if np.linalg.norm(offset) > 1e-9:
        if R_map_body is None:
            raise ValueError('Nonzero body-frame mounting offset requires attitude R_map_body')
        R = np.asarray(R_map_body, dtype=float)
        if R.shape != (3, 3) or not np.allclose(R.T @ R, np.eye(3), atol=1e-3):
            raise ValueError('Invalid body rotation')
        p = p + R @ offset
    if covariance_camera_m2 is None:
        cov = np.diag([0.04**2, 0.04**2, 0.04**2])
    else:
        cov = np.asarray(covariance_camera_m2, dtype=float)
        if cov.shape != (3, 3) or not np.isfinite(cov).all():
            raise ValueError('Expected 3x3 camera-frame covariance')
        if np.linalg.eigvalsh((cov + cov.T) / 2).min() <= 0:
            raise ValueError('Covariance must be positive definite')
    cov_w = T[:3, :3] @ cov @ T[:3, :3].T
    sigma_z = math.sqrt(max(float(cov_w[2, 2]), 1e-6))
    return Packet(
        'cam1',
        float(t_capture_s),
        float(t_arrival_s),
        (math.nan, math.nan, float(p[2])),
        (0.05, 0.05, sigma_z),
        float(clock_sigma_s),
        'map',
        int(seq),
        float(quality),
        str(marker_type),
    )


# Detect ArUco markers in an image and return each one's 3-D pose in the camera frame.
def detect_aruco_poses(frame, camera_matrix, distortion, marker_size_m, dictionary_name='DICT_4X4_50'):
    """Optional cv2 ArUco ID + 3D marker pose. One marker size per invocation.

    Requires opencv-contrib-python; valid intrinsics, lens calibration and known
    marker physical size. Coordinates are meters in optical camera frame.
    This is NOT guaranteed to run within 10 ms; benchmark chosen camera/device.
    """
    import cv2

    if not hasattr(cv2, 'aruco'):
        raise RuntimeError('OpenCV ArUco module unavailable; install opencv-contrib-python')
    K = np.asarray(camera_matrix, dtype=np.float64)
    d = np.asarray(distortion, dtype=np.float64).reshape(-1, 1)
    if K.shape != (3, 3) or not np.isfinite(K).all() or not np.isfinite(d).all():
        raise ValueError('Invalid camera calibration')
    L = float(marker_size_m)
    if not 0.01 <= L <= 2.0:
        raise ValueError('Marker side length must be in meters')
    if not hasattr(cv2.aruco, dictionary_name):
        raise ValueError('Unknown ArUco dictionary')
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(frame)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(frame, dictionary)
    if ids is None:
        return []
    ids_flat = np.asarray(ids).reshape(-1)  # OpenCV 4.x gives (N,1), 5.x gives (N,)
    h = L / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
    results = []
    for k, corner in enumerate(corners):
        imagepts = np.asarray(corner, dtype=np.float64).reshape(4, 2)
        ok, rvec, tvec = cv2.solvePnP(obj, imagepts, K, d, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        tvec = tvec.reshape(3)
        if tvec[2] <= 0:
            continue
        projected, _ = cv2.projectPoints(obj, rvec, tvec.reshape(3, 1), K, d)
        err = float(np.sqrt(np.mean(np.sum((projected.reshape(4, 2) - imagepts) ** 2, axis=1))))
        results.append(ArucoPose(int(ids_flat[k]), tuple(tvec.tolist()), err))
    return results
