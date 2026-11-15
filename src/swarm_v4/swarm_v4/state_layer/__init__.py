"""GCS state estimator V3: raw sensors in, [x,y,z,vx,vy,vz] out.

WHAT THIS FILE DOES:
  Package marker for the state-estimation layer (GCS "V3" estimator). The real work lives in
  filter_core.py (the Kalman filter) and fusion.py (the raw-sensors-in / state-out API).
"""
from . import cv_aruco_compat  # noqa: F401  (OpenCV 4.6 <-> 4.7+ aruco API adapter; no-op on new OpenCV)
from .filter_core import Config, Packet, DroneEstimator, SwarmEstimator, State
from .marker_height import camera_point_to_packet, camera_to_world, detect_aruco_poses
from .calibration import estimate_lag, fit_noise_model, fit_yaw_offset
from .fusion import SwarmFusion, FusedState
