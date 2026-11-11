"""v4 standalone simulation: RGB-D ray-cast camera, 6-DoF rigid-body plant with RC link/mismatch, legacy v3 harnesses.

WHAT THIS FILE DOES:
  Package marker for the standalone (non-ROS) simulation toolbox. Importing it also installs the OpenCV
  ArUco compatibility patch, so every module here can use the modern cv2.aruco API on OpenCV 4.6.
"""
from swarm_v4.state_layer import cv_aruco_compat  # noqa: F401  (OpenCV 4.6 aruco API adapter)
