---
name: d455-tracker-ops
description: >-
  Runbook for operating, troubleshooting, or patching the RealSense D455/D435
  ArUco tracker (~/d455f_aruco/d455f_aruco_ros2 and ./run_d455_tracker.sh).
  Use when debugging camera tracking, floor calibration, WSL usbipd, or tracker
  source/install edits.
---

# D455 / D435 Tracker Operations

## Pre-Flight Checks
1. Before touching camera or network, check if a launch or tracker is already running:
   `pgrep -af "hardware_mission|tracker_node"`
2. Never open the camera while `tracker_node` holds it.

## Key Environment Facts
- **Separate repo**: `<repo>/d455f_aruco/d455f_aruco_ros2` (fallback `~/d455f_aruco/d455f_aruco_ros2`, not tracked in git here), started via `./run_d455_tracker.sh`.
- **Dual-copy rule**: The tracker that actually runs is `ros2/install_jazzy/d455f_aruco_tracker/lib/d455f_aruco_tracker/...` (not the source next to it). Patch **both** copies and back up with `.bak_<tag>_<HHMMSS>`.
- **WSL USB attach** (on `LAPTOP-NJC9LBKJ`): From Windows, run `usbipd attach --wsl --busid <id of 8086:0b5c>` after every replug or reboot.
- **25-30 min timeout**: `tracker_node` stops publishing to ROS after ~25-30 min; restart `./run_d455_tracker.sh`.
- **Floor calibration**: `--floor-height-hint` (launcher passes `2.94`) is tried first; if no plane is found there, it searches 0.3-6 m (camera must face down, floor/desk >= 45% of depth samples).
- **Calibration path**: `camera.calibration_file` in `hardware*.yaml` must be a bare filename relative to the config folder, never an absolute path.
