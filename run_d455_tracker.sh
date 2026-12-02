#!/usr/bin/env bash
# Start the D455f ArUco tracker (~/d455f_aruco/d455f_aruco_ros2, unchanged) so the Pluto stack can use it.
# Run this in its own terminal BEFORE:  ros2 launch swarm_v4 hardware_mission.launch.py vision:=d455 ...
#
#   ./run_d455_tracker.sh                 # window with detections, 5.5 cm markers, camera ~2.74 m up
#   CAMERA_HEIGHT=3.0 ./run_d455_tracker.sh
#   ./run_d455_tracker.sh --headless      # any extra tracker flag is passed through
#
# Options added for the Pluto stack:
#   --ros                 publish /drone_<id>/pose and /drone_<id>/tracking_status (read by d455_bridge_node)
#   --output-mode raw     fresh measurements; the Pluto estimator does its own filtering
#   --mount-default ...   report the drone centre: MARKER_LIFT metres below the marker (hardware.yaml
#                         marker.height_above_com_m), so the tracker also publishes the body yaw
# Keep the floor clear (or just the drone sitting still) during the ~8 s floor calibration at start-up.
set -eo pipefail
TRACKER_DIR="${D455_TRACKER_DIR:-$HOME/d455f_aruco/d455f_aruco_ros2}"   # 2026-11-19 long-range tracker version
MARKER_SIZE="${MARKER_SIZE:-0.055}"      # black square side [m], same as hardware.yaml marker.size_m
MARKER_LIFT="${MARKER_LIFT:-0.02}"       # marker height above the drone's centre [m]
CAMERA_HEIGHT="${CAMERA_HEIGHT:-2.77}"   # lens height above the floor [m] (only a search hint; floor fit says 2.80)
SMALL_MARKER="${SMALL_MARKER:-1}"        # 1: 5.5 cm tag mode (centre ray + stereo/size range, edge yaw); 0: stock PnP
QUAD_TRACK="${QUAD_TRACK:-1}"            # 1: follow the tag's black square when its bits do not decode (blur)
RGB_EXPOSURE="${RGB_EXPOSURE:-}"         # optional manual RGB exposure (SDK units) against prop-vibration blur
RGB_GAIN="${RGB_GAIN:-}"                 # optional manual RGB gain (needs RGB_EXPOSURE)
# Camera feed for the web dashboard (CAMERA FEED button): the tracker window image as a small JPEG, 4 Hz.
# DASH_PREVIEW=0 turns it off; window mode only (--headless draws no image). Read by dashboard_node -p camera_jpeg:=...
DASH_PREVIEW="${DASH_PREVIEW:-1}"
if [[ "$DASH_PREVIEW" == 1 ]]; then
    export D455_PREVIEW_JPEG="${D455_PREVIEW_JPEG:-/tmp/d455_preview.jpg}" D455_PREVIEW_HZ="${D455_PREVIEW_HZ:-4}"
else
    unset D455_PREVIEW_JPEG
fi

if [[ ! -r "$TRACKER_DIR/run_tracker.sh" ]]; then
    echo "D455f tracker not found in $TRACKER_DIR (set D455_TRACKER_DIR)" >&2; exit 2
fi
# Jazzy build (2026-11-29, this PC is Ubuntu 24.04 / Python 3.12; the Humble build is Python 3.10 and cannot load):
#   cd ~/d455f_aruco/d455f_aruco_ros2 && python3 -m venv --system-site-packages .venv_jazzy && .venv_jazzy/bin/pip install -r requirements.txt
#   colcon --log-base ros2/log_jazzy build --base-paths ros2/d455f_aruco_tracker --build-base ros2/build_jazzy --install-base ros2/install_jazzy
if [[ -r "$TRACKER_DIR/ros2/install_jazzy/setup.bash" && -r "$TRACKER_DIR/.venv_jazzy/bin/activate" ]]; then
    source /opt/ros/jazzy/setup.bash
    source "$TRACKER_DIR/ros2/install_jazzy/setup.bash"
    source "$TRACKER_DIR/.venv_jazzy/bin/activate"
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    TRACKER_CMD=(ros2 run d455f_aruco_tracker tracker_node --localization --fps 60 --calibration-seconds 8)
else
    TRACKER_CMD=(bash "$TRACKER_DIR/run_tracker.sh")
fi
EXTRA=()
# --small-marker (2026-11-29): the 5.5 cm tag is only 12 px at take-off and 19 px at 1 m. Its 3-D pose is ambiguous and
# its size-based range read ~4 % long on the bench, so 42 % of resting frames were rejected "pose below floor".
# This mode takes the position from the tag's centre ray at a stereo-depth height (size range as backup, with its
# scale learnt from depth) and yaw from the tag edges. See ~/d455f_aruco/d455f_aruco_ros2/d455f_aruco_localization.py
[[ "$SMALL_MARKER" == 1 ]] && EXTRA+=(--small-marker)
[[ "$QUAD_TRACK" == 1 ]] && EXTRA+=(--quad-track)
[[ -n "$RGB_EXPOSURE" ]] && EXTRA+=(--rgb-exposure "$RGB_EXPOSURE")
[[ -n "$RGB_GAIN" ]] && EXTRA+=(--rgb-gain "$RGB_GAIN")
# Red FRONT arrow in the tracker window: each drone's nose direction from the SAME marker_yaw_offset_deg the
# controller uses (hardware.yaml), so a wrong offset is visible on screen before take-off.
HW_CONFIG="${SWARM_HARDWARE_CONFIG:-$(dirname -- "${BASH_SOURCE[0]}")/src/swarm_v4/config/hardware.yaml}"
if [[ -r "$HW_CONFIG" ]]; then
    while read -r mid deg; do EXTRA+=(--front-offset "$mid" "$deg"); done < <(python3 - "$HW_CONFIG" <<'PY'
import sys, yaml
for d in (yaml.safe_load(open(sys.argv[1])).get('drones') or {}).values():
    if d and d.get('marker_id') is not None:
        print(int(d['marker_id']), float(d.get('marker_yaw_offset_deg', 0.0)))
PY
)
fi
exec "${TRACKER_CMD[@]}" --ros --output-mode raw --long-range "${EXTRA[@]}" \
    --floor-height-hint "$CAMERA_HEIGHT" \
    --marker-sizes "$MARKER_SIZE" "$MARKER_SIZE" "$MARKER_SIZE" "$MARKER_SIZE" \
    --mount-default 0 0 0 0 0 0 "$@"
# zero lever arm on purpose: see tools/run_d455_windows.ps1 ("ambiguous 3D pose"); d455_bridge_node subtracts
# marker.height_above_com_m (MARKER_LIFT is kept only for older notes)
