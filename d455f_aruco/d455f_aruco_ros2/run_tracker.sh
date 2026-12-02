#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ ! -r ros2/install/setup.bash || ! -r .venv/bin/activate ]]; then
    printf '%s\n' 'Run bash setup.sh first.' >&2
    exit 2
fi
if [[ -n "${ROS_DISTRO:-}" && -r ros2/install/.d455f_ros_distro ]]; then
    built_distro=$(cat ros2/install/.d455f_ros_distro)
    if [[ "$ROS_DISTRO" != "$built_distro" ]]; then
        printf 'Run in a fresh terminal. This package was built for %s and this shell is using %s.\n' "$built_distro" "$ROS_DISTRO" >&2
        exit 2
    fi
fi
source ros2/install/setup.bash
source .venv/bin/activate
# Small geometry operations run faster without a large BLAS thread pool.
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
exec ros2 run d455f_aruco_tracker tracker_node --localization --fps 60 --calibration-seconds 8 --marker-sizes .058 .058 .058 .058 "$@"
