#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

usage() {
    printf '%s\n' 'Usage: bash setup.sh [humble|jazzy] [--messages-only] [--skip-system]'
}

distro=''
messages_only=false
skip_system=false
for arg in "$@"; do
    case "$arg" in
        humble|jazzy) distro="$arg" ;;
        --messages-only) messages_only=true ;;
        --skip-system) skip_system=true ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
distro="${distro:-${ROS_DISTRO:-}}"
if [[ -z "$distro" ]]; then
    for candidate in humble jazzy; do
        if [[ -r "/opt/ros/$candidate/setup.bash" ]]; then
            if [[ -n "$distro" ]]; then
                printf '%s\n' 'Both distributions are installed. Specify humble or jazzy.' >&2
                exit 2
            fi
            distro="$candidate"
        fi
    done
fi
if [[ "$distro" != humble && "$distro" != jazzy ]] || [[ ! -r "/opt/ros/$distro/setup.bash" ]]; then
    printf '%s\n' 'Install ROS 2 Humble or Jazzy before running setup.sh.' >&2
    exit 2
fi
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != "$distro" ]]; then
    printf 'Open a fresh terminal before building for %s. This shell is using %s.\n' "$distro" "$ROS_DISTRO" >&2
    exit 2
fi
if [[ -f ros2/install/.d455f_ros_distro ]] && [[ "$(cat ros2/install/.d455f_ros_distro)" != "$distro" ]]; then
    printf 'Use a fresh extraction for %s so the build uses the correct ROS libraries.\n' "$distro" >&2
    exit 2
fi

if [[ "$skip_system" == false ]]; then
    admin=()
    if (( EUID != 0 )); then
        admin=(sudo)
    fi
    packages=(build-essential cmake python3-colcon-common-extensions
        "ros-$distro-ament-cmake" "ros-$distro-rosidl-default-generators"
        "ros-$distro-rosidl-default-runtime" "ros-$distro-rclpy"
        "ros-$distro-geometry-msgs" "ros-$distro-std-msgs" "ros-$distro-ros2run"
        "ros-$distro-ros2topic")
    if [[ "$messages_only" == false ]]; then
        glib=libglib2.0-0
        if [[ "$distro" == jazzy ]]; then
            glib=libglib2.0-0t64
        fi
        packages+=(python3-venv libusb-1.0-0 libudev1 udev libgl1 "$glib" libxkbcommon-x11-0
            libxcb-xinerama0 libxcb-cursor0)
    fi
    missing=()
    for package in "${packages[@]}"; do
        if ! dpkg-query -W -f='\${Status}\n' "$package" 2>/dev/null | grep -qx 'install ok installed'; then
            missing+=("$package")
        fi
    done
    if (( ${#missing[@]} )); then
        "${admin[@]}" apt-get update
        "${admin[@]}" apt-get install -y "${missing[@]}"
    fi
    if [[ "$messages_only" == false ]]; then
        rule=69-d455f-aruco.rules
        installed_rule="/etc/udev/rules.d/$rule"
        if ! cmp -s "$rule" "$installed_rule"; then
            "${admin[@]}" install -m 0644 "$rule" "$installed_rule"
            if "${admin[@]}" udevadm control --reload-rules; then
                printf '%s\n' 'D455f USB rule installed. Unplug and reconnect the camera.'
            else
                printf '%s\n' 'D455f USB rule installed. Reload the udev rules on the camera host, then reconnect the camera.' >&2
            fi
        fi
    fi
fi

source "/opt/ros/$distro/setup.bash"
if [[ "$messages_only" == false ]]; then
    /usr/bin/python3 -m venv --system-site-packages .venv
    .venv/bin/python -m pip install -r requirements.txt
    .venv/bin/python - <<'PY'
import cv2
import numpy
import pyrealsense2
import rclpy
if not hasattr(cv2.aruco, 'ArucoDetector'):
    raise SystemExit('OpenCV must provide cv2.aruco.ArucoDetector.')
print('Camera and ROS Python imports passed.')
PY
fi

colcon --log-base ros2/log build --base-paths ros2/d455f_aruco_tracker \
    --build-base ros2/build --install-base ros2/install \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
printf '%s\n' "$distro" > ros2/install/.d455f_ros_distro
