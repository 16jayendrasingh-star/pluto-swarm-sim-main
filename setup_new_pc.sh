#!/usr/bin/env bash
# setup_new_pc.sh: set up a NEW Ubuntu 24.04 PC to fly the Pluto swarm with the D455 camera.
# CONFIDENTIAL project: never upload this folder anywhere (no GitHub forks, cloud drives, chat apps).
#
# Usage on the new PC (after copying the bundle by USB and unpacking it into $HOME):
#   cd ~ && tar xzf /media/$USER/<USB>/pluto_bundle.tgz
#   bash ~/DRONA/pluto-swarm-sim/setup_new_pc.sh            # full setup (asks for sudo)
#   bash ~/DRONA/pluto-swarm-sim/setup_new_pc.sh --no-apt   # only rebuild venv / workspaces / paths
#   bash ~/DRONA/pluto-swarm-sim/setup_new_pc.sh --tests    # also run the quick tests (~35 s)
# Tracker location (same lookup as run_d455_tracker.sh): <this repo>/d455f_aruco/d455f_aruco_ros2, else
#   ~/d455f_aruco/d455f_aruco_ros2; override with TRACKER_DIR=/path/to/d455f_aruco_ros2 bash setup_new_pc.sh
#
# What it does (safe to run again):
#   1. checks Ubuntu 24.04
#   2. apt: ROS 2 Jazzy (ros-base, rviz2, rqt-image-view), colcon, Python libs, Intel RealSense 2.59 tools + udev rules
#   3. camera USB permission rule + adds you to the 'video' group
#   4. tracker: Python venv (.venv_jazzy) + colcon build into ros2/install_jazzy
#   5. this project: colcon build --symlink-install --base-paths src
#   6. checks the configs hold no machine-specific absolute paths (calibration_file is relative since 2026-12-03)
#   7. checks: imports, camera present, optional tests
# It never arms or talks to the drones.
set -euo pipefail

REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z "${TRACKER_DIR:-}" ]]; then
    if [[ -d "$REPO/d455f_aruco/d455f_aruco_ros2" ]]; then TRACKER_DIR="$REPO/d455f_aruco/d455f_aruco_ros2"
    else TRACKER_DIR="$HOME/d455f_aruco/d455f_aruco_ros2"; fi
fi
DO_APT=1; DO_TESTS=0
for a in "$@"; do
    case "$a" in
        --no-apt) DO_APT=0 ;;
        --tests) DO_TESTS=1 ;;
        -h|--help) sed -n '2,22p' "$0"; exit 0 ;;
        *) echo "unknown option: $a (use --help)" >&2; exit 2 ;;
    esac
done

step() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
ok()   { printf '\033[1;32m[OK]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[WARN]\033[0m %s\n' "$*"; }
die()  { printf '\033[1;31m[FAIL]\033[0m %s\n' "$*" >&2; exit 1; }

# ---------------------------------------------------------------- 1. OS check
step "Checking the operating system"
. /etc/os-release
[[ "${ID:-}" == ubuntu && "${VERSION_ID:-}" == 24.04 ]] \
    || die "Ubuntu 24.04 is required for ROS 2 Jazzy (found: ${PRETTY_NAME:-unknown})"
[[ "$(dpkg --print-architecture)" == amd64 ]] || warn "not amd64: RealSense packages may be missing"
ok "$PRETTY_NAME"
[[ -f "$REPO/src/swarm_v4/package.xml" ]] || die "run this script from inside the pluto-swarm-sim folder (not found: $REPO/src/swarm_v4)"
[[ -f "$TRACKER_DIR/requirements.txt" ]] || die "camera tracker not found in $TRACKER_DIR (unpack the bundle into \$HOME or set TRACKER_DIR=...)"
ok "project: $REPO"
ok "tracker: $TRACKER_DIR"

# ---------------------------------------------------------------- 2. apt packages
if (( DO_APT )); then
    step "Installing system packages (needs sudo)"
    # RealSense moved from librealsense.intel.com (no longer in DNS) to librealsense.realsenseai.com:
    # drop any old Intel entry first, otherwise every apt-get update fails
    for f in /etc/apt/sources.list.d/*.list /etc/apt/sources.list.d/*.sources; do
        [[ -f "$f" ]] && grep -q 'librealsense.intel.com' "$f" && { echo "removing old RealSense source $f"; sudo rm -f "$f"; }
    done
    sudo rm -f /etc/apt/keyrings/librealsense.pgp
    sudo apt-get update
    sudo apt-get install -y software-properties-common curl gnupg lsb-release git
    sudo add-apt-repository -y universe

    # ROS 2 Jazzy apt source
    if [[ ! -f /etc/apt/sources.list.d/ros2.list ]] && ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
        sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
            -o /usr/share/keyrings/ros-archive-keyring.gpg
        echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
            | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
    fi
    # RealSense apt source (new home since the split from Intel; key = the one used on the original PC)
    sudo mkdir -p /etc/apt/keyrings
    curl -sSfL --retry 3 https://librealsense.realsenseai.com/Debian/librealsenseai.asc \
        | gpg --dearmor | sudo tee /etc/apt/keyrings/librealsenseai.gpg >/dev/null \
        || die "cannot download the RealSense key (internet/DNS? try: getent hosts librealsense.realsenseai.com)"
    echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo noble main" \
        | sudo tee /etc/apt/sources.list.d/librealsense.list >/dev/null
    sudo apt-get update
    sudo apt-get install -y \
        ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-rqt-image-view ros-jazzy-launch-ros \
        python3-colcon-common-extensions python3-rosdep python3-venv python3-pip \
        python3-numpy python3-scipy python3-yaml python3-opencv python3-matplotlib \
        python3-pytest python3-pytest-cov \
        librealsense2-utils librealsense2-udev-rules
    ok "system packages installed"
else
    warn "--no-apt: skipping apt installs"
fi
[[ -r /opt/ros/jazzy/setup.bash ]] || die "/opt/ros/jazzy is missing (run without --no-apt)"

# ---------------------------------------------------------------- 3. camera permissions
step "Camera USB permissions"
if [[ -f "$TRACKER_DIR/69-d455f-aruco.rules" ]]; then
    sudo cp "$TRACKER_DIR/69-d455f-aruco.rules" /etc/udev/rules.d/
    sudo udevadm control --reload-rules && sudo udevadm trigger
    ok "udev rule installed"
fi
if id -nG "$USER" | grep -qw video; then ok "$USER is in group video"
else sudo usermod -aG video "$USER"; warn "added $USER to group video: LOG OUT and back in once"; fi

# ROS setup scripts reference unset variables: relax -u while sourcing
set +u; source /opt/ros/jazzy/setup.bash; set -u

# ---------------------------------------------------------------- 4. tracker
step "Building the D455 tracker ($TRACKER_DIR)"
cd "$TRACKER_DIR"
rm -rf ros2/build_jazzy ros2/install_jazzy ros2/log_jazzy   # copied builds hold the old PC's paths
[[ -x .venv_jazzy/bin/python ]] || python3 -m venv --system-site-packages .venv_jazzy
.venv_jazzy/bin/pip install --upgrade pip
# The venv gets numpy 2.x (needed by opencv-contrib 4.14) but also sees Ubuntu's scipy 1.11 (wants numpy < 1.28), so pip
# would print a "dependency conflict" message. The tracker never imports scipy; a numpy-2 scipy in the SAME install removes it.
.venv_jazzy/bin/pip install -r requirements.txt "scipy>=1.13"
colcon --log-base ros2/log_jazzy build --base-paths ros2/d455f_aruco_tracker \
    --build-base ros2/build_jazzy --install-base ros2/install_jazzy
.venv_jazzy/bin/python -c "import cv2, numpy, pyrealsense2; assert hasattr(cv2, 'aruco'); print('tracker venv: cv2', cv2.__version__, 'numpy', numpy.__version__)"
ok "tracker built"

# ---------------------------------------------------------------- 5. swarm workspace
step "Building the swarm workspace ($REPO)"
cd "$REPO"
rm -rf build install log                                     # copied builds hold the old PC's paths
# --base-paths src: never crawl into d455f_aruco/ (the tracker + its build/install copies -> duplicate package names)
colcon build --symlink-install --base-paths src
ok "swarm_v4 built"

# ---------------------------------------------------------------- 6. machine-specific paths
# Since 2026-12-03 calibration_file is relative (resolved next to each hardware yaml): nothing to rewrite, only check.
step "Checking the hardware configs for machine-specific paths"
if grep -nE 'calibration_file: */(home|Users)/' src/swarm_v4/config/hardware*.yaml | grep -v '\.bak_'; then
    warn "absolute calibration_file path(s) above: use the file name only, e.g. 'calibration_file: d455_rgb_1280x720.yaml'"
else
    ok "calibration_file paths are relative"
fi
if [[ "$TRACKER_DIR" != "$REPO/d455f_aruco/d455f_aruco_ros2" && "$TRACKER_DIR" != "$HOME/d455f_aruco/d455f_aruco_ros2" ]]; then
    warn "tracker is not in the default folder: start it with  D455_TRACKER_DIR=$TRACKER_DIR ./run_d455_tracker.sh"
fi
chmod +x ./*.sh tools/*.sh 2>/dev/null || true

# ---------------------------------------------------------------- 7. checks
step "Checks"
set +u; source install/setup.bash; set -u
python3 -c "import rclpy, numpy, scipy, yaml, cv2; import swarm_v4; print('swarm python ok: cv2', cv2.__version__)"
ros2 pkg list | grep -qx swarm_v4 && ok "ros2 sees swarm_v4"
if command -v rs-enumerate-devices >/dev/null && rs-enumerate-devices -s 2>/dev/null | grep -q D455; then
    ok "D455 camera found"
else
    warn "D455 not found now (plug it into a USB 3 port; after the group change, log out/in first)"
fi
if (( DO_TESTS )); then
    step "Quick tests (controller + hardware, ~40 s)"
    if ROS_DOMAIN_ID=77 python3 -m pytest -q -p no:cacheprovider tests/hardware tests/controller; then
        ok "all quick tests passed"
    else
        warn "some tests failed: send the FAILURES part above to the project owner"
    fi
fi

cat <<EOF

$(printf '\033[1;32m')Setup finished.$(printf '\033[0m')
Next:
  1. Log out and back in once (camera group).
  2. Join the drones' Wi-Fi, then:
       cd $REPO && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=42
       ./update_ips.sh          # finds the drones by MAC and writes their IPs
       ./battery.sh             # every drone should answer
  3. First launch with dry_run:=true (motors never arm). Fly only with ./kill.sh ready.
  4. Different room or camera mount: set CAMERA_HEIGHT in run_d455_tracker.sh and the camera mount in the hardware files.
Never run missions from two PCs on the same network at once (both use ROS_DOMAIN_ID=42).
EOF
