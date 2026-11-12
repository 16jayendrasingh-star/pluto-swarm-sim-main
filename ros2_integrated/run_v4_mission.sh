#!/usr/bin/env bash
# Inter IIT Swarm -- v4 full mission in ROS 2 (ground start, RGB-D perception, supervisor, landing).
# Usage: ./run_v4_mission.sh [drones=4] [task=circle|line|both] [wave_seconds=10] [seed=3] [gui=true|false] [extra launch args...]
# Examples:
#   ./run_v4_mission.sh                       # 4 drones, circle, PyBullet viewer
#   ./run_v4_mission.sh 6 both 10 1 true rviz:=true image_view:=true
#   ./run_v4_mission.sh 4 circle 6 3 false faults_json:='[{"kind":"marker_occlusion","drone":"D2","t0":25,"t1":25.5}]'
#   ./run_v4_mission.sh 4 circle 6 3 false hide_camera:=true            # anti-leak test -> PREFLIGHT_REJECTED
set -eo pipefail
DRONES=${1:-4}
TASK=${2:-circle}
WAVE=${3:-10.0}
SEED=${4:-3}
GUI=${5:-true}
shift $(( $# < 5 ? $# : 5 )) || true
EXTRA=("$@")

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f /opt/ros/jazzy/setup.bash ]; then source /opt/ros/jazzy/setup.bash
elif [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash
else echo "ROS 2 Jazzy or Humble setup.bash was not found"; exit 1; fi

echo "Building workspace..."
(cd "$SCRIPT_DIR" && colcon build --symlink-install 2>&1 | tail -3)
source "$SCRIPT_DIR/install/setup.bash"

RUN_ID="v4_$(date +%Y%m%d_%H%M%S)_${DRONES}drones_${TASK}_seed${SEED}"
RUN_DIR="${LOG_DIR:-$SCRIPT_DIR/sim_logs/$RUN_ID}"
mkdir -p "$RUN_DIR"
echo "=========================================================="
echo " v4 mission  drones=$DRONES task=$TASK wave=${WAVE}s seed=$SEED gui=$GUI"
echo " run folder: $RUN_DIR"
echo " first start calibrates the RGB-D camera (~1 min, then cached in ~/.ros/swarm_v4)"
echo "=========================================================="
setsid ros2 launch swarm_integration v4_mission.launch.py drones:="$DRONES" task:="$TASK" wave_seconds:="$WAVE" \
    seed:="$SEED" gui:="$GUI" log_dir:="$RUN_DIR" "${EXTRA[@]}" > >(tee "$RUN_DIR/console.log") 2>&1 &
LAUNCH_PID=$!
trap 'kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true' EXIT INT TERM
wait "$LAUNCH_PID"
