#!/usr/bin/env bash
# Inter IIT Swarm ROS 2 Launch Helper
# Usage: ./run_simulation.sh [drones] [task: circle|line] [schedule: parallel|sequential] [wave_seconds]
#                            [simulator: sdf|pybullet|synthetic] [gui: true|false] [enable_wind: true|false]
#                            [viewer: pybullet|gazebo|none]   (viewer only used by simulator=sdf)
# Default simulator is `sdf`: 6-DoF Pluto 1.2 (Primus V5) model built from models/pluto_1_2/model.sdf.
set -e

DRONES=${1:-4}
TASK=${2:-circle}
SCHEDULE=${3:-parallel}
WAVE_SEC=${4:-8.0}
SIMULATOR=${5:-sdf}
GUI=${6:-true}
WIND=${7:-true}
VIEWER=${8:-pybullet}

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "Error: /opt/ros/jazzy/setup.bash not found. Please ensure ROS 2 Jazzy is installed."
    exit 1
fi

# Always rebuild: cheap (symlink-install) and guarantees new packages/models are installed.
echo "Building workspace..."
(cd "$SCRIPT_DIR" && colcon build --symlink-install 2>&1 | tail -3)
source "$SCRIPT_DIR/install/setup.bash"

# Clean up any lingering background nodes from previous runs to prevent topic collision
pkill -9 -f "sdf_plant_node|pybullet_plant_node|plant_node|estimator_node|planner_node|controller_node|metrics_node" 2>/dev/null || true
sleep 0.3
rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null || true

# Trap Ctrl+C and exit to cleanly tear down child processes
trap 'pkill -P $$ 2>/dev/null || true; pkill -9 -f "sdf_plant_node|pybullet_plant_node|plant_node|estimator_node|planner_node|controller_node|metrics_node" 2>/dev/null || true' EXIT INT TERM

echo "=========================================================="
echo " Starting Swarm ROS 2 Simulation"
echo " Model:     Pluto 1.2 [Primus V5]  (simulator=$SIMULATOR)"
echo " Drones:    $DRONES"
echo " Task:      $TASK"
echo " Schedule:  $SCHEDULE"
echo " Duration:  $WAVE_SEC seconds (0 = continuous)"
echo " GUI:       $GUI  viewer=$VIEWER"
echo " Wind Dist: $WIND (mean + gusts)"
echo "=========================================================="

# One folder per run: simulation_log.txt, summary.txt, timeseries.csv, console.log (+ sim_logs/index.txt)
RUN_ID="run_$(date +%Y%m%d_%H%M%S)_${DRONES}drones_${TASK}"
RUN_DIR="${LOG_DIR:-$SCRIPT_DIR/sim_logs/$RUN_ID}"
mkdir -p "$RUN_DIR"
echo " Run log:   $RUN_DIR"
pkill -INT -f "logger_node" 2>/dev/null || true

ros2 launch swarm_integration simulation.launch.py \
    drones:="$DRONES" \
    task:="$TASK" \
    schedule:="$SCHEDULE" \
    wave_seconds:="$WAVE_SEC" \
    simulator:="$SIMULATOR" \
    gui:="$GUI" \
    viewer:="$VIEWER" \
    enable_wind:="$WIND" \
    log_dir:="$RUN_DIR" 2>&1 | tee "$RUN_DIR/console.log"
