#!/bin/bash
# =====================================================================
# Inter IIT Tech Meet 15.0 · Drona Aviation (SwarmSim-Lite)
# Gazebo Harmonic 8.x Autonomous Swarm Launch Script
# =====================================================================

set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Source ROS 2 Jazzy environment if present (provides gz transport and ros2 cli)
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
fi

# Detect Python interpreter with cv2 + gz transport + scipy
if [ -x "/home/joker/antigravity-env/bin/python3" ]; then
    PYTHON_EXEC="/home/joker/antigravity-env/bin/python3"
elif command -v python3 &>/dev/null; then
    PYTHON_EXEC="$(command -v python3)"
else
    PYTHON_EXEC="python"
fi

echo "======================================================================"
echo "🚁 LAUNCHING PLUTO SWARM IN GAZEBO HARMONIC 8.x"
echo "   Directory  : $SCRIPT_DIR"
echo "   Python     : $PYTHON_EXEC"
echo "   Parameters : $@"
echo "======================================================================"

exec "$PYTHON_EXEC" pluto_swarm_sim.py "$@"
