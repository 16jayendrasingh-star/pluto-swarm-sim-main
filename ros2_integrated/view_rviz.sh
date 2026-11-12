#!/usr/bin/env bash
# Launch RViz2 preconfigured for Swarm Visualization
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$SCRIPT_DIR/install/setup.bash"

echo "Starting RViz2 with Swarm visualization config..."
rviz2 -d "$SCRIPT_DIR/rviz/swarm_view.rviz"
