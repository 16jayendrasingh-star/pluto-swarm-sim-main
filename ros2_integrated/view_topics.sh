#!/usr/bin/env bash
# Inspection helper for Swarm ROS 2 topics and nodes
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$SCRIPT_DIR/install/setup.bash"

echo "==================== Active ROS 2 Nodes ===================="
ros2 node list

echo -e "\n==================== Active ROS 2 Topics ===================="
ros2 topic list -t

echo -e "\n==================== Formation Status ===================="
ros2 topic echo /swarm/formation_status --once

echo -e "\n==================== Controller Status ===================="
ros2 topic echo /swarm/control_status --once

echo -e "\n==================== Swarm Metrics ===================="
ros2 topic echo /swarm/metrics --once
