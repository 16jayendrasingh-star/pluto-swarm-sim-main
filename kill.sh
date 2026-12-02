#!/usr/bin/env bash
# EMERGENCY: disarm every drone NOW (motors stop, the drone falls). Keep this typed in a spare terminal.
#   ./kill.sh             all drones in hardware.yaml
#   ./kill.sh --hold      keep sending disarm until Ctrl+C
# Direct TCP to each drone (works even if ROS is frozen) + ROS kill on domains $ROS_DOMAIN_ID, 0 and 86.
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source /opt/ros/jazzy/setup.bash 2>/dev/null
exec python3 tools/emergency_disarm.py --domain 0 --domain 86 "$@"
