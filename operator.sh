#!/usr/bin/env bash
# Operator commands while a hardware mission runs (same messages as the web page's buttons).
#   ./operator.sh land    supervisor lands every drone
#   ./operator.sh kill    DISARM every drone immediately (motors stop, the drone falls)
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
DRONES="${DRONES:-D1}"
case "${1:-}" in
  land)
    ros2 topic pub --once /swarm/supervisor_request std_msgs/msg/String \
      "{data: '{\"cmd\": \"land\", \"reason\": \"OPERATOR_LAND\"}'}" ;;
  kill)
    json=$(printf '"%s": false,' ${DRONES//,/ }); json="{${json%,}}"
    ros2 topic pub --once /swarm/arm_cmd std_msgs/msg/String \
      "{data: '{\"drones\": $json, \"source\": \"operator_cli\", \"reason\": \"OPERATOR_KILL\"}'}" ;;
  *) echo "usage: $0 land|kill" >&2; exit 2 ;;
esac
