#!/usr/bin/env bash
# Container entrypoint: source ROS 2 + the workspace overlay (if built), then run the requested command.
set -e
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [ -f "${WS:-/ws}/install/setup.bash" ]; then
  source "${WS:-/ws}/install/setup.bash"
fi
exec "$@"
