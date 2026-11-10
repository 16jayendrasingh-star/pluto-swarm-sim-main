#!/usr/bin/env bash
# usage: tools/diag.sh DRONES TASK SECONDS [launch args]
# Runs headless and records status topics to /tmp/diag_*.log for post-mortems.
D="$(cd "$(dirname "$0")" && pwd)"; W="$D/.."
source /opt/ros/jazzy/setup.bash; cd "$W"; source install/setup.bash
N=${1:-4}; TASK=${2:-circle}; SECS=${3:-30}; shift 3
bash "$D/killall.sh"
PYTHONUNBUFFERED=1 ros2 launch swarm_integration simulation.launch.py drones:=$N task:=$TASK simulator:=sdf gui:=false "$@" > /tmp/sim_launch.log 2>&1 &
LP=$!
sleep 5
for t in formation_status control_status metrics plant_status; do
  PYTHONUNBUFFERED=1 timeout $SECS ros2 topic echo --field data /swarm/$t > /tmp/diag_$t.log 2>/dev/null &
done
sleep $SECS
kill $LP 2>/dev/null; sleep 2
bash "$D/killall.sh"
echo "logs: /tmp/sim_launch.log /tmp/diag_*.log"
