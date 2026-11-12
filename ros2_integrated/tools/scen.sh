#!/usr/bin/env bash
# usage: scen.sh DRONES TASK SECONDS [launch args]  -> tracking stats per planner phase
W=/home/joker/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated
source /opt/ros/jazzy/setup.bash; cd $W; source install/setup.bash
N=${1:-4}; TASK=${2:-circle}; SECS=${3:-40}; shift 3
bash $(dirname "$0")/killall.sh
PYTHONUNBUFFERED=1 ros2 launch swarm_integration simulation.launch.py drones:=$N task:=$TASK simulator:=sdf gui:=false "$@" > /tmp/sim_launch.log 2>&1 &
LP=$!
sleep 4
python3 $(dirname "$0")/rec.py $N $SECS
timeout 3 ros2 topic echo --once --field data /swarm/plant_status 2>/dev/null | head -c 500
timeout 3 ros2 topic echo --once --field data /swarm/metrics 2>/dev/null | head -c 600
kill $LP 2>/dev/null; sleep 2
bash $(dirname "$0")/killall.sh
