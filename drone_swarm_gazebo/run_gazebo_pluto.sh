#!/usr/bin/env bash
set -e

DIR="/home/joker/drone_swarm_gazebo"
WORLD_PATH="$DIR/pluto_gazebo_world.sdf"

echo "================================================================================="
echo "   LAUNCHING PLUTO DRONE SWARM (WIND + OVERSHOOT + RECOVERY) IN GAZEBO HARMONIC  "
echo "================================================================================="

# Start Gazebo Harmonic Server (headless background)
gz sim -s -r "$WORLD_PATH" > /tmp/gz_pluto.log 2>&1 &
GZ_PID=$!

cleanup() {
    echo ""
    echo "[*] Shutting down Gazebo Harmonic (PID: $GZ_PID)..."
    kill $GZ_PID 2>/dev/null || true
    wait $GZ_PID 2>/dev/null || true
    echo "[*] Cleaned up."
}
trap cleanup EXIT

echo "[1/3] Waiting for Gazebo Harmonic world server to spin up..."
sleep 2

echo "[2/3] Executing Real-Time Swarm Controller & Live 3D Stream..."
python3 "$DIR/pluto_gazebo_bridge.py" "$@"

echo "[3/3] Done! Simulation completed successfully."
echo "Plot: $DIR/pluto_gazebo_simulation.png"
