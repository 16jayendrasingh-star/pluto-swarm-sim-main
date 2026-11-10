#!/usr/bin/env bash
set -e

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
WORLD_PATH="$DIR/swarm_world.sdf"

echo "=========================================================="
echo "    AUTONOMOUS DRONE SWARM SAFETY & OVERSHOOT RECOVERY    "
echo "                GAZEBO HARMONIC SIMULATION                "
echo "=========================================================="

echo "[1/4] Launching Gazebo Harmonic Sim in background..."
gz sim -s -r "$WORLD_PATH" > /tmp/gz_sim.log 2>&1 &
GZ_PID=$!

cleanup() {
    echo ""
    echo "[*] Cleaning up Gazebo processes (PID: $GZ_PID)..."
    kill $GZ_PID 2>/dev/null || true
    wait $GZ_PID 2>/dev/null || true
    echo "[*] Done."
}
trap cleanup EXIT

echo "[2/4] Waiting for Gazebo simulation server to initialize..."
sleep 1

echo "[3/4] Running Autonomous Swarm Controller & Fault Injector..."
python3 "$DIR/swarm_controller.py"

echo "[4/4] Generating trajectory plots and safety metrics..."
python3 "$DIR/plot_trajectory.py"

echo "=========================================================="
echo " [SUCCESS] Simulation complete!"
echo " Telemetry:  $DIR/simulation_results.npy"
echo " 3D Plot:    $DIR/swarm_safety_simulation.png"
echo "=========================================================="
