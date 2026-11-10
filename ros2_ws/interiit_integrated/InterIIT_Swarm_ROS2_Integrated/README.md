# Inter IIT swarm — integrated ROS 2 simulation workspace

**SIMULATION-ONLY. NO REAL DRONE COMMAND BRIDGE OR ARMING.**

## NEW: v4 full mission pipeline (from `InterIIT_Swarm_Standalone_Python_Corrected_v4`)

Ground start → simulated overhead RGB-D camera → ArUco + depth perception with an *estimated* (self-calibrated)
camera → GCS fusion → mission executive (preflight, staggered takeoff with identity check, Hungarian/A* planning,
travelling wave, formation transitions, landing) → independent FaultSupervisor → cascaded PID with tiered safety
gate → delayed RC link → 6-DoF plant. Details: [docs/V4_INTEGRATION.md](docs/V4_INTEGRATION.md).

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated
./run_v4_mission.sh                         # 4 drones, circle, seed 3, PyBullet 3-D window
./run_v4_mission.sh 6 both 10 1 true rviz:=true image_view:=true   # 6 drones circle->line + RViz + camera overlay
./run_v4_mission.sh 4 circle 6 3 false hide_camera:=true           # anti-leak test: must be PREFLIGHT_REJECTED
# pure-Python v4 (no ROS nodes), identical to the zip's run.py:
ros2 run swarm_integration v4_standalone --mode mission --drones 4 --task circle --seed 3 --seconds 60
```

The legacy pipeline below (`run_simulation.sh`, `simulation.launch.py`) is still available and now uses the v4
planner and controller libraries.

This workspace combines the user's three uploaded algorithms:

- **GCS Z Estimation Standalone V3**: unchanged `swarm_state_layer` filter/SwarmFusion, wrapped in `estimator_node`.
- **Swarm Planner V2.1 Corrected**: unchanged `swarm_planner` reference generator, wrapped in `planner_node`.
- **InterIIT Cascaded PID ROS2 V2.1 Reviewed**: original `swarm_cascaded_controller` package, unchanged. It publishes **RC candidates only**.

The new `swarm_integration` package supplies a synthetic camera/barometer/heading and toy RC-inversion point-mass plant, plus metrics/RViz markers. There is no Gazebo model or calibrated Pluto dynamics in this ZIP.

## Recommended platform
Ubuntu 24.04 + **ROS 2 Jazzy**; Python3, NumPy, SciPy, colcon. ROS installation: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html . Avoid mixing a pip virtualenv with apt-managed ROS Python unless you know the ABI constraints.

## Fast launch (ROS 2 already installed)

```bash
cd InterIIT_Swarm_ROS2_Integrated
source /opt/ros/jazzy/setup.bash
sudo apt install -y python3-numpy python3-scipy python3-pytest python3-colcon-common-extensions
colcon build --symlink-install
source install/setup.bash
ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle
```

Next terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/PATH_TO/InterIIT_Swarm_ROS2_Integrated/install/setup.bash
ros2 topic echo /swarm/metrics
ros2 topic echo /swarm/control_status
ros2 topic hz /swarm/desired_trajectory
```

Change `drones:=7` or `drones:=10` and `task:=line` to test others. `wave_seconds:=8.0` requests a smooth wave stop after eight seconds in WAVE. `wave_seconds:=0.0` runs continuously.

RViz: `rviz2`; set **Fixed Frame** = `map`, Add -> By topic -> `/swarm/markers` (**MarkerArray**). Solid spheres = actual synthetic drone positions; smaller translucent spheres = requested planner targets.

After `COMPLETE` request another mission:

```bash
ros2 service call /swarm/request_line std_srvs/srv/Trigger "{}"
ros2 service call /swarm/request_circle std_srvs/srv/Trigger "{}"
```

A wave can be stopped immediately with `ros2 service call /swarm/stop_wave std_srvs/srv/Trigger "{}"`.

Camera dropout fault injection:

```bash
ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle dropout_start:=10.0
```

Dropout occurs 10 seconds after plant startup and lasts 2 seconds; reference generation should block on stale localization and the PID stop publishing new RC candidates. **The synthetic plant's command timeout results in an ideal hover; real drones would require their own independently verified failsafe.**

## Before installing ROS 2: pure Python full-loop check

Run from the workspace root (Linux):

```bash
export PYTHONPATH="$PWD/src/swarm_integration:$PWD/src/swarm_cascaded_controller"
python3 -m swarm_integration.offline_bench --drones 4 --task circle --seconds 9
python3 -m swarm_integration.offline_bench --drones 10 --task line --seconds 23
python3 -m pytest -q src/swarm_integration/tests
```

The offline harness uses **all three actual algorithms** and simulates RC preview quantization + first-order acceleration response. The offline harness and the ROS nodes are separate harnesses; only the Python harness was executable in the packaging environment.

## Documentation

- [TEAMMATE_HANDOFF.md](docs/TEAMMATE_HANDOFF.md) — exact steps to give the ROS teammate, what to learn, launch checks, Gazebo replacement plan.
- [TOPICS_AND_FRAMES.md](docs/TOPICS_AND_FRAMES.md) — precise ROS message contracts, frames, timestamps, field semantics, frequencies.
- [INTEGRATION_AUDIT.md](docs/INTEGRATION_AUDIT.md) — assumptions, risks, limits, what is not done.
- [VERIFICATION.md](docs/VERIFICATION.md) — tests actually executed and their results.
- `upstream_tests/` — the three original packages' unit tests retained for reference.

## Safety note

The use of the word `flight_ready` in the synthetic estimator health is **only a controller input quality gate** (sensor freshness, covariance and warm-up); it is NOT hardware authorization. The **actual actuator bridge is not supplied**. Never route `/swarm/rc_candidates` into a real Pluto without independently verified mapping, watchdogs, authority limits, operator kill, timing and hardware commissioning.
