# Inter IIT Swarm — v4 Simulation Framework

> **⚠️ SIMULATION ONLY.** No hardware bridge, no real arming. All plant parameters, camera models, and RC-mapping numbers are **PROVISIONAL** — they must be measured on real hardware before any flight claim.

A complete ROS 2 Jazzy simulation of a multi-quadrotor swarm performing synchronized travelling-wave formations. The pipeline runs end-to-end: **ground start → overhead RGB-D camera → ArUco + depth perception → GCS fusion → mission executive → independent fault supervisor → cascaded PID with safety gate → delayed RC link → 6-DoF rigid-body physics**.

---

## Table of Contents

- [What This Project Does](#what-this-project-does)
- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Quick Start (Your First Simulation)](#quick-start-your-first-simulation)
- [System Architecture](#system-architecture)
  - [Data Flow Diagram](#data-flow-diagram)
  - [ROS 2 Nodes Explained](#ros-2-nodes-explained)
  - [Mission Phases](#mission-phases)
  - [Supervisor Safety Modes](#supervisor-safety-modes)
- [Project File Structure](#project-file-structure)
- [Running Simulations — Complete Guide](#running-simulations--complete-guide)
  - [Method 1: Custom Missions (run_v4_mission.sh)](#method-1-custom-missions-run_v4_missionsh)
  - [Method 2: Fault Scenarios (run_scenario.sh)](#method-2-fault-scenarios-run_scenariosh)
  - [Method 3: Visual Demos](#method-3-visual-demos)
  - [Watching in Gazebo](#watching-in-gazebo)
- [All Available Fault Scenarios](#all-available-fault-scenarios)
- [Understanding Simulation Output](#understanding-simulation-output)
- [Creating Your Own Scenarios](#creating-your-own-scenarios)
- [Running Tests](#running-tests)
- [Configuration Reference](#configuration-reference)
  - [CLI Flags](#cli-flags)
  - [Launch Parameters (key:=value)](#launch-parameters-keyvalue)
  - [Fault Kinds](#fault-kinds)
- [Timing & Clock Model](#timing--clock-model)
- [Troubleshooting & FAQs](#troubleshooting--faqs)
- [Where to Change What](#where-to-change-what)
- [Known Limitations](#known-limitations)
- [Imports & Starting v5](#imports--starting-v5)

---

## What This Project Does

This simulator models a swarm of 1–10 miniature quadrotors (based on the Pluto drone platform) flying in coordinated formations (circle, line, or both in sequence) while performing a synchronized vertical travelling wave. The entire perception-to-control pipeline is simulated:

1. **Physics**: Each drone is a 6-DoF rigid body with motor dynamics, gravity, and optional wind/gusts.
2. **Camera**: An overhead RGB-D camera renders ArUco markers on each drone and produces color + depth images.
3. **Perception**: ArUco detection + depth-based 3D localization, with realistic noise and latency.
4. **Estimation**: An extended Kalman filter fuses camera detections with barometric altitude and IMU heading.
5. **Planning**: Hungarian slot assignment for formation geometry, 3D A* for collision-free transitions, and a phase-synchronized travelling wave generator.
6. **Control**: Cascaded PID controller (position → velocity → attitude → RC commands) with a safety quadratic program (QP) gate for collision avoidance.
7. **Supervision**: An independent fault supervisor that monitors tracking quality, communication health, and attitude limits — escalating through CONTINUE → HOLD → LAND → DISARM.

The framework includes **34 pre-built fault/disturbance scenarios** (communication dropouts, motor failures, wind gusts, sensor corruption, identity swaps, and cascading multi-fault combos) for systematic robustness testing.

---

## Prerequisites

| Requirement | Version | Notes |
|:---|:---|:---|
| **Ubuntu** | 24.04 LTS | WSL2 on Windows also works (WSLg provides the display) |
| **ROS 2** | Jazzy Jalisco | Must be installed at `/opt/ros/jazzy/` |
| **Python** | 3.12+ | Ships with Ubuntu 24.04 |
| **PyBullet** | Any | For the 3D visualization window (`pip install pybullet`) |
| **OpenCV** | ≥ 4.7 | With ArUco contrib module (`pip install opencv-contrib-python`) |
| **NumPy** | ≥ 1.24 | `pip install numpy` |
| **SciPy** | ≥ 1.10 | `pip install scipy` |
| **colcon** | Any | ROS 2 build tool (comes with ROS 2) |

### Optional (for development/testing)

| Tool | Purpose |
|:---|:---|
| `pytest ≥ 7` | Run the test suite |
| `matplotlib ≥ 3.7` | Plot benchmark results |
| `rqt_image_view` | View camera detection overlay (`--image-view` flag) |
| `rviz2` | Visualize desired vs actual paths (`--rviz` flag) |

---

## Installation

```bash
# 1. Clone the repository (or navigate to the existing workspace)
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4

# 2. Install Python dependencies
pip install numpy scipy opencv-contrib-python pybullet

# 3. Install dev dependencies (optional, for testing)
pip install pytest matplotlib

# 4. Build the ROS 2 workspace (the run scripts do this automatically, but you can do it manually)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

> **Note**: The first simulation run will calibrate the RGB-D camera model. This takes about **1 minute** and is then cached in `~/.ros/swarm_v4/` for all future runs.

---

## Quick Start (Your First Simulation)

### Step 1: Run the Baseline (No Faults)

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4
./run_v4_mission.sh
```

This launches **4 drones** in a **circle formation** with a **10-second travelling wave**, a **PyBullet 3D window**, at **real-time speed (1×)**. You will see:

1. **~0–6 s**: Drones take off one by one (staggered arming).
2. **~6–21 s**: Drones fly to their circular formation slots.
3. **~21 s**: The travelling wave begins — drones bob up and down in sequence.
4. **~31 s**: Wave ends, drones land and disarm.

**Window legend**: Bright lines = actual flight paths. Dark lines + balls = desired reference paths.

Press **Ctrl+C** in the terminal to close the simulation after landing.

### Step 2: Run a Fault Scenario

```bash
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_short_one
```

This injects a **0.4-second radio communication dropout** on drone D2 during the wave. The simulation will automatically exit when the mission completes, and print a result summary.

### Step 3: Check the Results

```bash
cat sim_logs/scenario_link_rc_blackout_short_one_*/mission_v4_n4_report.json | python3 -m json.tool | head -20
```

---

## System Architecture

### Data Flow Diagram

```
                         /clock (simulated time, published by the plant)
 v4_plant_node ───────────────────────────────────────────────────────────────┐
   │  /sim/truth_poses (camera only)                                          │ rc_candidates
   ▼                                                                          │
 v4_rgbd_camera_node ──color/depth images──► v4_perception_node               │
                                               │ /swarm/perception/detections  │
 plant ──baro_sample, imu_heading──────────┐   ▼                              │
                                           └► estimator_node ──estimated_state, estimator_health, heading
                                                   │                          │
                                                   ▼                          │
                                            v4_executive_node                 │
                                                   │ /swarm/mission_trajectory│
                                                   ▼                          │
                                            v4_supervisor_node  (safety gate) │
                                                   │ /swarm/desired_trajectory, /swarm/formation_status
                                                   ▼                          │
                                            controller_node ──────────────────┘
                                              /swarm/rc_candidates, /swarm/control_status
```

**Truth boundary**: Ground truth goes **only** to the camera renderer, the plant's barometer model, and metrics/logger. The estimator, executive, supervisor, planner, and controller **never see ground truth**. The `hide_camera:=true` anti-leak test verifies this boundary.

### ROS 2 Nodes Explained

| Node | Source File | What It Does |
|:---|:---|:---|
| **`v4_plant_node`** | `nodes/v4_plant_node.py` | 6-DoF rigid-body physics for N quadrotors. Publishes `/clock` (simulated time master). Simulates motor dynamics, gravity, wind, RC link delay/loss, and hardware faults (tilt kicks, motor degradation). |
| **`v4_rgbd_camera_node`** | `nodes/v4_rgbd_camera_node.py` | Simulated overhead RGB-D camera. Renders ArUco markers and depth maps with realistic noise, latency, and distortion. Self-calibrates on first run. |
| **`v4_perception_node`** | `nodes/v4_perception_node.py` | Detects ArUco markers in RGB images and extracts 3D positions using depth data. Publishes per-drone camera poses with uncertainty. |
| **`estimator_node`** | `nodes/estimator_node.py` | Extended Kalman Filter (EKF) fusing camera detections, barometric altitude, and IMU heading into smooth state estimates with covariance. |
| **`v4_executive_node`** | `nodes/v4_executive_node.py` | Mission sequencer: preflight checks → takeoff → formation planning → wave execution → landing. Coordinates identity verification during takeoff. |
| **`v4_supervisor_node`** | `nodes/v4_supervisor_node.py` | Independent safety monitor. Watches tracking quality, link health, and attitude limits. Escalates CONTINUE → HOLD → LAND. Can disarm individual drones at extreme tilt (≥60°). |
| **`controller_node`** | `controller/ros_node.py` | Cascaded PID controller (position → velocity → attitude → RC). Includes a safety QP gate for prospective collision avoidance. Outputs RC commands. |
| **`metrics_node`** | `nodes/metrics_node.py` | Computes real-time tracking RMSE, minimum drone separation, and maximum position error (uses ground truth). |
| **`logger_node`** | `nodes/logger_node.py` | Records full telemetry timeseries (CSV), mission summary, and console output to the run folder. |

### Mission Phases

The executive node drives the mission through these phases in order:

```
WAIT_SENSORS → DISCOVER → TAKEOFF → SETTLE → PLAN → ACQUIRE ⇄ RECOVERY → WAVE → COMPLETE → (TRANSITION → …) → LAND → DONE
```

| Phase | What Happens |
|:---|:---|
| **WAIT_SENSORS** | Waits until camera, perception, supervisor, and controller are all alive and publishing, plus a 2-second settling period. |
| **DISCOVER** | Preflight ground checks: verifies all ArUco markers are detected across 5 consecutive frames, checks initial ground spacing (≥ 0.84 m), confirms drones are inside the geofence, and on the ground. Fails → `PREFLIGHT_REJECTED`. |
| **TAKEOFF** | Staggered arming (0.6 s apart). Each drone climbs at 0.3 m/s using a trapezoidal velocity profile. The `IdentityMonitor` verifies that the drone that was commanded to arm is the one whose marker actually rose. |
| **SETTLE** | Hovers at target altitude until position is stable for 0.5 s. |
| **PLAN** | Submits formation planning to a worker thread: Hungarian algorithm assigns drones to formation slots, 3D A* computes collision-free transit paths. |
| **ACQUIRE** | Drones fly quintic trajectories to their assigned formation slots. |
| **RECOVERY** | If tracking error grows too large, the planner brakes the swarm and attempts a local replan. |
| **WAVE** | The synchronized travelling wave runs for `wave_seconds`. Drones bob up and down sinusoidally with coordinated phase offsets. |
| **COMPLETE** | Wave finished. If another task remains (e.g., `--task both`), transition to the next formation. |
| **TRANSITION** | Holds the finished formation until all drones settle below speed threshold, then plans the next formation. |
| **LAND** | Synchronized descent and motor disarming on touchdown. |
| **DONE** | Mission report (`mission_v4_n*_report.json`) is written. |

### Supervisor Safety Modes

The supervisor (`swarm_v4/controller/supervisor.py`, v5) runs independently from the executive and can override any
mission command. Full description, every monitor and its threshold, and the scenario coverage:
[`docs/FAILSAFE_SUPERVISOR.md`](docs/FAILSAFE_SUPERVISOR.md).

| Level | Swarm Mode | What Triggers It | What Happens |
|:---|:---|:---|:---|
| **Normal** | `CONTINUE` | Everything healthy | Mission trajectory is forwarded to the controller as-is. |
| **Hold** | `HOLD` | Perception gap, estimate jump, tilt > 25 deg, RC link loss, separation (ellipsoid) breach, controller blocked >= 0.5 s (time window, not exact tick counts), clock skew, high link RTT | All drones hold their current position; HOLD points are pushed out of the keep-out column of any drone that cannot be commanded. Executive may resume after the fault clears (up to 3 resumes), never while a drone is in fallback or identity-re-mapped. |
| **Land** | `LAND` | Persistent fault, controller blocked >= 2 s, identity swap, no progress (ACQUIRE/RECOVERY livelock), airborne time limit, fewer than N healthy drones | Coordinated landing; landing columns are spread horizontally, nobody descends onto another drone. |
| **Disarm** | `DISARMED` | Touchdown confirmed (camera or own baro), tumbling > 60 deg for 0.3 s, flyaway for 0.3 s, crashed on the ground | Motors cut. Per drone only. |

Per-drone authority (v5): only `CLOSED_LOOP` drones are given to the controller, so one blind, crashed, link-lost or
identity-suspect drone can no longer block the commands of every other drone. Drones the controller cannot use are
flown by the supervisor's own level + vertical-speed fallback RC (`FALLBACK`), or treated as uncommandable obstacles
(`NO_LINK`). Reproduce the fault matrix without ROS: `python3 tools/failsafe_matrix.py run all`.

---

## Project File Structure

```
InterIIT_Swarm_v4/
│
├── run_v4_mission.sh              # 🚀 Main launcher: build + start all ROS 2 nodes
├── run_scenario.sh                # 🧪 Run pre-defined fault/disturbance scenarios
├── watch_phase_offset_90deg.sh    # 👁️ Visual demo: watch a drone go out of phase
│
├── scenarios/                     # 📋 34 fault scenario definitions (JSON)
│   ├── README.md                  #    Scenario format docs, fault kinds, timing guide
│   ├── 00_nominal.json            #    Baseline: no faults (run this first!)
│   ├── link_rc_blackout_*.json    #    Communication dropout tests
│   ├── vision_*.json              #    Camera/perception fault tests
│   ├── phase_lag_*.json           #    Dynamics disturbance tests
│   ├── wind_*.json                #    Wind/gust tests
│   ├── sensor_*.json              #    Sensor corruption tests
│   ├── combo_*.json               #    Multi-fault stress tests
│   └── ...
│
├── tools/
│   └── scenario.py                # Scenario validator and command generator
│
├── src/swarm_v4/                  # 📦 The ROS 2 package
│   ├── launch/
│   │   └── v4_mission.launch.py   #    ROS 2 launch file (all node configuration)
│   ├── config/                    #    YAML config files
│   ├── rviz/                      #    RViz configuration
│   ├── models/                    #    3D models (Pluto drone URDF/meshes)
│   │   └── pluto_1_2/             #    Pluto 1.2 drone model
│   └── swarm_v4/                  # 🐍 Python source code
│       ├── __init__.py
│       ├── nodes/                 #    ROS 2 node wrappers (topics, timers, JSON)
│       │   ├── v4_plant_node.py   #       Physics simulation node
│       │   ├── v4_rgbd_camera_node.py     Camera simulation node
│       │   ├── v4_perception_node.py      ArUco detection node
│       │   ├── estimator_node.py  #       EKF state estimation node
│       │   ├── v4_executive_node.py       Mission sequencer node
│       │   ├── v4_supervisor_node.py      Safety supervisor node
│       │   ├── logger_node.py     #       Telemetry logger node
│       │   ├── metrics_node.py    #       Real-time metrics node
│       │   ├── pluto_viewer.py    #       3D window factory + PyBullet viewer (runs in own process)
│       │   ├── gazebo_viewer.py   #       Gazebo Harmonic viewer: world file, drone poses, path overlay
│       │   ├── pluto_dynamics.py  #       Drone dynamics helpers
│       │   ├── v4_common.py       #       Shared utilities (message builders, topic names)
│       │   ├── v4_path_viz_node.py#       RViz path visualization
│       │   ├── v4_render_worker.py#       Camera render worker process
│       │   └── v4_standalone.py   #       Standalone (non-ROS) mission runner
│       │
│       ├── controller/            #    🎮 Cascaded PID + Safety (NO ROS dependency)
│       │   ├── core.py            #       SwarmController: position→velocity→attitude→RC
│       │   ├── supervisor.py      #       FaultSupervisor: CONTINUE→HOLD→LAND logic
│       │   ├── ros_node.py        #       ROS 2 wrapper for the controller
│       │   └── timing.py          #       Timing utilities
│       │
│       ├── planner/               #    📐 Formation planning (NO ROS dependency)
│       │   ├── mission.py         #       SwarmPlanner: slot assignment + wave generation
│       │   ├── geometry.py        #       Circle/line formation geometry
│       │   ├── paths.py           #       3D A* path planner + quintic trajectories
│       │   ├── phase_sync.py      #       Travelling wave phase synchronization
│       │   ├── models.py          #       PlannerConfig, DroneState data classes
│       │   ├── acquisition_safety.py      CBF-style safety during transitions
│       │   ├── simulate.py        #       Offline planner simulation
│       │   └── cli.py             #       CLI for offline planner testing
│       │
│       ├── state_layer/           #    🔍 Perception & Estimation (NO ROS dependency)
│       │   ├── rgbd_perception.py #       ArUco + depth 3D localization
│       │   ├── filter_core.py     #       Extended Kalman Filter (EKF)
│       │   ├── fusion.py          #       Multi-drone state fusion
│       │   ├── calibration.py     #       Camera calibration
│       │   ├── marker_height.py   #       Marker-based height estimation
│       │   ├── cv_aruco_compat.py #       OpenCV ArUco version compatibility
│       │   ├── msp.py             #       MultiWii Serial Protocol parser
│       │   └── simulate.py        #       Offline estimation simulation
│       │
│       ├── simulation/            #    🔬 Physics & Sensor Models (NO ROS dependency)
│       │   ├── rigid_body.py      #       6-DoF rigid-body quadrotor physics
│       │   ├── rgbd_camera.py     #       RGB-D camera simulator (ray-casting renderer)
│       │   ├── plant.py           #       Plant interface
│       │   ├── marker_vision.py   #       Marker rendering model
│       │   ├── image_pipeline.py  #       Image processing pipeline
│       │   ├── integrated_flight.py       End-to-end flight simulation
│       │   ├── ground_vision_audit.py     Ground-level vision checks
│       │   ├── planning.py        #       Simulation-level planning
│       │   ├── offline_bench.py   #       Offline benchmarking
│       │   └── recovery_stress.py #       Recovery stress testing
│       │
│       ├── mission/               #    📝 Pure-Python reference mission (NO ROS dependency)
│       │   └── executive.py       #       Standalone mission executive
│       │
│       ├── viz/                   #    🎨 Visualization utilities
│       │   ├── palette.py         #       Color palette for drone trails
│       │   └── trails.py          #       3D path trail rendering
│       │
│       ├── sim_pacing.py          #    ⏱️ Vision-paced simulation clock
│       ├── swarm_size.py          #    📏 Swarm size validation
│       └── run_options.py         #    ⚙️ CLI option parsing
│
├── tests/                         # ✅ Test suite (340+ tests, no ROS needed)
│   ├── controller/                #    Controller unit tests
│   ├── planner/                   #    Planner unit tests
│   ├── estimator/                 #    Estimator unit tests
│   ├── perception/                #    Perception unit tests
│   ├── simulation/                #    Physics simulation tests
│   ├── supervisor/                #    Supervisor logic tests
│   ├── mission/                   #    End-to-end mission tests
│   ├── scenarios/                 #    Scenario JSON validation tests
│   ├── viz/                       #    Visualization tests
│   ├── test_sim_pacing.py         #    Vision pacer tests
│   ├── test_acquisition_recovery.py
│   ├── test_swarm_size_and_options.py
│   └── test_cli.py
│
├── examples/                      # 📚 Example scripts (no ROS needed)
│   ├── dry_run.py                 #    Planner dry run
│   ├── fusion_demo.py             #    Estimator fusion demo
│   ├── closed_loop_bench.py       #    Closed-loop benchmark
│   ├── final_bench.py             #    Full benchmark suite
│   ├── compare_z_methods.py       #    Height estimation comparison
│   ├── timing_analysis.py         #    Timing analysis
│   └── standalone_packet_demo.py  #    MSP packet demo
│
├── docs/                          # 📖 Documentation
│   ├── ARCHITECTURE.md            #    START HERE: nodes, topics, data flow
│   ├── FAILSAFE_SUPERVISOR.md     #    v5 safety supervisor: monitors, authority, fault matrix
│   ├── V4_INTEGRATION.md          #    How pure-Python v4 became ROS nodes
│   ├── controller/
│   │   ├── README.md              #    Controller gains, safety QP, RC mapping
│   │   └── HARDWARE_TIMING_HANDOFF.md
│   └── v4_reference/
│       ├── API_REFERENCE.md       #    Python API reference
│       ├── STATUS_AND_LIMITATIONS.md  Known limitations
│       ├── STANDALONE_V4_README.md
│       ├── CHANGELOG_AUDIT_REPAIRS.md
│       └── MEASUREMENT_AND_CAD_REQUIREMENTS.md
│
├── pytest.ini                     # Test configuration
├── requirements.txt               # Runtime dependencies
├── requirements-dev.txt           # Development dependencies
└── requirements-vision.txt        # Vision pipeline dependencies
```

> **Rule of thumb**: `nodes/` is plumbing (ROS topics, timers, JSON serialization). The actual algorithms live in `controller/`, `planner/`, `state_layer/`, and `simulation/` — these have **zero ROS dependency** and can be tested and used standalone.

---

## Running Simulations — Complete Guide

All commands are run from the workspace root:
```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4
```

### Method 1: Custom Missions (`run_v4_mission.sh`)

This is the primary launcher. It automatically builds the workspace, clears stale processes, and starts all ROS 2 nodes.

#### Basic Examples

```bash
# Default: 4 drones, circle formation, 10s wave, PyBullet 3D window, real-time
./run_v4_mission.sh

# Single drone (solo flight test)
./run_v4_mission.sh --drones 1

# 10 drones, circle → line transition, slower speed
./run_v4_mission.sh -n 10 --task both --wave 12 --speed 0.5x

# 6 drones with RViz path visualization
./run_v4_mission.sh -n 6 --task circle --rviz

# Headless (no window, fastest execution)
./run_v4_mission.sh --no-gui --no-paths -n 4 --wave 8

# Anti-leak test: camera disabled, mission MUST refuse to arm
./run_v4_mission.sh -n 4 hide_camera:=true

# With camera detection overlay viewer
./run_v4_mission.sh --image-view

# Custom wind conditions
./run_v4_mission.sh wind_x:=0.8 gust_sd_mps:=0.3

# Show all available options
./run_v4_mission.sh --help
```

#### How to Stop

- **With 3D GUI (default)**: The PyBullet window stays open after landing so you can inspect the result. Press **Ctrl+C** in the terminal to exit.
- **Auto-stop after landing**: Set `AUTO_STOP=1`:
  ```bash
  AUTO_STOP=1 ./run_v4_mission.sh -n 4
  ```
- **If a previous run is still open**: Use `--force` to kill it and start fresh:
  ```bash
  ./run_v4_mission.sh --force
  ```

### Method 2: Fault Scenarios (`run_scenario.sh`)

Pre-packaged fault/disturbance tests with known parameters and expected outcomes.

#### Step 1: Browse Available Scenarios

```bash
# List all 34 scenarios grouped by category
./run_scenario.sh list

# Validate all scenario JSON files (checks fault kinds, drone IDs, field names)
python3 tools/scenario.py validate all
```

#### Step 2: Run a Single Scenario

```bash
# Interactive with 3D window (auto-exits when drones land)
AUTO_STOP=1 ./run_scenario.sh 00_nominal

# Headless (fastest, auto-exits)
GUI=false ./run_scenario.sh link_rc_blackout_long_one

# Preview the exact ROS 2 command without running
./run_scenario.sh --dry-run wind_gusty

# Pass extra launch arguments
./run_scenario.sh wind_gusty rviz:=true
```

#### Step 3: Run ALL Scenarios (Full Regression Test)

```bash
# Runs every scenario one after another, headless (takes a long time!)
./run_scenario.sh all-headless
```

#### Recommended Testing Order

Start with the baseline and work up to harder faults:

```bash
# 1. Baseline (no faults — learn the mission timeline)
AUTO_STOP=1 ./run_scenario.sh 00_nominal

# 2. Mild fault (short comm dropout — should complete normally)
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_short_one

# 3. Severe fault (long comm dropout — expect FAULT_LANDING_COMPLETED)
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_long_one

# 4. Physical disturbance (wind gusts — watch tracking error grow)
AUTO_STOP=1 ./run_scenario.sh wind_gusty

# 5. Extreme dynamics (63° tilt kick — expect emergency landing)
AUTO_STOP=1 ./run_scenario.sh phase_lag_tilt_kick_extreme

# 6. Multi-fault cascade (stress test the whole supervisor ladder)
AUTO_STOP=1 ./run_scenario.sh combo_cascade
```

### Method 3: Visual Demos

```bash
# Watch a drone go 90° out of phase in the travelling wave
./watch_phase_offset_90deg.sh

# Same thing but slower (easier to follow)
RTF=0.3 ./watch_phase_offset_90deg.sh
```

### Watching in Gazebo

Every mission and every scenario can be watched in a **Gazebo Harmonic** window instead of PyBullet.
Gazebo is a *viewer* here, exactly like PyBullet: the physics is always the v4 plant (`v4_plant_node`, with its
link model and fault injection), so a run gives the same result whichever window you watch. Gazebo's own physics
is switched off (zero gravity, static drone models that are moved to the plant's true pose 30 times a second).

**One-time setup** (already done on this machine; `gz sim --versions` should print `8.x`):
```bash
sudo apt install gz-harmonic          # Gazebo Harmonic + its Python bindings (python3-gz-transport13, python3-gz-msgs10)
```
On WSL2 the window opens through WSLg; nothing else is needed.

**Run it:**
```bash
# any mission: add --gazebo (or --viewer gazebo)
./run_v4_mission.sh --gazebo
./run_v4_mission.sh --gazebo -n 6 --task both --wave 8
./run_v4_mission.sh --gazebo -n 10 --task circle --speed 0.5x

# any fault scenario: set VIEWER=gazebo
VIEWER=gazebo ./run_scenario.sh 00_nominal
VIEWER=gazebo ./run_scenario.sh link_rc_blackout_short_one
VIEWER=gazebo AUTO_STOP=1 ./run_scenario.sh phase_offset_90deg_one_drone    # window closes itself after landing

# directly with ros2 launch
ros2 launch swarm_v4 v4_mission.launch.py drones:=4 task:=circle viewer:=gazebo
```

**What you see** (same legend as the PyBullet window):

| In the window | Meaning |
|---|---|
| bright line, drone colour | where the drone **actually** went |
| dark line, same colour | the **desired** path (setpoints the controller was told to track) |
| dark ball | the desired position right now |
| white outline | arena edge (`PlannerConfig` x/y limits, ±3 m) |
| yellow outline | flight limit (arena minus `boundary_margin`) |
| red / green / blue axes | world X / Y / Z at the origin: the ground point under the camera centre (z = 0 is the ground) |
| black box on a pole | the overhead RGB-D camera (`camera_height_m`, default 5.01 m) |

The window's camera starts behind one arena corner; after that it is yours (left-drag rotate, right-drag/scroll zoom,
middle-drag pan). Drones are drawn without spinning rotors. `--no-paths` hides the trails and balls.

**Notes**
- Closing the Gazebo window does not stop the simulation (it runs in its own process, like PyBullet).
- The Gazebo window takes a few seconds to appear; the overlay starts as soon as it is up.
- `viewer:=gazebo-direct` runs the Gazebo server without a window (used by the tests).
- If a crashed run left Gazebo open, the next `run_v4_mission.sh` closes it. By hand: `pkill -f "gz sim.*pluto_swarm_world"`.
- Gazebo's own log for a run is `/tmp/pluto_gazebo_<pid>.log` (the path is printed when it starts).

---

## All Available Fault Scenarios

### Baseline
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `00_nominal` | No faults. Run this first to learn the timeline. | `COMPLETED` |

### Communication (Link) Faults
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `link_rc_blackout_short_one` | D2 loses RC link for 0.4 s (below 0.6 s failsafe) | `COMPLETED` (absorbed silently) |
| `link_rc_blackout_long_one` | D2 loses RC link for 3 s (above failsafe) | `FAULT_LANDING_COMPLETED` |
| `link_rc_blackout_all` | All drones lose RC for 2 s (GCS outage) | `FAULT_LANDING_COMPLETED` |
| `link_lossy_10pct` | 10% packet loss for the entire mission | `COMPLETED` (degraded tracking) |
| `link_high_latency` | 120 ms delay + 40 ms jitter on RC link | `COMPLETED` (reduced phase margin) |

### Vision / Perception Faults
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `vision_occlusion_short_one` | D2 marker hidden for 0.5 s | `COMPLETED` (estimator coasts) |
| `vision_occlusion_long_one` | D2 marker hidden for 3 s | `FAULT_LANDING_COMPLETED` |
| `vision_camera_blackout_short` | Camera offline for 1 s (all drones unseen) | May recover via resume |
| `vision_camera_blackout_long` | Camera offline for 4 s | `FAULT_LANDING_COMPLETED` |
| `vision_depth_bias_step` | Depth sensor reads 5 cm off for 5 s | `COMPLETED` (height error) |
| `vision_outlier_packet_one` | Bad position for D2: +0.3 m offset for 1 s | `COMPLETED` (estimator rejects) |
| `vision_identity_swap_midflight` | D1/D2 markers swapped mid-wave | Hard case — likely `FAULT_LANDING` |
| `vision_identity_swap_at_takeoff` | D1/D2 markers swapped before takeoff | `PREFLIGHT_REJECTED` (identity check) |
| `preflight_hide_camera` | Camera publishes nothing | `PREFLIGHT_REJECTED` |

### Sensor Faults
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `sensor_baro_jump_one` | D2 barometer jumps +0.15 m permanently | `COMPLETED` (camera dominates) |

### Dynamics / Disturbance
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `phase_lag_motor_mild` | D3 motor 0 loses 15% thrust | `COMPLETED` (lag + phase sync) |
| `phase_lag_motor_severe` | D3 motor 0 loses 50% thrust | `FAULT_LANDING_COMPLETED` |
| `phase_lag_tilt_kick_small` | D3 kicked 0.15 rad (~9°) | `COMPLETED` (short transient) |
| `phase_lag_tilt_kick_large` | D3 kicked 0.5 rad (~29°) | May trigger HOLD/RECOVERY |
| `phase_lag_tilt_kick_extreme` | D3 kicked 1.1 rad (~63°) | `FAULT_LANDING_COMPLETED` |
| `phase_lag_command_dropout` | D3 loses RC for 0.4 s | `COMPLETED` (phase lag test) |
| `wind_steady` | 0.8 m/s steady wind from mid-wave | `COMPLETED` (integral action) |
| `wind_gusty` | 0.8 m/s + random gusts (σ = 0.4) | `COMPLETED` (watch separation) |
| `wind_from_start` | 0.5 m/s + gusts from t = 0 (including takeoff) | `COMPLETED` (harder takeoff) |
| `plant_mass_heavier` | Drones 20% heavier than controller model | `COMPLETED` (altitude sag) |
| `plant_hover_rc_bias` | Hover throttle off by +25 RC units | `COMPLETED` (altitude overshoot) |
| `plant_slow_motors` | Motor time constant 1.6× slower | `COMPLETED` (sluggish response) |

### Multi-Fault Combos
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `combo_vision_then_link` | D2 occluded 1 s, then RC lost 1 s | Tests resume bookkeeping |
| `combo_wind_and_motor` | Gusts + D4 motor degraded | Tests safety tiers + phase sync |
| `combo_cascade` | Outlier → occlusion → tilt kick → blackout → baro jump | Full supervisor stress test |
| `six_drones_line_rc_blackout` | 6 drones, line formation, D5 RC lost 2 s | Non-default layout test |

### Phase Offset
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `phase_offset_90deg_one_drone` | D3 runs 90° ahead of wave phase | Tests PID + safety layer |
| `phase_offset_90deg_watch` | Same but with 45 s wave for visual observation | Visual demo |

---

## Understanding Simulation Output

Every simulation run generates a timestamped folder in `sim_logs/`:

```
sim_logs/scenario_<name>_<YYYYMMDD_HHMMSS>/
├── mission_v4_n4_report.json    # Machine-readable mission report
├── summary.txt                  # Human-readable metrics summary
├── timeseries.csv               # High-rate telemetry (positions, errors, tilt, separation)
└── console.log                  # Complete terminal output
```

### Reading the Mission Report (`mission_v4_n4_report.json`)

Key fields to check:

| Field | What It Tells You |
|:---|:---|
| `outcome` | `COMPLETED` = success, `FAULT_LANDING_COMPLETED` = safe abort, `PREFLIGHT_REJECTED` = never armed |
| `stop_reason` | Why the mission ended (e.g., `MAX_SECONDS_REACHED`, `null` = normal) |
| `mission_seconds` | Total simulated mission duration |
| `events` | Timestamped list of every major event (takeoff, wave start, faults detected, landing) |
| `faults_logged` | Every fault the supervisor detected, with severity and action taken |
| `supervisor_stats` | Count of HOLD, LAND, and DISARM events |
| `controller_emergency_ticks` | How many times the safety QP had to intervene |
| `phase_seconds` | Time spent in each mission phase |
| `plant.hard_landings` | Drones that touched down above safe speed |
| `plant.faults_injected` | Exactly what faults were applied and when |

### Quick Report Inspection

```bash
# One-liner to check outcome of the latest run
cat sim_logs/scenario_00_nominal_*/mission_v4_n4_report.json | python3 -c "
import json, sys
r = json.load(sys.stdin)
print(f'Outcome: {r[\"outcome\"]}')
print(f'Duration: {r[\"mission_seconds\"]}s')
print(f'Faults logged: {len(r[\"faults_logged\"])}')
print(f'Emergency ticks: {r[\"controller_emergency_ticks\"]}')
for e in r['events']:
    print(f'  t={e[0]:6.1f}s  {e[1]}')
"
```

### Reading the Summary (`summary.txt`)

```
VERDICT             : REACHED_WAVE_NOT_COMPLETED   flags: HOLD_USED(1)
max tracking error  : 1.153 m      closest approach: 0.455 m at t=38.8s
max tilt            : 36.9 deg     max |xy| excursion: 2.21 m (arena ±2.78 m)
safety HOLD entries : 1            REPLAN_REQUIRED seen: 0
```

Key metrics:
- **Tracking error**: How far any drone deviated from its reference (< 0.15 m is good).
- **Closest approach**: Minimum drone-to-drone distance (< 0.42 m = near collision).
- **Max tilt**: Largest attitude deviation (> 60° triggers disarm).
- **Safety HOLD entries**: How many times the supervisor paused the mission.

---

## Creating Your Own Scenarios

### 1. Copy an Existing Scenario

```bash
cp scenarios/00_nominal.json scenarios/my_custom_test.json
```

### 2. Edit the JSON

```json
{
  "name": "my_custom_test",
  "category": "custom",
  "description": "D2 motor degraded + wind gusts during the wave",
  "expected": "Expect D2 to lag behind the wave; supervisor may HOLD",
  "how_to_run": ["./run_scenario.sh my_custom_test"],
  "drones": 4,
  "task": "circle",
  "wave_seconds": 25,
  "seed": 3,
  "faults": [
    {"kind": "motor_degrade", "drone": "D2", "motor": 1, "scale": 0.7, "t0": 28.0},
    {"kind": "wind", "wind": [0.5, 0.3, 0], "gust_sd": 0.2, "t0": 25.0}
  ],
  "launch_args": {}
}
```

### 3. Validate Before Running

```bash
python3 tools/scenario.py validate my_custom_test
```

### 4. Run It

```bash
AUTO_STOP=1 ./run_scenario.sh my_custom_test
```

### Available Fault Kinds

| Kind | Required Fields | What It Does |
|:---|:---|:---|
| `rc_blackout` | `drone` (or `"all"`), `t0`, `t1` | Drops all RC commands to the drone for the given interval |
| `motor_degrade` | `drone`, `motor` (0–3), `scale` (1.0 = normal), `t0` | Permanently reduces one motor's thrust |
| `wind` | `wind` [x,y,z], `gust_sd` (optional), `t0` | Applies constant wind + random gusts |
| `tilt_kick` | `drone`, `angle_rad`, `t0` | Instantaneous attitude disturbance |
| `baro_jump` | `drone`, `offset` (m), `t0` | Barometer reading permanently shifts |
| `camera_blackout` | `t0`, `t1` | Camera produces no frames |
| `marker_occlusion` | `drone`, `t0`, `t1` | One drone's marker becomes invisible |
| `depth_bias` | `t0`, `t1`, `bias_m` | Depth sensor reads with a constant offset |
| `identity_swap` | `a`, `b`, `t0` | Two drones' marker IDs are swapped |
| `outlier_packet` | `drone`, `offset_m` [x,y,z], `t0`, `t1` | Injected bad position measurement |

> **Timing**: Fault times (`t0`, `t1`) are seconds after `MISSION_START`. In the reference run (4 drones, circle, seed 3), the wave starts at about **t + 21 s**, so `t0 = 28` lands inside the wave.

---

## Running Tests

The test suite has **340+ tests** that verify the algorithms without needing ROS 2:

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4

# Run all fast tests (~1 minute)
python3 -m pytest -q -m "not slow"

# Run specific subsystem tests
python3 -m pytest tests/controller/ -v         # Controller + PID
python3 -m pytest tests/planner/ -v            # Formation planning + wave sync
python3 -m pytest tests/estimator/ -v          # EKF state estimation
python3 -m pytest tests/perception/ -v         # ArUco detection
python3 -m pytest tests/supervisor/ -v         # Safety supervisor logic
python3 -m pytest tests/simulation/ -v         # Physics simulation
python3 -m pytest tests/test_sim_pacing.py -v  # Vision pacing
python3 -m pytest tests/viz/ -v                # Visualization (ProcessViewer)

# Run full end-to-end mission tests (takes several minutes)
python3 -m pytest -m slow tests/mission/ -v

# Validate all scenario JSON files
python3 -m pytest tests/scenarios/ -v
```

> **Note**: `pytest.ini` sets `pythonpath = . src/swarm_v4`, so tests run directly from the source tree without needing `colcon build`.

---

## Configuration Reference

### CLI Flags

| Flag | Values | Default | Description |
|:---|:---|:---|:---|
| `-n`, `--drones` | `1` – `10` | `4` | Number of drones |
| `--task` | `circle`, `line`, `both` | `circle` | Formation type. `both` = circle then line. |
| `--wave` | Seconds (float) | `10.0` | Duration of the travelling wave per formation |
| `--seed` | Integer | `3` | Random seed for ground positions and noise |
| `--speed` | `0.05x` – `2x` | `1x` | Simulation speed (upper bound; vision pacing may slow it) |
| `--gui` / `--no-gui` | — | `--gui` | Enable/disable PyBullet 3D window |
| `--paths` / `--no-paths` | — | `--paths` | Draw flight path trails in PyBullet |
| `--trail` | Integer | `150` | Number of path segments to keep per trail |
| `--rviz` | — | Off | Also start RViz with path markers |
| `--image-view` | — | Off | Also start rqt_image_view on camera overlay |
| `--faults` | JSON string | `""` | Inline fault injection |
| `--force` | — | Off | Kill any running simulation before starting |
| `-h`, `--help` | — | — | Show help text |

### Launch Parameters (`key:=value`)

These can be appended to either `run_v4_mission.sh` or `run_scenario.sh`:

| Parameter | Default | Description |
|:---|:---|:---|
| `link_delay_s` | `0.03` | RC command link latency (seconds) |
| `link_jitter_s` | `0.01` | RC link jitter (seconds) |
| `link_loss_prob` | `0.0` | Fraction of RC packets randomly dropped (0.0 – 1.0) |
| `wind_x` | `0.0` | Constant wind velocity in X (m/s) |
| `wind_y` | `0.0` | Constant wind velocity in Y (m/s) |
| `gust_sd_mps` | `0.0` | Standard deviation of turbulent gusts (m/s) |
| `mass_scale` | `1.0` | Drone mass multiplier (1.2 = 20% heavier) |
| `hover_rc_bias` | `0.0` | Hover throttle offset in RC units |
| `motor_tau_scale` | `1.0` | Motor time constant multiplier |
| `camera_hz` | `20.0` | RGB-D camera frame rate |
| `camera_height_m` | `5.01` | Camera mounting height |
| `hfov_deg` | `100.0` | Camera horizontal field of view |
| `vision_pacing` | `true` | Pause sim clock for slow vision pipeline |
| `vision_max_lag_s` | `0.04` | Max simulated lag allowed for vision processing |
| `hide_camera` | `false` | Anti-leak test: camera publishes nothing |
| `max_seconds` | `180.0` | Mission timeout (seconds) |
| `real_time_factor` | `1.0` | Requested simulation speed |
| `baro_report_sigma_m` | *(default)* | Barometer noise standard deviation |
| `heading_zero` | `false` | Force all headings to zero |

### Environment Variables

| Variable | Values | Effect |
|:---|:---|:---|
| `AUTO_STOP` | `0` / `1` | Auto-exit after mission report is written |
| `GUI` | `true` / `false` | Override 3D window on/off (for `run_scenario.sh`) |
| `LOG_DIR` | Path | Override the output log directory |
| `MAX_WAIT_S` | Seconds | Timeout for auto-stop to wait for a mission report (default 400) |
| `FORCE` | `0` / `1` | Same as `--force` flag |

---

## Timing & Clock Model

Understanding the timing model is critical for interpreting results:

- **Plant is the clock master.** The `v4_plant_node` publishes `/clock` (simulated time). Simulated time advances **only** when physics steps actually complete. This means:
  - A host stall (e.g., WSL2 pausing for 1–2 s) **pauses** the simulation rather than creating a sensor gap.
  - The plant runs with `use_sim_time:=false`; **every other node** runs with `use_sim_time:=true`.

- **Vision pacing**: When `vision_pacing:=true` (default), the physics clock waits for the Python RGB-D pipeline to finish processing each frame. This ensures the camera latency in simulated time stays bounded, regardless of how fast or slow the host machine is. `--speed` is therefore an **upper bound** — the simulation may run slower if your GPU/CPU cannot render fast enough.

- **Command delay (0.03 s)**: The estimator predicts state to t+0.03 s, the planner generates references for t+0.03 s, and the controller computes commands for t+0.03 s. This compensates for real-world communication and processing delays.

- **Node update rates**:

  | Component | Rate |
  |:---|:---|
  | Physics | 100 Hz |
  | Ground truth / Heading | 50 Hz |
  | Barometer / Telemetry | 20 Hz |
  | Camera | 20 Hz |
  | Estimator / Executive / Supervisor | 50 Hz |
  | Controller (inner loop) | 50 Hz |
  | Controller (position loop) | 10 Hz |

---

## Troubleshooting & FAQs

### Q1: Why doesn't the simulation close after the drones land?
**Answer**: By default (`GUI=true`), the PyBullet 3D window stays open intentionally so you can inspect where the drones landed and examine final trails. Press **`Ctrl+C`** in your terminal to exit.
* To make it **auto-exit** as soon as landing completes and the report is written, run with:
  ```bash
  AUTO_STOP=1 ./run_v4_mission.sh
  # or
  AUTO_STOP=1 ./run_scenario.sh <scenario_name>
  ```
* Running headless (`GUI=false` or `--no-gui`) turns on auto-exit automatically.

---

### Q2: Why does starting a new simulation say another one is already running?
**Answer**: All simulation runs share global ROS 2 topics. To prevent two simulations from cross-talking, the runner checks if nodes are already active.
* Simply pass `--force` to terminate the lingering processes and launch fresh:
  ```bash
  ./run_v4_mission.sh --force
  ```
* Or manually kill them:
  ```bash
  pkill -9 -f "v4_|swarm_|ros2"
  ```

---

### Q3: Why does my simulation run slower than requested (e.g. at 0.7x when I asked for 1x)?
**Answer**: This is due to **vision pacing** (`vision_pacing:=true`).
Rendering overhead for the pure-Python RGB-D camera takes ~60–100 ms of wall time per frame. The simulation clock deliberately slows down to ensure simulated camera latency never exceeds realistic physical limits. Your `--speed` flag is a target upper bound.

---

### Q4: Why did my simulation abort with `PREFLIGHT_REJECTED`?
**Answer**: Before arming, the executive performs strict ground safety checks during the `DISCOVER` phase:
1. All optical markers must be continuously detected across 5 consecutive frames.
2. Initial drone spacing on the ground must be $\ge 0.84\text{ m}$.
3. Drones must be inside the arena geofence and on the floor ($|z| < 0.08\text{ m}$).
4. If testing `hide_camera:=true`, `PREFLIGHT_REJECTED` is the **expected** behavior (proves the controller cannot cheat using ground truth).

---

### Q5: Can I close the 3D PyBullet window without crashing the flight?
**Answer**: **Yes.** The viewer runs as an isolated independent subprocess (`ProcessViewer`). If you close the 3D window or if X11 drops, you will see `[pluto_viewer] 3-D window process ended; the simulation keeps running`. The physics, perception, and flight mission continue to touchdown.

---

## Where to Change What

| Want to change… | Edit |
|:---|:---|
| Formation shape / wave / collision avoidance | `planner/` |
| Fusion filter, detection quality, height estimate | `state_layer/` |
| PID gains, safety QP, RC mapping | `controller/core.py`, launch params |
| Drone physics, link delay, faults | `simulation/rigid_body.py`, `nodes/v4_plant_node.py` |
| Mission sequence, preflight, takeoff, resume | `nodes/v4_executive_node.py` |
| Hold / land / disarm rules | `controller/supervisor.py` (logic), `nodes/v4_supervisor_node.py` (wiring) |
| A topic, QoS, or message field | the node file in `nodes/` plus `nodes/v4_common.py` |
| Launch arguments / parameters | `launch/v4_mission.launch.py` |
| Add a new fault scenario | Create a JSON in `scenarios/`, validate with `python3 tools/scenario.py validate <name>` |

---

## Known Limitations

> See [docs/v4_reference/STATUS_AND_LIMITATIONS.md](docs/v4_reference/STATUS_AND_LIMITATIONS.md) for the full list.

- **Simulation only** — do not route `/swarm/rc_candidates` to hardware.
- **All drone parameters are provisional** (mass, inertia, thrust coefficients, motor time constant). They must be measured on real Pluto hardware.
- **RC-loss failsafe behavior is assumed** (level + gentle descent after 0.6 s). Actual Pluto firmware behavior is unverified.
- **Yaw is not estimated from vision** — the IMU heading is used directly.
- **The RGB-D renderer is analytical** (ray-casting): no lighting, motion blur, rolling shutter, or reflective surfaces. A real depth sensor will have failure modes this simulator does not model.
- **Phase continuity** of the travelling wave is not preserved across a HOLD/resume; the wave restarts.
- **In-flight marker identity swap** is not detected in time (the IdentityMonitor only checks during takeoff).
- **Safety gate honesty**: The collision avoidance QP is a sampled linear approximation, not a control barrier function or certified emergency controller.

---

## Imports & Starting v5

Everything is namespaced under `swarm_v4`:

```python
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.controller.core import SwarmController
from swarm_v4.state_layer.fusion import SwarmFusion
from swarm_v4.simulation.rigid_body import RigidBodyQuad
```

To create a v5 alongside v4:

```bash
cp -r src/swarm_v4 ../InterIIT_Swarm_v5/src/swarm_v5
cd ../InterIIT_Swarm_v5/src/swarm_v5
grep -rl swarm_v4 . | xargs sed -i 's/swarm_v4/swarm_v5/g'
mv swarm_v4 swarm_v5   # inner package dir
```

Keep v4 frozen as the reference; prefer git tags/branches for history and copy only when you need both runnable simultaneously.

---

## License

MIT

## Maintainer

Inter IIT Swarm Team
