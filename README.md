# Inter IIT Swarm — Multi-Quadrotor Simulation Framework (v4.2)

> **⚠️ SIMULATION ONLY.** No hardware bridge, no real arming. All plant parameters, camera models, and RC-mapping numbers are **PROVISIONAL** — they must be measured on real hardware before any flight claim.

A complete ROS 2 Jazzy simulation of a multi-quadrotor swarm (1–10 drones) performing synchronized travelling-wave formations. The pipeline runs end-to-end: **ground start → GCS-drone clock synchronization → overhead RGB-D camera → ArUco + depth perception → EKF state fusion → mission executive → Conflict-Based Search (CBS) formation planning → hardened independent fault supervisor (v5) → cascaded heading-aligned PID with safety QP gate → delayed RC link → 6-DoF rigid-body physics → smooth exponential landing**.

---

## Highlights of Version 4.2

* **Hardened Failsafe Supervisor (v5)**: Per-drone authority isolation (`CLOSED_LOOP`, `FALLBACK`, `FALLBACK_CTRL`, `NO_LINK`, `OFF`). A degraded, crashed, blind, or link-lost drone no longer blocks healthy swarm members. Features horizontal keep-out columns, leaky-bucket controller block accumulator, dual-source (camera + baro) touchdown verification, and an independent supervisor fallback RC channel.
* **Optimized Conflict-Based Search (CBS+) Acquisition Planner**: A 6-tier planning ladder (`direct` → `cbs` → `cbs_deep` → `prioritized` → v4 fallback) that cuts acquisition makespan and planning times while guaranteeing collision-free transitions.
* **Centralized Parameter Management (`drone_params.yaml`)**: The single source of truth for flight limits, formation spacing, wave dynamics, rotation, takeoff, landing profiles, cascaded PID gains, and failsafe thresholds. Edits take effect on the next run with **no rebuild required**.
* **Smooth Exponential Landing Profile**: Height-dependent velocity decay ($v(h) = v_{touchdown} + (v_{sink} - v_{touchdown})(1 - e^{-h/h_{slowdown}})$) eliminates hard touchdown impacts across nominal flights and emergency fault landings.
* **Heading-Aligned Cascaded PID Controller**: The controller rotates desired world accelerations into the body frame using measured IMU yaw, allowing drones to translate immediately in any direction (forward, sideways, or backward) without needing to yaw first.
* **GCS ↔ Drone Clock Synchronization (`clock_sync_node`)**: Sub-millisecond NTP-style ping-pong probe protocol measuring round-trip latency and clock offsets before arming.
* **Dual 3D Visualization Engines**: Watch simulations in **Gazebo Harmonic** (the default; `--gazebo` / `--viewer gazebo`) or **PyBullet** (fast, lightweight; `--pybullet`, also the automatic fallback when Gazebo is not installed), featuring custom worlds, drone models, arena boundaries, origin axes, overhead camera, and real-time path trails.
* **Offline Matrix & Benchmarking Tools**: Pure-Python scenario runner (`tools/failsafe_matrix.py`) testing all 34 scenarios without ROS, and an acquisition planner benchmark suite (`tools/planner_benchmark.py`).
* **512 Offline Tests**: Comprehensive unit and integration test suite covering algorithms, filters, planners, supervisors, physics, and viewers without requiring live ROS 2 daemons.

---

## Table of Contents

- [What This Project Does](#what-this-project-does)
- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Quick Start (Your First Simulation)](#quick-start-your-first-simulation)
- [System Architecture](#system-architecture)
  - [Data Flow Diagram](#data-flow-diagram)
  - [ROS Graph Overview](#ros-graph-overview)
  - [ROS 2 Nodes Explained](#ros-2-nodes-explained)
  - [Mission Phases](#mission-phases)
  - [Hardened Failsafe Supervisor (v5)](#hardened-failsafe-supervisor-v5)
  - [Optimized Acquisition Planner & CBS](#optimized-acquisition-planner--cbs)
  - [Smooth Landing Dynamics](#smooth-landing-dynamics)
- [Centralized Parameter Configuration (`drone_params.yaml`)](#centralized-parameter-configuration-drone_paramsyaml)
- [Project File Structure](#project-file-structure)
- [Running Simulations — Complete Guide](#running-simulations--complete-guide)
  - [Method 1: Custom Missions (`run_v4_mission.sh`)](#method-1-custom-missions-run_v4_missionsh)
  - [Method 2: Fault Scenarios (`run_scenario.sh`)](#method-2-fault-scenarios-run_scenariosh)
  - [Method 3: Visual Demos & Diagnostics](#method-3-visual-demos--diagnostics)
  - [Watching in Gazebo Harmonic](#watching-in-gazebo-harmonic)
  - [Offline Tools (Pure Python)](#offline-tools-pure-python)
- [All Available Fault Scenarios](#all-available-fault-scenarios)
- [Understanding Simulation Output](#understanding-simulation-output)
- [Creating Your Own Scenarios](#creating-your-own-scenarios)
  - [Available Fault Kinds](#available-fault-kinds)
- [Running Tests](#running-tests)
- [Configuration Reference](#configuration-reference)
  - [CLI Flags](#cli-flags)
  - [Launch Parameters (`key:=value`)](#launch-parameters-keyvalue)
  - [Environment Variables](#environment-variables)
- [Timing, Pacing & Clock Model](#timing-pacing--clock-model)
- [Troubleshooting & FAQs](#troubleshooting--faqs)
- [Where to Change What](#where-to-change-what)
- [Known Limitations & Hardware Handoff](#known-limitations--hardware-handoff)
- [Imports & Starting v5](#imports--starting-v5)
- [License & Maintainers](#license--maintainers)

---

## What This Project Does

This simulator models a swarm of 1–10 miniature quadrotors (based on the Pluto drone platform) flying coordinated formations (circle, line, or chained transitions) while executing a synchronized vertical travelling wave. The entire perception-to-control pipeline is simulated:

1. **Physics**: 6-DoF rigid-body equations of motion with motor lag, gravity, aerodynamic drag, ground reaction, and optional wind/gusts.
2. **Clock Sync**: GCS synchronizes with each drone via NTP-style probe/reply packets before takeoff to bound timing skew.
3. **Overhead Camera**: Overhead RGB-D camera model rendering ArUco markers on each drone, producing depth maps and color images with realistic sensor noise and latency.
4. **Perception**: ArUco detection and depth-based 3D localization with distortion models.
5. **Estimation**: Extended Kalman Filter (EKF) fusing camera detections, barometric altitude, and IMU heading with fixed-lag out-of-order replay.
6. **Planning**: Hungarian slot assignment for formation geometry, Conflict-Based Search (CBS+) acquisition ladder, and phase-synchronized travelling wave generator.
7. **Control**: Cascaded PID controller (position → velocity → attitude → RC commands) with body-frame heading alignment and a safety Quadratic Program (QP) gate for prospective collision avoidance.
8. **Supervision**: Hardened independent fault supervisor with per-drone authority isolation, horizontal keep-out columns, leaky-bucket block detection, and fallback descent.
9. **Touchdown**: Exponential height-dependent decay profile for smooth, soft touchdowns and automatic disarming.

The framework includes **34 pre-built fault/disturbance scenarios** (communication blackouts, sensor jumps, occlusions, identity swaps, motor thrust degradation, wind gusts, tilt kicks, and multi-fault cascades) for systematic resilience testing.

---

## Prerequisites

| Requirement | Version | Notes |
|:---|:---|:---|
| **Ubuntu** | 24.04 LTS | WSL2 on Windows also works (WSLg provides the GUI display) |
| **ROS 2** | Jazzy Jalisco | Must be installed at `/opt/ros/jazzy/` |
| **Python** | 3.12+ | Ships with Ubuntu 24.04 |
| **PyBullet** | Any | Fallback / `--pybullet` 3D visualizer (`pip install pybullet`) |
| **OpenCV** | ≥ 4.7 | With ArUco contrib module (`pip install opencv-contrib-python`) |
| **NumPy** | ≥ 1.24 | `pip install numpy` |
| **SciPy** | ≥ 1.10 | `pip install scipy` |
| **colcon** | Any | ROS 2 build tool (`python3-colcon-common-extensions`) |

### Optional / Visualization Tools

| Tool | Purpose | Install Command |
|:---|:---|:---|
| **Gazebo Harmonic** | Default 3D visualizer window (without it the script falls back to PyBullet) | `sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10` |
| **pytest** | Run the 512-test suite (`pytest ≥ 7`) | `pip install pytest` |
| **matplotlib** | Plot benchmark results (`matplotlib ≥ 3.7`) | `pip install matplotlib` |
| **rqt_image_view** | View camera detection overlay (`--image-view`) | `sudo apt install ros-jazzy-rqt-image-view` |
| **rviz2** | Visualize desired vs actual paths (`--rviz`) | `sudo apt install ros-jazzy-rviz2` |

---

## Camera modes: RGB-D or RGB-only

The swarm runs with either camera pipeline; both publish the same topics, so the planner, controller, supervisor and
executive are identical in both.

| mode | camera | perception | estimator | select |
|---|---|---|---|---|
| `rgbd` (default) | depth camera | ArUco + depth back-projection | `estimator_node` (RGB-D, unchanged) | nothing / `--camera-mode rgbd` |
| `rgb` | RGB-only (Logitech C920, any webcam) | ArUco corners -> pixel ray + marker-size range | `rgb_estimator_node` (ray + range + barometer) | `--camera-mode rgb` or `CAMERA_MODE=rgb` |

```bash
./run_v4_mission.sh -n 4                          # RGB-D (default)
./run_v4_mission.sh -n 4 --camera-mode rgb        # RGB-only camera
CAMERA_MODE=rgb ./run_scenario.sh sensor_baro_jump_one
ros2 launch swarm_v4 hardware_mission.launch.py   # real webcam: RGB estimator by default; estimator:=legacy for the old one
```

A monocular camera measures direction well and distance poorly, so the RGB estimator keeps the pixel ray and the
marker-size range apart, takes height mainly from each drone's barometer (calibrated on the floor, tracked in flight
against the camera range) and propagates the height uncertainty into x and y. Design, measurements, benchmark and
limits: [docs/RGB_ESTIMATOR.md](docs/RGB_ESTIMATOR.md).

---

## Installation

```bash
# 1. Clone the repository (or navigate to the existing workspace)
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4

# 2. Install Python dependencies
pip install numpy scipy opencv-contrib-python pybullet

# 3. Install dev and testing dependencies (optional)
pip install pytest matplotlib

# 4. (Optional) Install Gazebo Harmonic for the Gazebo viewer backend
sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10

# 5. Build the ROS 2 workspace
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

> **Note**: The first simulation run will calibrate the RGB-D camera model. This takes about **1 minute** and is cached in `~/.ros/swarm_v4/` for all subsequent runs.

---

## Quick Start (Your First Simulation)

### Step 1: Run the Baseline (PyBullet Window)

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4
./run_v4_mission.sh
```

This launches **4 drones** in a **circle formation** with a **10-second travelling wave**, a **PyBullet 3D window**, at **real-time speed (1×)**.

* **~0–6 s**: Clock sync verification, then staggered takeoff (0.6 s apart).
* **~6–21 s**: CBS formation planning and transit to assigned formation slots.
* **~21–31 s**: Travelling wave begins — drones bob up and down sinusoidally with coordinated phase offsets.
* **~31 s+**: Smooth landing decay profile to touchdown, followed by automatic disarming.

**Window legend**: Bright lines = actual flight paths. Dark lines + balls = desired reference setpoints.

Press **Ctrl+C** in the terminal to close the simulation after landing (or use `AUTO_STOP=1` to auto-exit).

### Step 2: Run in Gazebo Harmonic

```bash
# Using the CLI flag shorthand:
./run_v4_mission.sh --gazebo

# Or using launch arguments (with custom formation and 10 render workers):
./run_v4_mission.sh viewer:=gazebo task:=line render_workers:=10

# Or clean hybrid (recommended):
./run_v4_mission.sh --gazebo --task line render_workers:=10
```

Launches the mission inside Gazebo Harmonic, displaying 3D drone models, the arena boundaries, origin axes, overhead camera mount, and real-time path overlays.

### Step 3: Run a Fault Scenario

```bash
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_short_one
```

Injects a **0.4-second radio communication blackout** on drone `D2` during the wave. The simulation automatically exits when landing completes and prints a metrics summary.

### Step 4: Check Results

```bash
cat sim_logs/scenario_link_rc_blackout_short_one_*/mission_v4_n4_report.json | python3 -m json.tool | head -30
```

---

## System Architecture

### Data Flow Diagram

```
                         /clock (simulated time master, published by the plant)
  v4_plant_node ────────────────────────────────────────────────────────────────────────┐
    │  /sim/truth_poses (camera only)                                                   │
    ▼                                                                                   │
  v4_rgbd_camera_node ──color/depth images──► v4_perception_node                        │
                                                │ /swarm/perception/detections          │
  plant ──baro_sample, imu_heading──────────┐   ▼                                       │
                                            └► estimator_node ──estimated_state, health │
                                                    │                                   │
  clock_sync_node ◄──probes/replies──► plant        ▼                                   │
         │ /swarm/time_sync/status            v4_executive_node                         │
         └─────────────────────────────────►        │ /swarm/mission_trajectory         │
                                                    ▼                                   │
                                              v4_supervisor_node (safety gate v5)       │
                                               │ /swarm/desired_trajectory              │
                                               │ /swarm/formation_status                │
                                               ├─ supervisor fallback RC ───────────────┤
                                               ▼                                        ▼
                                              controller_node ──rc_candidates──► v4_plant_node
                                               /swarm/control_status
```

**Truth Boundary**: Ground truth goes **only** to the camera raycaster, the plant's internal barometer model, and the metrics/logger nodes. The estimator, executive, supervisor, planner, and controller **never see ground truth**. Running `hide_camera:=true` must terminate in `PREFLIGHT_REJECTED` — proving the control stack cannot cheat using ground truth.

### ROS Graph Overview

The full runtime ROS computation graph with topic names, QoS bindings, and inter-node relationships is documented and visualized in [rosgraph.png](rosgraph.png).

---

### ROS 2 Nodes Explained

| Node | Source File | Description |
|:---|:---|:---|
| **`v4_plant_node`** | `nodes/v4_plant_node.py` | 6-DoF rigid-body quadrotor dynamics for $N$ drones. Publishes `/clock` (simulation time master). Models motor lag, drag, ground interaction, RC link latency/jitter, baro/IMU noise, and hardware fault injection. |
| **`clock_sync_node`** | `nodes/clock_sync_node.py` | GCS ↔ drone clock synchronizer. Exchanges high-rate probe/reply packets, computes offset and RTT bounds, and gates mission arming (`/swarm/time_sync/status`). |
| **`v4_rgbd_camera_node`** | `nodes/v4_rgbd_camera_node.py` | Overhead RGB-D camera simulator using ray-casting. Renders ArUco markers and depth frames with optical noise, latency, and lens geometry. Self-calibrates on first start. |
| **`v4_perception_node`** | `nodes/v4_perception_node.py` | Detects ArUco markers in RGB images, computes depth-assisted 3D positions, and publishes camera-frame poses with covariance. |
| **`estimator_node`** | `nodes/estimator_node.py` | Extended Kalman Filter (EKF) with fixed-lag out-of-order replay fusing camera poses, barometric altitude, and IMU heading into smooth state estimates. |
| **`v4_executive_node`** | `nodes/v4_executive_node.py` | Mission sequencer: preflight checks → takeoff → CBS formation planning → wave execution → transition → landing. Manages `IdentityMonitor`. |
| **`v4_supervisor_node`** | `nodes/v4_supervisor_node.py` | Hardened safety supervisor (v5). Monitors tracking quality, attitude, RC health, and separation. Governs per-drone authority, keep-out columns, and fallback RC. |
| **`controller_node`** | `controller/ros_node.py` | Cascaded PID controller (position → velocity → attitude → RC) with heading-aligned frame transformations and a safety QP gate. |
| **`metrics_node`** | `nodes/metrics_node.py` | Evaluates real-time tracking RMSE, closest drone-to-drone approach, and maximum position error against ground truth. |
| **`logger_node`** | `nodes/logger_node.py` | Streams telemetry timeseries (CSV), run configuration, events, and metrics summary to timestamped log folders. |
| **`pluto_viewer.py`** | `nodes/pluto_viewer.py` | Multi-process PyBullet 3D visualizer showing actual flight trails and desired setpoints. |
| **`gazebo_viewer.py`** | `nodes/gazebo_viewer.py` | Gazebo Harmonic 3D visualizer rendering models, arena borders, axes, and flight trails via `gazebo_render_backend.py`. |
| **`v4_path_viz_node`** | `nodes/v4_path_viz_node.py` | Publishes ROS standard visualization markers (`/swarm/viz/paths`) for RViz inspection. |

---

### Mission Phases

The executive drives the swarm sequentially through these phases:

```
WAIT_SENSORS → DISCOVER → TAKEOFF → SETTLE → PLAN → ACQUIRE ⇄ RECOVERY → WAVE → COMPLETE → (TRANSITION → …) → LAND → DONE
```

* **WAIT_SENSORS**: Verifies all nodes (`camera`, `perception`, `supervisor`, `controller`, `clock_sync`) are publishing, then waits 2.0 s for filter settling.
* **DISCOVER (Preflight)**: Enforces pre-arm safety checks:
  1. All ArUco markers detected across 5 consecutive frames ($\sigma < 0.025\text{ m}$).
  2. Ground spacing between any two drones $\ge 0.84\text{ m}$.
  3. All drones within the arena geofence and on the floor ($|z| < 0.08\text{ m}$).
  4. GCS-to-drone clock synchronization confirmed (`synced`). Mismatch → `PREFLIGHT_REJECTED`.
* **TAKEOFF**: Staggered arming (0.6 s apart) with trapezoidal vertical velocity climbing ($0.30\text{ m/s}$). The `IdentityMonitor` verifies that the drone commanded to arm is the marker that physically rises; any mismatch triggers an immediate abort.
* **SETTLE**: Hovers at $z = 0.90\text{ m}$ until positions stabilize ($\le 0.5\text{ s}$).
* **PLAN**: Hungarian slot assignment computes optimal goal assignments; the Conflict-Based Search (CBS) ladder generates collision-free transit trajectories.
* **ACQUIRE**: Drones fly quintic trajectories to assigned formation slots with active collision-avoidance monitoring.
* **RECOVERY**: If tracking deviations exceed safety thresholds, the planner halts the swarm and computes a local collision-free replan.
* **WAVE**: Synchronized vertical travelling wave runs for `wave_seconds`. Drones oscillate sinusoidally with coordinated spatial phase steps. Circle formations can simultaneously rotate.
* **COMPLETE**: Wave finished. If chained tasks are requested (e.g. `--task both`), proceeds to `TRANSITION`.
* **TRANSITION**: Settles in current formation, then invokes the planner for the next formation geometry (e.g. circle → line).
* **LAND**: Synchronized smooth exponential descent profile down to touchdown height, followed by ground detection and disarm.
* **DONE**: Comprehensive mission report (`mission_v4_n*_report.json`) is written to disk.

---

### Hardened Failsafe Supervisor (v5)

The supervisor (`swarm_v4/controller/supervisor.py`, detailed in [docs/FAILSAFE_SUPERVISOR.md](docs/FAILSAFE_SUPERVISOR.md)) is completely independent from the mission executive and controller.

#### 1. Per-Drone Authority Isolation
In older architectures, a single blind or degraded drone blocked the controller for the *entire* swarm. Version 4.2 assigns an individual authority to every drone:

| Authority | Condition | Commanded By |
|:---|:---|:---|
| `CLOSED_LOOP` | Normal tracking, valid estimate, good link | Controller (cascaded PID + safety QP) |
| `FALLBACK` | Estimate degraded, blind, identity suspect, diverging | Supervisor fallback RC (level attitude, baro-based vertical descent) |
| `FALLBACK_CTRL` | Controller blocked continuously for $> 1.5\text{ s}$ | Supervisor fallback RC while controller runs in shadow mode |
| `NO_LINK` | RC uplink packet loss detected | Airframe onboard failsafe; supervisor streams safe probe packet |
| `OFF` | Touchdown confirmed or emergency cut | Disarmed (zero throttle) |

#### 2. Horizontal Keep-Out Columns (Anti-Downwash)
Drones that are blind, link-lost, descending in fallback, or falling get a vertical cylindrical keep-out column ($r = 0.55\text{ m}$). Neighboring drones in `CLOSED_LOOP` have their HOLD or LAND setpoints shifted **horizontally** away from these columns. Drones are **never stacked vertically**, completely preventing dangerous aerodynamic downwash interactions.

#### 3. Key Monitors & Escalation Thresholds

| Monitor | Trigger Condition | Supervisor Action |
|:---|:---|:---|
| **Perception Gap** | Gap $> 0.70\text{ s}$ / $> 1.20\text{ s}$ | Swarm `HOLD` + drone `FALLBACK` / Swarm `LAND` |
| **Estimate Jump** | Position jump $> 0.30\text{ m}$ in $< 0.30\text{ s}$ | Swarm `HOLD` + that drone `FALLBACK` |
| **Controller Blocked** | Leaky accumulator $\ge 0.50\text{ s}$ / $\ge 2.00\text{ s}$ | Swarm `HOLD` / Swarm `LAND` |
| **Controller Stalled** | Blocked continuously for $> 1.50\text{ s}$ | All drones to `FALLBACK_CTRL` (supervisor RC) |
| **Tilt Limit** | Tilt $> 25^\circ$ / $> 40^\circ$ / $> 60^\circ$ (for $0.3\text{ s}$) | Swarm `HOLD` / Swarm `LAND` / Disarm that drone |
| **Crashed on Ground** | Tilt $> 45^\circ$ while $z < 0.25\text{ m}$ for $0.3\text{ s}$ | Immediate disarm of that drone |
| **RC Link Loss** | Link unacknowledged $> 0.30\text{ s}$ / $> 1.00\text{ s}$ | Swarm `HOLD` (`NO_LINK`) / That drone `LAND` |
| **Touchdown Cross-Check**| Camera says on ground, but baro $> 0.25\text{ m}$ | Disarm vetoed until own baro confirms ground |
| **Identity Swap** | Two markers swap positions within $2\text{ s}$ | Remap table, soft landing for swarm |
| **Identity Suspect** | Marker jumps to neighbor while attitude $< 15^\circ$ | Flagged drone `FALLBACK` + soft landing |
| **Thrust Margin Deficit**| Vertical trim $> \text{baseline} + 0.30\text{ m/s}^2$ ($1\text{ s}$) | Controlled landing for sagging drone (battery sag) |
| **No-Progress Watchdog** | In `ACQUIRE`/`RECOVERY` for $> 45\text{ s}$ | Swarm `LAND` (prevents infinite livelocks) |
| **Airborne Timeout** | Flight duration $> 420\text{ s}$ | Swarm `LAND` (battery endurance guard) |

---

### Optimized Acquisition Planner & CBS

Initial transition from ground takeoff positions to formation slots uses a multi-tier planning ladder ([docs/V5_PLANNER_AND_CLOCK_SYNC.md](docs/V5_PLANNER_AND_CLOCK_SYNC.md)):

```
Input Check → [Tier 1: Direct] → [Tier 2: CBS Grid] → [Tier 3: CBS Deep] → [Tier 4: Prioritized] → [Tier 5: v4 A*]
```

1. **Direct**: All drones fly straight to their assigned slots simultaneously if no trajectory segments violate separation bounds (solves ~70% of random layouts instantly).
2. **CBS (Conflict-Based Search)**: 9 discrete space-time grid resolutions evaluated (0.35 s budget each) with safety margins. Drones delay or route around conflict cells.
3. **CBS Deep**: 2 finer resolutions with 1.0 s compute budget for congested arrangements.
4. **Prioritized Planning**: Evaluates up to 86 priority sequences, selecting the plan with minimum total start delay.
5. **v4 Adaptive A\***: Fallback planner used if discrete search exhaustively fails.

---

### Smooth Landing Dynamics

Landing is governed by an exponential height-decay sink profile:

$$v_z(h) = v_{touchdown} + (v_{sink} - v_{touchdown}) \cdot \left(1 - e^{-h / h_{slowdown}}\right)$$

* At cruise altitude ($h = 0.90\text{ m}$): descends at $0.25\text{ m/s}$.
* At intermediate height ($h = 0.30\text{ m}$): decays to $0.17\text{ m/s}$.
* Near ground ($h = 0.10\text{ m}$): settles to $0.12\text{ m/s}$.
* Touchdown ($h \le 0.06\text{ m}$): soft contact at $0.05\text{ m/s}$ ($v_{touchdown}$), avoiding rebound or landing bounce.

---

## Centralized Parameter Configuration (`drone_params.yaml`)

All primary drone, mission, formation, wave, controller, and failsafe parameters are centralized in a single configuration file:
**`src/swarm_v4/config/drone_params.yaml`**

* **No Rebuild Required**: Edits take effect immediately on the next simulation run.
* **Strict Validation**: Misspelled keys or physically inconsistent values (e.g. wave speed exceeding vehicle limits) raise clear startup exceptions.
* **Custom Config Override**:
  ```bash
  ./run_v4_mission.sh params_file:=/path/to/my_params.yaml
  # or via environment variable:
  export SWARM_PARAMS_FILE=/path/to/my_params.yaml
  ```

### Key Sections in `drone_params.yaml`

```yaml
flight:
  max_speed_mps: 0.55            # Maximum horizontal speed limit [m/s]
  max_accel_xy_mps2: 0.70        # Maximum horizontal acceleration [m/s^2]
  max_accel_z_mps2: 0.55         # Maximum vertical acceleration [m/s^2]
  max_tilt_deg: 12.0             # Maximum commanded attitude tilt [deg]
  hover_height_m: 0.90           # Formation cruise altitude [m]

formation:
  spacing_m: 0.68                # Drone-to-drone spacing in formation [m]
  slot_margin_m: 0.25            # Distance kept inside arena geofence [m]
  acquisition_speed_mps: 0.22    # Speed during formation acquisition [m/s]
  acquisition_schedule: parallel # parallel (all move) | sequential (one at a time)

wave:
  amplitude_m: 0.22              # Height of travelling wave crest above hover [m]
  period_s: 6.0                  # Oscillation cycle period [s]
  wavelengths_across_formation: 1 # Number of complete waves along formation
  ramp_s: 3.0                    # Smooth amplitude fade-in / fade-out duration [s]

rotation:
  period_s: 18.0                 # Circle revolution duration [s]
  angular_velocity_radps: null   # Optional explicit angular rate [rad/s]
  ramp_s: 5.0                    # Spin-up ramp time [s]

takeoff:
  climb_speed_mps: 0.30          # Vertical climb velocity [m/s]
  climb_accel_mps2: 0.40         # Vertical climb acceleration [m/s^2]
  stagger_s: 0.60                # Interval between staggered liftoffs [s]

landing:
  sink_mps: 0.25                 # Cruise sink rate [m/s]
  touchdown_sink_mps: 0.08       # Sink rate at ground contact [m/s]
  slowdown_height_m: 0.25        # Height where exponential slowdown begins [m]
  touchdown_height_m: 0.06       # Height threshold for touchdown detection [m]
  touchdown_speed_mps: 0.05      # Speed threshold for disarm [m/s]

pid:
  pos_kp: [2.0, 2.0, 1.1]        # Position loop P gains [x, y, z]
  vel_kp: [1.25, 1.25, 1.9]      # Velocity loop P gains [x, y, z]
  vel_ki: [0.15, 0.15, 0.45]     # Velocity loop I gains [x, y, z]
  vel_kd: [0.2, 0.2, 0.4]        # Velocity damping D gains [x, y, z]
  outer_hz: 25.0                 # Position loop rate [Hz]

failsafe:
  link_loss_hold_s: 0.30         # RC loss before swarm HOLD [s]
  link_loss_land_s: 1.00         # RC loss before drone LAND [s]
  keepout_base_m: 0.55           # Keep-out cylinder radius around uncommanded drone [m]
  block_hold_s: 0.50             # Leaky bucket controller block threshold for HOLD [s]
  block_land_s: 2.00             # Leaky bucket controller block threshold for LAND [s]
  thrust_margin_mps2: 0.30       # Excess trim threshold indicating battery sag [m/s^2]
  acquire_timeout_s: 45.0        # Max time allowed in ACQUIRE before abort [s]
```

---

## Project File Structure

```
InterIIT_Swarm_v4/
│
├── run_v4_mission.sh              # 🚀 Main launcher: build + start all ROS 2 nodes
├── run_scenario.sh                # 🧪 Run pre-defined fault/disturbance scenarios
├── watch_phase_offset_90deg.sh    # 👁️ Visual demo: watch a drone go 90° out of phase
├── rosgraph.png                   # 📊 Full ROS 2 computation graph diagram
│
├── scenarios/                     # 📋 34 pre-built fault scenario definitions (JSON)
│   ├── README.md                  #    Scenario documentation and fault injection guide
│   ├── 00_nominal.json            #    Baseline nominal mission (no faults)
│   ├── link_rc_blackout_*.json    #    RC communication dropout tests
│   ├── vision_*.json              #    Camera, occlusion, and perception fault tests
│   ├── phase_lag_*.json           #    Dynamics, thrust loss, and tilt kick disturbances
│   ├── wind_*.json                #    Steady wind and turbulent gust tests
│   ├── sensor_*.json              #    Sensor bias and jump tests
│   └── combo_*.json               #    Multi-fault cascading stress tests
│
├── tools/                         # 🛠️ Verification and benchmarking tools
│   ├── scenario.py                #    Scenario validator and CLI command generator
│   ├── failsafe_matrix.py         #    Pure-Python runner for all 34 scenarios (no ROS needed)
│   └── planner_benchmark.py       #    Acquisition planner benchmark suite
│
├── src/swarm_v4/                  # 📦 The ROS 2 package
│   ├── launch/
│   │   └── v4_mission.launch.py   #    ROS 2 launch file (node composition & parameters)
│   ├── config/
│   │   ├── drone_params.yaml      #    Centralized drone and mission configuration
│   │   └── controller.yaml        #    Controller parameter defaults
│   ├── rviz/
│   │   └── v4_mission.rviz        #    RViz2 3D layout configuration
│   ├── models/
│   │   └── pluto_1_2/             #    Pluto drone meshes and URDF descriptions
│   └── swarm_v4/                  # 🐍 Python algorithm libraries & node wrappers
│       ├── params.py              #    Parameter loader and validator for drone_params.yaml
│       ├── run_options.py         #    CLI and launch argument parsing
│       ├── sim_pacing.py          #    Vision-paced simulation clock manager
│       ├── swarm_size.py          #    Swarm scale validation (1–10 drones)
│       │
│       ├── nodes/                 #    ROS 2 node wrappers (plumbing, timers, topics)
│       │   ├── v4_plant_node.py   #       6-DoF physics simulation & clock master
│       │   ├── clock_sync_node.py #       GCS ↔ drone clock synchronization node
│       │   ├── v4_rgbd_camera_node.py     Overhead RGB-D camera ray-casting node
│       │   ├── v4_perception_node.py      ArUco detection and 3D positioning node
│       │   ├── estimator_node.py  #       EKF state estimation node (v4 mode)
│       │   ├── v4_executive_node.py       Mission sequencer & identity monitor node
│       │   ├── v4_supervisor_node.py      Hardened safety supervisor node (v5)
│       │   ├── logger_node.py     #       Telemetry CSV & summary logging node
│       │   ├── metrics_node.py    #       Real-time RMSE & separation metrics node
│       │   ├── pluto_viewer.py    #       PyBullet 3D visualizer process
│       │   ├── gazebo_viewer.py   #       Gazebo Harmonic 3D visualizer
│       │   ├── gazebo_window.py   #       Gazebo window manager & pose streamer
│       │   ├── gazebo_render_backend.py   Gazebo GPU/CPU backend detector
│       │   ├── v4_path_viz_node.py#       RViz path visualization publisher
│       │   └── v4_common.py       #       Topic definitions and JSON message helpers
│       │
│       ├── controller/            #    🎮 Cascaded PID & Safety Gate (zero ROS dependency)
│       │   ├── core.py            #       SwarmController: heading alignment, PID, QP gate
│       │   ├── supervisor.py      #       FaultSupervisor: v5 authority, keepout, fallback
│       │   ├── ros_node.py        #       ROS 2 node wrapper for controller
│       │   └── timing.py          #       Execution timing monitors
│       │
│       ├── planner/               #    📐 Formation & Wave Planning (zero ROS dependency)
│       │   ├── acquisition_planner.py     Tiered acquisition planning ladder
│       │   ├── conflict_based_search.py   CBS+ discrete space-time grid search
│       │   ├── mission.py         #       SwarmPlanner: slot assignment & wave coordination
│       │   ├── geometry.py        #       Circle and line formation geometries
│       │   ├── paths.py           #       3D A* transit planning & quintic trajectories
│       │   ├── phase_sync.py      #       Travelling wave spatial phase calculations
│       │   ├── acquisition_safety.py      Transition safety and separation checks
│       │   └── models.py          #       PlannerConfig and DroneState data structures
│       │
│       ├── state_layer/           #    🔍 Perception & Estimation (zero ROS dependency)
│       │   ├── clock_sync.py      #       NTP probe/reply offset and latency estimator
│       │   ├── filter_core.py     #       Extended Kalman Filter (EKF)
│       │   ├── fusion.py          #       Multi-drone sensor fusion manager
│       │   ├── rgbd_perception.py #       ArUco extraction & depth back-projection
│       │   ├── calibration.py     #       Camera intrinsics & extrinsics calibration
│       │   ├── marker_height.py   #       Marker visual size height estimator
│       │   └── msp.py             #       MultiWii Serial Protocol (MSP) packet parser
│       │
│       └── simulation/            #    🔬 Physics & Sensor Models (zero ROS dependency)
│           ├── rigid_body.py      #       6-DoF quadrotor rigid body equations of motion
│           ├── rgbd_camera.py     #       Ray-casting optical & depth sensor simulator
│           ├── plant.py           #       Multi-drone plant simulation interface
│           ├── integrated_flight.py       End-to-end flight testbench
│           └── recovery_stress.py #       Disturbance injection and recovery stress tester
│
├── tests/                         # ✅ 512 automated offline tests
│   ├── controller/                #    PID gains, heading alignment, safety QP tests
│   ├── supervisor/                #    v5 supervisor, smooth landing, failsafe tests
│   ├── planner/                   #    CBS acquisition ladder, wave sync, geometry tests
│   ├── estimator/                 #    EKF fusion, clock sync, MSP protocol tests
│   ├── perception/                #    ArUco detection and depth registration tests
│   ├── simulation/                #    Rigid body physics and link delay tests
│   ├── scenarios/                 #    JSON schema and scenario definition tests
│   ├── viz/                       #    PyBullet and Gazebo viewer tests
│   ├── test_params.py             #    drone_params.yaml validation tests
│   ├── test_sim_pacing.py         #    Vision clock pacer tests
│   ├── test_swarm_size_and_options.py Swarm scaling (1–10 drones) tests
│   └── test_cli.py                #    CLI argument validation tests
│
├── docs/                          # 📖 Deep-dive technical documentation
│   ├── ARCHITECTURE.md            #    Detailed node topics, QoS, and contracts
│   ├── FAILSAFE_SUPERVISOR.md     #    v5 safety supervisor architecture & fault matrix
│   ├── V5_PLANNER_AND_CLOCK_SYNC.md   CBS planner ladder & clock sync architecture
│   ├── V4_INTEGRATION.md          #    Pure-Python to ROS node integration guide
│   └── controller/                #    Controller tuning and hardware handoff notes
│
├── pytest.ini                     # Pytest configuration
├── requirements.txt               # Base runtime dependencies
├── requirements-dev.txt           # Testing and development dependencies
└── requirements-vision.txt        # Computer vision dependencies
```

---

## Running Simulations — Complete Guide

All commands are executed from the repository root:
```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4
```

### Method 1: Custom Missions (`run_v4_mission.sh`)

The primary mission launcher. It automatically builds the workspace (`colcon build --symlink-install`), cleans up any orphaned simulation processes or shared memory, and launches all ROS 2 nodes.

#### Two Supported Invocation Styles (CLI Flags vs `key:=value`)

`run_v4_mission.sh` accepts **both** standard CLI flags and direct ROS 2 launch arguments (`key:=value`), and you can freely combine them:

1. **Launch Argument Style (`key:=value`)**:
   ```bash
   ./run_v4_mission.sh viewer:=gazebo task:=line render_workers:=10 drones:=6
   ```
2. **CLI Flag Style (Ergonomic Shorthands)**:
   ```bash
   ./run_v4_mission.sh -n 6 --task line --gazebo --speed 0.5x
   ```
3. **Clean Hybrid Style (Recommended Best Practice)**:
   ```bash
   ./run_v4_mission.sh --gazebo --task line render_workers:=10
   # or with custom drone count:
   ./run_v4_mission.sh -n 6 --gazebo --task line render_workers:=10
   ```

#### Why Both Work & Why the Clean Hybrid Style is Recommended

* **Why Both Work**: Any argument containing `:=` (such as `viewer:=gazebo`, `task:=line`, `render_workers:=10`) is captured by `run_v4_mission.sh` into an internal array and appended to the final `ros2 launch` command. In ROS 2, launch arguments passed at the end override any earlier defaults.
* **Why the Clean Hybrid Style (`--gazebo --task line render_workers:=10`) is Recommended**:
  1. **Accurate Log Directory Naming**: `run_v4_mission.sh` generates run folders as `sim_logs/v4_<timestamp>_${DRONES}drones_${TASK}_seed${SEED}` using its internal bash variables. When using `--task line`, `$TASK` is set to `line`, producing `..._line_...`. If you only pass `task:=line`, `$TASK` defaults to `circle` in bash, meaning the log folder will say `..._circle_...` on disk even though line formation was executed.
  2. **Accurate Console Startup Banner**: CLI flags update the startup banner printed at launch (`viewer=gazebo task=line`), avoiding mismatched banner text.
  3. **Early Fail-Fast Validation**: CLI flags (like `--gazebo` and `-n 6`) validate parameters (e.g. verifying `gz` is installed and drone count is 1..10) **before** running the colcon build.
  4. **Unmatched Parameter Flexibility**: ROS 2 launch parameters that do not have dedicated CLI flag shorthands (such as `render_workers:=10`, `params_file:=...`, `hide_camera:=true`, `link_loss_prob:=0.1`, `wind_x:=0.5`, `drone_clock_offset_s:=...`) are **always** passed as `key:=value`.

#### Flag vs Launch Parameter Comparison

| Purpose | CLI Flag Shorthand | ROS 2 Launch Parameter (`key:=value`) | Notes |
|:---|:---|:---|:---|
| **Viewer Engine** | `--gazebo` or `--viewer gazebo` | `viewer:=gazebo` (or `pybullet`, `none`, `gazebo-direct`) | Visualizer window |
| **Formation Task** | `--task line` (or `circle`, `both`) | `task:=line` (or `circle`, `both`) | Formation profile |
| **Drone Count** | `-n 6` or `--drones 6` | `drones:=6` | 1 to 10 drones |
| **Wave Duration** | `--wave 12` | `wave_seconds:=12` | Duration in seconds |
| **Random Seed** | `--seed 5` | `seed:=5` | Layout & noise seed |
| **Sim Speed** | `--speed 0.5x` | `speed:=0.5x` (or `real_time_factor:=0.5`) | 0.05x to 2x |
| **GUI Window** | `--no-gui` / `--gui` | `gui:=false` / `gui:=true` | 3D window on/off |
| **Path Trails** | `--no-paths` / `--paths` | `show_paths:=false` / `show_paths:=true` | Draw trails |
| **Trail Length** | `--trail 200` | `trail_len:=200` | Points per trail |
| **RViz View** | `--rviz` | `rviz:=true` | Open RViz |
| **Camera View** | `--image-view` | `image_view:=true` | Open rqt_image_view |
| **Inline Faults**| `--faults '[...]'` | `faults_json:='[...]'` | Inline fault injection |
| **Render Workers**| *(no flag shorthand)* | `render_workers:=10` (default: 4) | Parallel raycasters |
| **Params YAML** | *(no flag shorthand)* | `params_file:=/path/to/params.yaml` | Drone flight params |

#### Verified Working Examples

```bash
# 1. Default: 4 drones, circle formation, 10s wave, PyBullet 3D window, real-time
./run_v4_mission.sh

# 2. Gazebo Harmonic with line formation and 10 camera render workers (key:=value style)
./run_v4_mission.sh viewer:=gazebo task:=line render_workers:=10

# 3. Same Gazebo line mission using recommended clean hybrid style (flags + launch args)
./run_v4_mission.sh --gazebo --task line render_workers:=10

# 4. Solo flight test (1 drone)
./run_v4_mission.sh --drones 1

# 5. 10 drones, circle formation transitioning into line formation
./run_v4_mission.sh -n 10 --task both --wave 12 --speed 0.5x

# 6. 6 drones with RViz path visualization
./run_v4_mission.sh -n 6 --task circle --rviz

# 7. Headless execution (no GUI window, fastest execution)
./run_v4_mission.sh --no-gui --no-paths -n 4 --wave 8

# 8. Using custom flight parameters YAML
./run_v4_mission.sh params_file:=/path/to/my_drone_params.yaml

# 9. Anti-leak test: camera disabled, mission MUST refuse to arm (PREFLIGHT_REJECTED)
./run_v4_mission.sh -n 4 hide_camera:=true

# 10. Test simulated drone clock offsets
./run_v4_mission.sh drone_clock_offset_s:="0.5,-0.3,1.0,0.0"

# 11. Display CLI help and flag options
./run_v4_mission.sh --help
```

#### How to Run Properly and Cleanly

1. **Always Run from the Repository Root**:
   ```bash
   cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4
   ```
2. **Accelerating Optical Rendering (`render_workers:=8` or `10`)**:
   The simulated RGB-D camera performs multi-threaded raycasting. The default is `render_workers:=4`. On modern multi-core CPUs (8+ cores), passing `render_workers:=8` or `render_workers:=10` reduces raycasting latency from ~60 ms down to ~20 ms, preventing vision pacing bottlenecks and maintaining steady real-time execution.
3. **Clean Shutdown (Ctrl+C)**:
   In visual mode, the 3D window (PyBullet or Gazebo) deliberately remains open after touchdown so you can inspect landing accuracy and flight paths. To cleanly close the simulation:
   * Press **`Ctrl+C`** in the terminal where it is running.
   * `run_v4_mission.sh` catches the interrupt trap (`EXIT INT TERM`) and cleanly terminates all background processes (`v4_plant_node`, perception, controller, supervisor, render workers, and Gazebo).
4. **Handling Conflicts & Stale Runs (`--force`)**:
   ROS 2 uses shared topic namespaces and FastDDS shared memory (`/dev/shm`). If a previous simulation was killed abruptly or is still running in another terminal, `run_v4_mission.sh` detects the active PID and prevents collisions. Run with `--force` to cleanly terminate any lingering processes and purge `/dev/shm`:
   ```bash
   ./run_v4_mission.sh --force --gazebo --task line render_workers:=10
   ```
5. **Automated Batch Runs with Auto-Stop**:
   `run_v4_mission.sh` is designed for interactive runs. For automated execution (CI, regression tests, benchmarks) where the process should exit automatically as soon as the mission report is saved, use `run_scenario.sh` with `AUTO_STOP=1`:
   ```bash
   AUTO_STOP=1 ./run_scenario.sh 00_nominal
   # or headless:
   GUI=false ./run_scenario.sh 00_nominal
   ```

---

### Method 2: Fault Scenarios (`run_scenario.sh`)

Run pre-packaged fault scenarios from `scenarios/*.json`:

```bash
# 1. List all 34 available scenarios
./run_scenario.sh list

# 2. Validate all scenario JSON files
python3 tools/scenario.py validate all

# 3. Run a scenario interactively with 3D window (auto-stops upon landing)
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_short_one

# 4. Run a scenario in Gazebo Harmonic
VIEWER=gazebo AUTO_STOP=1 ./run_scenario.sh 00_nominal

# 5. Run headless (fastest, auto-stops)
GUI=false ./run_scenario.sh link_rc_blackout_long_one

# 6. Dry run (preview the exact ROS 2 command generated)
./run_scenario.sh --dry-run wind_gusty

# 7. Run the entire regression suite headless (takes ~25 minutes)
./run_scenario.sh all-headless
```

---

### Method 3: Visual Demos & Diagnostics

```bash
# Watch drone D3 intentionally run 90° out of phase in the wave
./watch_phase_offset_90deg.sh

# Run the same demo at half speed for detailed visual tracking
RTF=0.5 ./watch_phase_offset_90deg.sh
```

---

### Watching in Gazebo Harmonic

Every mission and scenario can be rendered in Gazebo Harmonic instead of PyBullet.
Gazebo operates purely as a **visualizer**: all physics equations of motion, link delays, sensor noise, and fault injection are executed by `v4_plant_node`.

* **Prerequisite Setup**:
  ```bash
  sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10
  ```
* **Running with Gazebo**:
  ```bash
  # Option A: using the CLI flag shorthand
  ./run_v4_mission.sh --gazebo
  ./run_v4_mission.sh --gazebo -n 6 --task line

  # Option B: using direct launch arguments (e.g. 10 render workers)
  ./run_v4_mission.sh viewer:=gazebo task:=line render_workers:=10

  # Option C: recommended clean hybrid (flags + launch args)
  ./run_v4_mission.sh --gazebo --task line render_workers:=10

  # In scenario runs:
  VIEWER=gazebo AUTO_STOP=1 ./run_scenario.sh 00_nominal
  # or
  ./run_scenario.sh 00_nominal viewer:=gazebo
  ```

| Gazebo Feature | Visual Representation |
|:---|:---|
| **Actual Flight Trail** | Bright colored continuous trail per drone |
| **Desired Path Setpoint**| Dark line trail leading to a solid sphere setpoint |
| **Arena Perimeter** | White bounding outline ($\pm 3.0\text{ m}$) |
| **Geofence Boundary** | Yellow inner flight limit outline |
| **World Coordinate Axes**| Red ($+X$), Green ($+Y$), Blue ($+Z$) axes at ground center |
| **Overhead Camera** | Dark sensor fixture mounted at $z = 5.01\text{ m}$ |

* **Hardware Acceleration**: Automatically selects GPU rendering (Direct3D 12 on WSL2 / native Vulkan) and seamlessly falls back to CPU software rendering if GPU drivers are unavailable (`src/swarm_v4/swarm_v4/nodes/gazebo_render_backend.py`).
* **Headless Gazebo**: Pass `viewer:=gazebo-direct` to run the Gazebo server without rendering a GUI window (used in automated testing).

---

### Offline Tools (Pure Python)

#### 1. Failsafe Verification Matrix (`tools/failsafe_matrix.py`)
Run every scenario through the pure-Python mission simulator with zero ROS dependencies:

```bash
# List all testable scenarios
python3 tools/failsafe_matrix.py list

# Run a specific scenario offline
python3 tools/failsafe_matrix.py run link_rc_blackout_short_one

# Run the complete fault matrix (all 34 scenarios + battery sag tests)
python3 tools/failsafe_matrix.py run all
```

#### 2. Acquisition Planner Benchmark (`tools/planner_benchmark.py`)
Benchmark acquisition algorithms across arbitrary swarm sizes and formation configurations:

```bash
# Compare planners on standard mission layouts (n=4..10)
python3 tools/planner_benchmark.py --config mission

# Benchmark on dense 3x3 m arenas
python3 tools/planner_benchmark.py --config compact --seeds 20

# Run specific drone counts and formation transitions
python3 tools/planner_benchmark.py --drones 4 6 8 --tasks circle line
```

---

## All Available Fault Scenarios

### Baseline
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `00_nominal` | Nominal mission, no disturbances | `COMPLETED` |

### Communication (RC Link) Faults
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `link_rc_blackout_short_one` | D2 drops RC for 0.4 s (below 0.6 s failsafe) | `COMPLETED` (absorbed seamlessly) |
| `link_rc_blackout_long_one` | D2 drops RC for 3.0 s (exceeds failsafe) | `FAULT_LANDING_COMPLETED` (soft landing) |
| `link_rc_blackout_all` | Swarm-wide RC loss for 2.0 s (GCS drop) | `FAULT_LANDING_COMPLETED` |
| `link_lossy_10pct` | 10% packet drop rate for entire flight | `COMPLETED` (minor tracking degradation) |
| `link_high_latency` | 120 ms latency + 40 ms jitter on RC commands | `COMPLETED` |

### Vision & Perception Faults
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `vision_occlusion_short_one` | D2 marker occluded for 0.5 s | `COMPLETED` (EKF coasts smoothly) |
| `vision_occlusion_long_one` | D2 marker occluded for 3.0 s | `FAULT_LANDING_COMPLETED` |
| `vision_camera_blackout_short`| Camera blacked out for 1.0 s | Swarm `HOLD` → recovers or `FAULT_LANDING` |
| `vision_camera_blackout_long` | Camera blacked out for 4.0 s | `FAULT_LANDING_COMPLETED` |
| `vision_depth_bias_step` | Depth sensor reading biased by +5 cm for 5 s | `COMPLETED` (slight height offset) |
| `vision_outlier_packet_one` | Single packet position jump (+0.3 m) on D2 | `COMPLETED` (EKF gate rejects outlier) |
| `vision_identity_swap_midflight`| D1 and D2 markers swapped mid-flight | `FAULT_LANDING_COMPLETED` (soft remapped land) |
| `vision_identity_swap_at_takeoff`| D1 and D2 markers swapped before arming | `PREFLIGHT_REJECTED` (IdentityMonitor catch) |
| `preflight_hide_camera` | Camera disabled entirely at startup | `PREFLIGHT_REJECTED` (anti-leak check) |

### Dynamics & Disturbance Faults
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `phase_lag_motor_mild` | D3 motor 0 loses 15% thrust | `COMPLETED` (phase sync trims lag) |
| `phase_lag_motor_severe` | D3 motor 0 loses 50% thrust | `FAULT_LANDING_COMPLETED` |
| `phase_lag_tilt_kick_small` | D3 subjected to 0.15 rad (~9°) tilt disturbance | `COMPLETED` |
| `phase_lag_tilt_kick_large` | D3 subjected to 0.50 rad (~29°) tilt disturbance | Swarm `HOLD` → `COMPLETED` |
| `phase_lag_tilt_kick_extreme`| D3 subjected to 1.10 rad (~63°) tilt disturbance | `FAULT_LANDING_COMPLETED` (single disarm) |
| `phase_lag_command_dropout` | D3 RC link dropped for 0.4 s | `COMPLETED` |
| `wind_steady` | Steady 0.8 m/s wind from wave onset | `COMPLETED` (integral action compensates) |
| `wind_gusty` | Steady 0.8 m/s wind + turbulent gusts ($\sigma = 0.4$) | `COMPLETED` |
| `wind_from_start` | 0.5 m/s wind + gusts active from $t=0$ | `COMPLETED` |
| `plant_mass_heavier` | Drone mass 20% higher than model | `COMPLETED` |
| `plant_hover_rc_bias` | Hover throttle biased by +25 RC units | `COMPLETED` |
| `plant_slow_motors` | Motor response time constant 1.6× slower | `COMPLETED` |

### Multi-Fault Combos & Advanced Layouts
| Scenario | Description | Expected Outcome |
|:---|:---|:---|
| `combo_vision_then_link` | D2 occluded for 1 s, followed by 1 s RC loss | `FAULT_LANDING_COMPLETED` |
| `combo_wind_and_motor` | Turbulent wind gusts + D4 motor degradation | `FAULT_LANDING_COMPLETED` |
| `combo_cascade` | Outlier → occlusion → tilt kick → blackout → baro jump | Full supervisor ladder stress test |
| `six_drones_line_rc_blackout`| 6 drones, line formation, D5 RC lost for 2 s | `FAULT_LANDING_COMPLETED` |
| `sensor_baro_jump_one` | D2 barometer reading jumps +0.15 m permanently | `COMPLETED` (camera dominates EKF) |
| `phase_offset_90deg_one_drone`| D3 phase offset forced 90° ahead | `COMPLETED` |
| `phase_offset_90deg_watch` | Same with 45 s wave for visual inspection | `COMPLETED` |

---

## Understanding Simulation Output

Every run writes detailed flight records to a timestamped folder in `sim_logs/`:

```
sim_logs/scenario_<name>_<YYYYMMDD_HHMMSS>/
├── mission_v4_n4_report.json    # Machine-readable report with all events and verdicts
├── summary.txt                  # Formatted plain-text metrics summary
├── timeseries.csv               # 50 Hz telemetry (poses, setpoints, errors, tilts, clearances)
└── console.log                  # Full terminal stdout/stderr stream
```

### Inspecting the Mission Report (`mission_v4_n4_report.json`)

```bash
# Print a structured breakdown of the most recent mission report
cat sim_logs/scenario_00_nominal_*/mission_v4_n4_report.json | python3 -c "
import json, sys
r = json.load(sys.stdin)
print('Outcome          :', r.get('outcome'))
print('Duration         :', f\"{r.get('mission_seconds', 0):.2f}s\")
print('Stop reason      :', r.get('stop_reason'))
print('Faults logged    :', len(r.get('faults_logged', [])))
print('Emergency ticks  :', r.get('controller_emergency_ticks', 0))
print('\nPhase Timings:')
for phase, dur in r.get('phase_seconds', {}).items():
    print(f'  {phase:16s}: {dur:.2f}s')
print('\nEvents:')
for t, msg in r.get('events', [])[:10]:
    print(f'  t={t:6.2f}s  {msg}')
"
```

### Reading Metrics in `summary.txt`

* **Tracking error**: RMS and maximum deviation from reference trajectories ($< 0.15\text{ m}$ is nominal).
* **Closest approach**: Minimum distance recorded between any drone pair ($< 0.42\text{ m}$ is a separation advisory).
* **Max tilt**: Maximum body attitude angle recorded ($> 25^\circ$ triggers advisory HOLD, $> 60^\circ$ triggers safety disarm).
* **Safety HOLD count**: Number of times the supervisor paused mission progress to resolve faults.

---

## Creating Your Own Scenarios

1. Create a new scenario file in `scenarios/`:
   ```bash
   cp scenarios/00_nominal.json scenarios/my_custom_test.json
   ```

2. Edit the scenario parameters:
   ```json
   {
     "name": "my_custom_test",
     "category": "custom",
     "description": "D2 motor degradation + wind gusts during wave",
     "expected": "D2 lags behind wave, supervisor holds or initiates safe landing",
     "how_to_run": ["./run_scenario.sh my_custom_test"],
     "drones": 4,
     "task": "circle",
     "wave_seconds": 25,
     "seed": 3,
     "faults": [
       {"kind": "motor_degrade", "drone": "D2", "motor": 1, "scale": 0.70, "t0": 28.0},
       {"kind": "wind", "wind": [0.5, 0.3, 0.0], "gust_sd": 0.2, "t0": 25.0}
     ],
     "launch_args": {}
   }
   ```

3. Validate and run:
   ```bash
   python3 tools/scenario.py validate my_custom_test
   AUTO_STOP=1 ./run_scenario.sh my_custom_test
   ```

### Available Fault Kinds

| Kind | Required Fields | Effect |
|:---|:---|:---|
| `rc_blackout` | `drone` (or `"all"`), `t0`, `t1` | Drops incoming RC commands during $[t0, t1]$ |
| `motor_degrade` | `drone`, `motor` (0–3), `scale`, `t0` | Reduces specified motor maximum thrust |
| `wind` | `wind` $[x,y,z]$, `gust_sd`, `t0` | Injects steady airflow and turbulent gusts |
| `tilt_kick` | `drone`, `angle_rad`, `t0` | Instantaneous attitude disturbance kick |
| `baro_jump` | `drone`, `offset` (m), `t0` | Shifts barometer altitude reading permanently |
| `camera_blackout` | `t0`, `t1` | Disables image generation on camera node |
| `marker_occlusion`| `drone`, `t0`, `t1` | Hides optical marker for specified drone |
| `depth_bias` | `bias_m`, `t0`, `t1` | Adds constant bias to depth map pixels |
| `identity_swap` | `a`, `b`, `t0` | Swaps marker IDs between two drones |
| `outlier_packet` | `drone`, `offset_m` $[x,y,z]$, `t0`, `t1`| Injects erroneous positioning measurements |

---

## Running Tests

The workspace features a test suite of **512 offline tests** that validate algorithms, state estimators, planners, controllers, and viewers without requiring a live ROS 2 daemon:

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4

# 1. Run all fast tests (~60 seconds)
python3 -m pytest -q -m "not slow"

# 2. Run specific subsystem test suites
python3 -m pytest tests/test_params.py -v               # Parameter loader & schema tests
python3 -m pytest tests/controller/ -v                  # Controller, PID, and heading alignment tests
python3 -m pytest tests/supervisor/ -v                  # Hardened v5 supervisor and smooth landing tests
python3 -m pytest tests/planner/ -v                     # Formation planner and CBS acquisition tests
python3 -m pytest tests/estimator/ -v                   # EKF state estimation and clock sync tests
python3 -m pytest tests/perception/ -v                  # ArUco perception and depth tests
python3 -m pytest tests/simulation/ -v                  # 6-DoF physics and sensor model tests
python3 -m pytest tests/viz/ -v                         # PyBullet and Gazebo viewer tests
python3 -m pytest tests/scenarios/ -v                   # Scenario JSON validation tests
python3 -m pytest tests/test_sim_pacing.py -v           # Simulation pacing clock tests

# 3. Run full end-to-end mission tests (slow, several minutes)
python3 -m pytest -m slow tests/mission/ -v
```

---

## Configuration Reference

### CLI Flags

| Flag | Values | Default | Description |
|:---|:---|:---|:---|
| `-n`, `--drones` | `1` – `10` | `4` | Number of quadrotors |
| `--task` | `circle`, `line`, `both` | `circle` | Formation geometry (`both` = circle followed by line) |
| `--wave` | Float (seconds) | `10.0` | Duration of synchronized travelling wave |
| `--seed` | Integer | `3` | Random seed for ground takeoff layout |
| `--speed` | `0.05x` – `2x` | `1x` | Simulation real-time factor (upper bound) |
| `--viewer` | `pybullet`, `gazebo`, `none` | `pybullet` | 3D rendering backend |
| `--gazebo` | — | Off | Shorthand for `--viewer gazebo` |
| `--gui` / `--no-gui` | — | `--gui` | Enable or disable 3D visualizer window |
| `--paths` / `--no-paths`| — | `--paths` | Enable or disable trajectory trails |
| `--trail` | Integer | `150` | Maximum points retained per path trail |
| `--rviz` | — | Off | Launch RViz2 path visualizer |
| `--image-view` | — | Off | Launch rqt_image_view on camera overlay topic |
| `--faults` | JSON string | `""` | Inline fault injection definition |
| `--force` | — | Off | Terminate any lingering simulation instances before starting |
| `-h`, `--help` | — | — | Print CLI usage guide |

### Launch Parameters (`key:=value`)

Append any of these to `run_v4_mission.sh` or `run_scenario.sh`:

| Parameter | Default | Description |
|:---|:---|:---|
| `params_file` | `""` | Path to custom YAML configuration (defaults to `drone_params.yaml`) |
| `drone_clock_offset_s` | `0.0` | Simulated drone clock offset(s) (e.g. `"0.5,-0.3,1.0,0.0"`) |
| `link_delay_s` | `0.03` | RC command transmission latency (seconds) |
| `link_jitter_s` | `0.01` | RC link latency jitter (seconds) |
| `link_loss_prob` | `0.0` | Packet drop probability on RC link ($0.0 - 1.0$) |
| `wind_x`, `wind_y` | `0.0` | Constant horizontal wind components (m/s) |
| `gust_sd_mps` | `0.0` | Standard deviation of turbulent gusts (m/s) |
| `mass_scale` | `1.0` | Airframe mass scale factor ($1.2 = +20\%$) |
| `hover_rc_bias` | `0.0` | Hover throttle bias in RC units |
| `motor_tau_scale` | `1.0` | Motor time constant multiplier |
| `camera_hz` | `20.0` | RGB-D camera frame capture rate |
| `camera_height_m` | `5.01` | Overhead camera optical mounting height |
| `hfov_deg` | `100.0` | Horizontal field of view |
| `render_workers` | `4` | Number of parallel raycaster renderer worker processes (e.g. `8` or `10` for multi-core CPUs) |
| `vision_pacing` | `true` | Paces simulation clock with vision pipeline latency |
| `vision_max_lag_s`| `0.04` | Max allowable simulated lag budget for vision processing |
| `hide_camera` | `false` | Anti-leak check: disables camera to confirm arm rejection |
| `max_seconds` | `180.0` | Mission timeout threshold |
| `compute_deadline_s`| `0.035`| Controller compute time limit per tick |
| `tick_on_estimate`| `true` | Synchronize controller tick directly with estimator arrivals |

### Environment Variables

| Variable | Values | Effect |
|:---|:---|:---|
| `SWARM_PARAMS_FILE` | Path | Global override path for `drone_params.yaml` |
| `AUTO_STOP` | `0` / `1` | Automatically exit process when mission report is saved |
| `GUI` | `true` / `false` | Enable/disable visualizer window in `run_scenario.sh` |
| `VIEWER` | `pybullet` / `gazebo` | Select visualizer engine for `run_scenario.sh` |
| `LOG_DIR` | Path | Override default simulation log directory |
| `MAX_WAIT_S` | Seconds | Auto-stop timeout waiting for report (default: `400`) |
| `FORCE` | `0` / `1` | Same as `--force` flag |

---

## Timing, Pacing & Clock Model

Accurate simulated timing is essential for reproducible swarm validation:

* **Plant is the Clock Master**: `v4_plant_node` publishes `/clock`. Simulated time advances **only** when 6-DoF numerical integration steps finish. Host operating system stalls (e.g. WSL2 GC pauses) pause simulation time cleanly rather than creating phantom sensor dropouts.
  * The plant runs with `use_sim_time:=false`.
  * **All other nodes** run with `use_sim_time:=true`.
* **Vision Pacing**: With `vision_pacing:=true` (default), the physics simulation clock automatically holds if the optical raycaster or ArUco detector lags behind real-time. This guarantees simulated camera latency never exceeds realistic bounds. `--speed` functions as an **upper bound**.
* **Fixed Command Lead ($t + 0.03\text{ s}$)**: The estimator predicts states to $t+0.03\text{ s}$, the planner computes trajectory setpoints for $t+0.03\text{ s}$, and the controller outputs RC commands for $t+0.03\text{ s}$ to eliminate phase lag from link latency.
* **GCS ↔ Drone Clock Sync**: NTP-style ping-pong probes bound clock skew; offsets smaller than the round-trip uncertainty are ignored to prevent noise amplification.
* **Node Rates**:
  * Physics Integration: **100 Hz**
  * Barometer & Telemetry: **20 Hz**
  * RGB-D Camera: **20 Hz**
  * EKF State Fusion: **50 Hz**
  * Mission Executive & Supervisor: **50 Hz**
  * Controller Inner Loop: **50 Hz**
  * Controller Position Loop: **25 Hz**

---

## Troubleshooting & FAQs

### Q1: Why doesn't the simulation close after the drones land?
**Answer**: By default (`gui:=true`), the visualizer window (PyBullet or Gazebo) deliberately stays open after touchdown so you can inspect landing accuracy and flight trails. Press **`Ctrl+C`** in the terminal to trigger the clean shutdown trap and terminate all processes.
For automated batch or CI runs that exit automatically once the mission report is saved on disk, run via `run_scenario.sh` with `AUTO_STOP=1`:
```bash
AUTO_STOP=1 ./run_scenario.sh 00_nominal
```

### Q2: Why does launching say another simulation is already running?
**Answer**: All simulations share global ROS 2 topics. To prevent cross-talk, the script refuses to start if nodes from a previous session are still active. Pass `--force` to terminate old nodes:
```bash
./run_v4_mission.sh --force
```

### Q3: Why does simulation run slower than requested (e.g. 0.7x when 1x requested)?
**Answer**: This is caused by **vision pacing** (`vision_pacing:=true`). Optical rendering in pure Python takes ~60–100 ms of CPU wall time per frame. The simulation clock deliberately slows down to ensure simulated sensor latency remains physically realistic.

### Q4: Why did my simulation abort with `PREFLIGHT_REJECTED`?
**Answer**: Ground safety checks in the `DISCOVER` phase rejected arming due to one of the following:
1. Optical markers not detected continuously for 5 consecutive frames.
2. Initial ground spacing between two drones $< 0.84\text{ m}$.
3. Drones outside geofence boundary or off the ground ($|z| > 0.08\text{ m}$).
4. Clock synchronization failed to achieve `synced` status.
5. `hide_camera:=true` was set (intentional anti-leak verification).

### Q5: Can I close the 3D window without crashing the flight?
**Answer**: **Yes.** Both PyBullet and Gazebo run in dedicated child processes. If you close the visualizer window or X11 disconnects, the physics, perception, and flight mission continue uninterrupted to touchdown.

---

## Where to Change What

| Subsystem | Primary Implementation Files |
|:---|:---|
| **Flight Envelopes, Wave, PID, Failsafe Values** | `src/swarm_v4/config/drone_params.yaml` |
| **Safety Supervisor & Failsafes** | `src/swarm_v4/swarm_v4/controller/supervisor.py` |
| **Cascaded PID & Heading Alignment** | `src/swarm_v4/swarm_v4/controller/core.py` |
| **Acquisition Ladder & CBS Planning** | `src/swarm_v4/swarm_v4/planner/acquisition_planner.py`, `conflict_based_search.py` |
| **Formation Geometries & Travelling Wave** | `src/swarm_v4/swarm_v4/planner/geometry.py`, `phase_sync.py`, `mission.py` |
| **EKF State Estimation & Fusion** | `src/swarm_v4/swarm_v4/state_layer/filter_core.py`, `fusion.py` |
| **Clock Synchronization Protocol** | `src/swarm_v4/swarm_v4/state_layer/clock_sync.py`, `nodes/clock_sync_node.py` |
| **Rigid-Body Physics & Fault Models** | `src/swarm_v4/swarm_v4/simulation/rigid_body.py`, `nodes/v4_plant_node.py` |
| **Camera & Perception Ray-Caster** | `src/swarm_v4/swarm_v4/simulation/rgbd_camera.py`, `state_layer/rgbd_perception.py` |
| **Gazebo & PyBullet 3D Visualizers** | `src/swarm_v4/swarm_v4/nodes/gazebo_viewer.py`, `pluto_viewer.py` |
| **ROS 2 Launch Configuration** | `src/swarm_v4/launch/v4_mission.launch.py` |

---

## Known Limitations & Hardware Handoff

> For complete gap analysis and hardware transition criteria, see [docs/v4_reference/STATUS_AND_LIMITATIONS.md](docs/v4_reference/STATUS_AND_LIMITATIONS.md) and [docs/FAILSAFE_SUPERVISOR.md](docs/FAILSAFE_SUPERVISOR.md).

* **Simulation Only**: No live hardware bridge is started. RC candidates (`/swarm/rc_candidates`) are simulated commands and must not be routed directly to flight hardware without an intermediate safety monitor.
* **Provisional Vehicle Parameters**: Mass, inertia, motor time constants, and thrust curves reflect representative small quadrotors (Pluto class) and must be empirically measured on physical airframes.
* **Firmware Failsafe Assumptions**: The simulator models loss of RC link as level hover with gentle descent ($1.2\text{ m/s}$) after 0.6 s. Real flight controllers (e.g. MagisV2) may replay last stick commands for ~0.8 s before cutting throttle to 1200 µs.
* **Heading from IMU**: Yaw is measured directly via simulated IMU rather than vision extraction. Drones hold their initial takeoff heading and translate in world space via body-frame rotation.
* **Ray-Casting Camera Model**: The simulated RGB-D sensor uses analytical ray-casting. Real optical sensors will experience reflections, motion blur, rolling shutter artifacts, and lighting fluctuations not captured in simulation.

---

## Imports & Starting v5

All components are namespaced under `swarm_v4`:

```python
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.acquisition_planner import plan_acquisition
from swarm_v4.controller.core import SwarmController
from swarm_v4.controller.supervisor import FaultSupervisor
from swarm_v4.state_layer.fusion import SwarmFusion
from swarm_v4.params import load_params
```

To create a v5 package alongside v4:
```bash
cp -r src/swarm_v4 ../InterIIT_Swarm_v5/src/swarm_v5
cd ../InterIIT_Swarm_v5/src/swarm_v5
grep -rl swarm_v4 . | xargs sed -i 's/swarm_v4/swarm_v5/g'
mv swarm_v4 swarm_v5
```

---

## License & Maintainers

* **License**: MIT
* **Maintainer**: Inter IIT Swarm Team
