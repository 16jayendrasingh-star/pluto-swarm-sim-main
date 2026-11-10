# Pluto Swarm PyBullet & ROS 2 Simulation Stack: Complete Reference Manual

This document compiles the complete technical analysis, mathematical models, file structures, ROS 2 node conversions, latency budgets, and execution guides developed for the **Inter IIT Tech Meet 15.0 – Drona Aviation Pluto Swarm** simulation project.

---

## Table of Contents
1. [Executive Summary & System Architecture](#1-executive-summary--system-architecture)
2. [Physical Models, Disturbances & Non-Idealities](#2-physical-models-disturbances--non-idealities)
3. [End-to-End Latency Budget & Timing Analysis](#3-end-to-end-latency-budget--timing-analysis)
4. [File Structure & Core Module Breakdown](#4-file-structure--core-module-breakdown)
5. [Monolithic Execution vs. Modular ROS 2 Architecture](#5-monolithic-execution-vs-modular-ros-2-architecture)
6. [ROS 2 Native Node Conversion (`pybullet_swarm`)](#6-ros-2-native-node-conversion-pybullet_swarm)
7. [Advanced InterIIT Integrated Stack (`InterIIT_Swarm_ROS2_Integrated`)](#7-advanced-interiit-integrated-stack-interiit_swarm_ros2_integrated)
8. [Comprehensive Run Guide & Command Reference](#8-comprehensive-run-guide--command-reference)
9. [Developer Guide: Tuning, Modifying & Extending](#9-developer-guide-tuning-modifying--extending)

---

## 1. Executive Summary & System Architecture

The project models autonomous swarms of **Drona Aviation Pluto 1.2 micro-quadrotors** (mass $m = 48\text{ g}$, thrust-to-weight ratio $\sim 1.8-2.0$) performing synchronized formation flight, traveling wave maneuvers, and collision-free slot transitions.

The stack integrates three core subsystems:
1. **Perception & State Estimation**: Overhead WhyCon fiducial vision simulation, Hungarian data association, and multi-sensor fusion (Barometer + Vision EKF).
2. **Trajectory Planning & Coordination**: Multi-drone Hungarian slot assignment, 5th-order minimum-jerk polynomial generation, coupled phase-synchronized traveling wave oscillators, and 3D Artificial Potential Field (APF) collision avoidance.
3. **Flight Control & Dynamics**: Cascaded PID attitude/thrust controller with velocity/acceleration feedforward, battery voltage sag compensation, and PyBullet 3D rigid-body multi-rotor physics.

```mermaid
flowchart TD
    subgraph SENSORS ["Perception & Tracking"]
        CAM["WhyCon Overhead Camera (30 Hz)"] --> TRACKER["Hungarian Matching + EKF State Tracker"]
        BARO["Barometer + IMU"] --> TRACKER
    end

    subgraph PLANNING ["Coordination & Guidance"]
        TRACKER --> PLANNER["Swarm Trajectory Planner"]
        FSM["FSM (Takeoff -> Formation -> Wave -> Land)"] --> PLANNER
        APF["3D Artificial Potential Field (APF)"] --> PLANNER
    end

    subgraph CONTROL ["Flight Control"]
        PLANNER --> CTRL["Cascaded PID Controller"]
        FF["Feedforward (v, a) + Batt Comp"] --> CTRL
    end

    subgraph ACTUATION ["Physics Engine (100 Hz)"]
        CTRL --> PYB["PyBullet Multi-Drone Physics Engine"]
        PYB --> CAM
        PYB --> BARO
    end
```

---

## 2. Physical Models, Disturbances & Non-Idealities

### 2.1 Wind Field Status
* **Ambient Wind Field**: **None** is currently implemented by default in either the basic PyBullet model or the kinematic core (no constant ambient wind, wind shear, or stochastic Dryden / von Kármán turbulence spectra).
* **Kinematic Drag**: In the kinematic drone model ([`PlutoDroneSim`](file:///home/joker/ros2_ws/src/pybullet_swarm/pybullet_swarm/swarm_core.py#L85)), linear damping is modeled as $-0.85 \cdot \mathbf{v}$, with isotropic zero-mean Gaussian jitter:
  $$\mathbf{a}_{\text{jitter}} \sim \mathcal{N}(0, 0.05^2)\text{ m/s}^2$$

### 2.2 Aerodynamic & Physical Disturbances
* **Ground Effect**: When flying near ground level ($z < 0.28\text{ m}$), an upward cushion acceleration is applied:
  $$\Delta a_z = 0.35 \cdot \left(\frac{0.28 - z}{0.28}\right)\quad [\text{m/s}^2]$$
* **Aerodynamic Damping**: PyBullet applies rigid-body linear and angular damping coefficients:
  $$\mu_{\text{linear}} = 0.035, \quad \mu_{\text{angular}} = 0.035$$
* **Rotor Propwash Downwash Cylinder**: Defined with safe vertical separation $d_{z,\text{safe}} = 0.85\text{ m}$ and horizontal radius $d_{xy,\text{safe}} = 0.35\text{ m}$. Flying into another drone's downwash induces vertical instability.

### 2.3 Sensor Non-Idealities
* **WhyCon Optical Distortion & Noise**: Optical marker coordinates are perturbed by zero-mean Gaussian measurement noise:
  $$\sigma_{xy} = 0.015\text{ m} \ (1.5\text{ cm}), \quad \sigma_z = 0.035\text{ m} \ (3.5\text{ cm})$$
* **Visual Occlusion / Dropout**: Each drone independently experiences a $5\%$ dropout probability per camera frame:
  $$P(\text{occlusion}) = 0.05$$
  During occlusion, the EKF switches to pure dead-reckoning kinematics until detection is restored.
* **Barometer Drift & Altitude Noise**: Barometer altitude readings exhibit random walk drift ($0.02\text{ m/s}$) plus white noise ($\sigma = 0.04\text{ m}$).

### 2.4 Actuator & Hardware Constraints
* **Motor Response Delay (ESC Latency)**: First-order motor lag with time constant $\tau = 0.05\text{ s}$ ($50\text{ ms}$):
  $$\dot{T} = \frac{T_{\text{cmd}} - T}{\tau}$$
* **Battery Discharge & Voltage Sag**: Modeled from $4.2\text{ V}$ down to $3.5\text{ V}$ over flight duration:
  $$T_{\text{actual}} = T_{\text{cmd}} \cdot \left(\frac{V_{\text{current}}}{4.0}\right)^{0.65}$$
* **Control Input Saturation**: RC channels are clamped to standard ranges:
  $$\text{Roll, Pitch} \in [-18^\circ, +18^\circ], \quad \text{Yaw Rate} \in [-120^\circ/\text{s}, +120^\circ/\text{s}]$$

---

## 3. End-to-End Latency Budget & Timing Analysis

Latency is broken into discrete sampling intervals, algorithmic compute times, communication transport, and mechanical actuator responses:

```
[Camera Exposure/Readout: 33.3 ms] 
       │
[WhyCon Marker Detection: 6.0 ms] ──> Total Perception Latency: ~39.3 ms
       │
[Hungarian Association + EKF: 1.5 ms]
       │
[Swarm Trajectory Planner + APF: 3.0 ms] ──> Total Guidance Compute: ~4.5 ms
       │
[Cascaded PID Controller: 0.8 ms]
       │
[ESP-NOW / 2.4GHz Radio Packet: 3.0 ms] ──> Total Transmission: ~3.8 ms
       │
[ESC & Motor Rotor Response (tau): 50.0 ms] ──> Mechanical Settling: ~50.0 ms
```

| Subsystem Component | Rate / Interval | Compute / Transport Latency | Cumulative Reaction Latency |
| :--- | :--- | :--- | :--- |
| **WhyCon Overhead Camera** | $30\text{ Hz}$ ($33.3\text{ ms}$) | $33.3\text{ ms}$ frame time + $6.0\text{ ms}$ detection | $39.3\text{ ms}$ |
| **Hungarian Matching & EKF** | $30-100\text{ Hz}$ | $1.2 - 2.0\text{ ms}$ | $41.0\text{ ms}$ |
| **Trajectory Planner & APF** | $20-100\text{ Hz}$ | $2.5 - 4.0\text{ ms}$ | $44.5\text{ ms}$ |
| **Cascaded PID Controller** | $100\text{ Hz}$ ($10\text{ ms}$) | $0.5 - 1.0\text{ ms}$ | $45.5\text{ ms}$ |
| **Wireless Radio Link (ESP-NOW)** | Packetized $50-100\text{ Hz}$ | $2.0 - 4.0\text{ ms}$ | $48.5\text{ ms}$ |
| **Motor & Aerodynamic Settling** | Continuous ($\tau = 50\text{ ms}$) | $50.0\text{ ms}$ ($\sim 100-150\text{ ms}$ to $95\%$ step) | **$\approx 98.5 - 150\text{ ms}$** |

* **Total Reaction Latency (Sensor to Commanded Thrust)**: **$\approx 45 - 50\text{ ms}$**
* **Total Closed-Loop Physical Settling Latency**: **$\approx 100 - 150\text{ ms}$**

---

## 4. File Structure & Core Module Breakdown

The base workspace is located at [`/home/joker/ros2_ws/src/pybullet_swarm`](file:///home/joker/ros2_ws/src/pybullet_swarm):

```
pybullet_swarm/
├── package.xml                           # ROS 2 package manifest & dependencies
├── setup.py                              # Python packaging & entry points
├── setup.cfg                             # ament install configuration
├── README.md                             # Package documentation
├── requirements.txt                      # Python dependencies (pybullet, numpy, scipy)
├── launch/
│   └── swarm.launch.py                   # Unified ROS 2 launch file
└── pybullet_swarm/
    ├── __init__.py
    ├── swarm_core.py                     # Kinematic models, EKF, APF, PID, Planner
    ├── run_pybullet_swarm.py             # Monolithic PyBullet physics & visualizer
    ├── sim_node.py                       # Modular ROS 2: Physics & Camera node
    ├── tracker_node.py                   # Modular ROS 2: Hungarian Matching & EKF node
    └── planner_node.py                   # Modular ROS 2: Trajectory Planner & Controller node
```

### Module Responsibilities:
1. **[`swarm_core.py`](file:///home/joker/ros2_ws/src/pybullet_swarm/pybullet_swarm/swarm_core.py)**:
   - `PlutoDroneSim`: Point-mass 6-DoF kinematics with drag, ground effect, and battery sag.
   - `WhyConCameraSimulator`: Optical camera model with Gaussian noise and 5% occlusion injection.
   - `SwarmStateTracker`: Hungarian assignment matrix solver + 6-state Kalman filter ($[x, y, z, \dot{x}, \dot{y}, \dot{z}]^T$).
   - `SwarmTrajectoryPlanner`: 5-state FSM (`PREFLIGHT` $\rightarrow$ `TAKEOFF` $\rightarrow$ `FORMATION` $\rightarrow$ `WAVE` $\rightarrow$ `LAND`), 5th-order minimum-jerk polynomials, Hungarian slot assignment, and 3D APF.
   - `SwarmPIDController`: Local frame rotation, outer-loop position/altitude PID, velocity/acceleration feedforward, battery compensation, and RC PWM mapping.
2. **[`run_pybullet_swarm.py`](file:///home/joker/ros2_ws/src/pybullet_swarm/pybullet_swarm/run_pybullet_swarm.py)**:
   - Sets up the PyBullet physics server (GUI or DIRECT mode), ground plane, URDF quadrotor bodies, LED identification markers, and closed-loop execution.

---

## 5. Monolithic Execution vs. Modular ROS 2 Architecture

| Feature / Property | Monolithic Script (`run_pybullet_swarm.py`) | Modular ROS 2 Architecture (`swarm.launch.py`) |
| :--- | :--- | :--- |
| **Process Model** | 1 single OS process on 1 CPU core | 3 independent OS processes running in parallel |
| **Data Sharing** | Direct Python memory references | Typed ROS 2 topics (`geometry_msgs`, `nav_msgs`) |
| **Loop Rates** | Lockstep: all tasks locked to single loop rate | Multi-rate: Camera $30\text{ Hz}$, Planner $20\text{ Hz}$, Physics $100\text{ Hz}$ |
| **Fault Isolation** | None: 1 crash kills entire simulation | High: If Tracker crashes, Sim & Planner remain alive |
| **Hardware Deploy** | Cannot run on real drones without rewriting | Nodes can be moved to physical GCS or onboard compute |
| **Introspection** | Terminal prints & matplotlib plots | `ros2 topic echo`, `rqt_graph`, `rviz2` visualization |

---

## 6. ROS 2 Native Node Conversion (`pybullet_swarm`)

The monolithic simulation was decomposed into three cooperating ROS 2 nodes:

```mermaid
flowchart LR
    SIM["sim_node<br/>(PyBullet Physics + Camera)"] -- "/swarm/camera_poses<br/>(PoseArray @ 30Hz)" --> TRACKER["tracker_node<br/>(Hungarian + EKF Tracker)"]
    TRACKER -- "/swarm/drone_states<br/>(PoseArray @ 30Hz)" --> PLANNER["planner_node<br/>(Planner + PID Controller)"]
    PLANNER -- "/swarm/rc_commands<br/>(Float32MultiArray @ 50Hz)" --> SIM
    PLANNER -- "/swarm/target_markers<br/>(MarkerArray)" --> RVIZ["RViz2 Visualization"]
```

### 1. [`sim_node.py`](file:///home/joker/ros2_ws/src/pybullet_swarm/pybullet_swarm/sim_node.py)
* Runs PyBullet physics at $100\text{ Hz}$ ($10\text{ ms}$).
* Simulates camera capture at $30\text{ Hz}$ ($33.3\text{ ms}$) with Gaussian noise and random dropouts.
* **Publishes**: `/swarm/camera_poses` (`geometry_msgs/PoseArray`).
* **Subscribes**: `/swarm/rc_commands` (`std_msgs/Float32MultiArray`).

### 2. [`tracker_node.py`](file:///home/joker/ros2_ws/src/pybullet_swarm/pybullet_swarm/tracker_node.py)
* Solves data association between raw camera detections and drone track IDs using Hungarian matching on Euclidean cost.
* Executes discrete Kalman Filter predict and update cycles.
* **Subscribes**: `/swarm/camera_poses` (`geometry_msgs/PoseArray`).
* **Publishes**: `/swarm/drone_states` (`geometry_msgs/PoseArray`).

### 3. [`planner_node.py`](file:///home/joker/ros2_ws/src/pybullet_swarm/pybullet_swarm/planner_node.py)
* Executes the swarm formation state machine, minimum-jerk trajectory calculation, wave generation, and APF safety field.
* Calculates PID attitude commands and maps to RC channels (`[roll, pitch, yaw, throttle]`).
* **Subscribes**: `/swarm/drone_states` (`geometry_msgs/PoseArray`).
* **Publishes**: `/swarm/rc_commands` (`std_msgs/Float32MultiArray`), `/swarm/target_markers` (`visualization_msgs/MarkerArray`).

---

## 7. Advanced InterIIT Integrated Stack (`InterIIT_Swarm_ROS2_Integrated`)

Extracted and built at [`/home/joker/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated`](file:///home/joker/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated):

```
InterIIT_Swarm_ROS2_Integrated/
├── src/
│   ├── swarm_cascaded_controller/        # C++/Python Cascaded PID & QP Safety
│   │   ├── swarm_cascaded_controller/
│   │   │   ├── cascaded_pid.py           # Position -> Velocity -> Attitude cascaded loops
│   │   │   └── safety_qp.py              # Control Barrier Function Quadratic Program
│   │   └── launch/
│   └── swarm_integration/                # Complete Integration System
│       ├── launch/
│       │   └── simulation.launch.py      # Master integration launch file
│       ├── swarm_integration/
│       │   ├── estimator_node.py         # GCS Z Estimation Standalone V3
│       │   ├── planner_node.py           # Swarm Trajectory Planner V2.1
│       │   ├── controller_node.py        # Cascaded flight controller wrapper
│       │   ├── plant_node.py             # Point-mass kinematic plant simulator
│       │   ├── pybullet_plant_node.py    # 3D PyBullet Rigid-Body Physics Bridge
│       │   ├── metrics_node.py           # Live swarm RMSE & separation evaluator
│       │   └── offline_bench.py          # Fast headless validation benchmark
│       └── resource/
```

### Key Algorithmic Advancements:
1. **GCS Z Estimation Standalone V3 (`estimator_node`)**:
   - Fuses overhead camera pose measurements with onboard barometer pressure and estimated vertical velocity $v_z$ using an adaptive Extended Kalman Filter.
2. **Swarm Trajectory Planner V2.1 (`planner_node`)**:
   - Hungarian slot assignment minimizing displacement energy.
   - Synchronized traveling wave generator with dynamic phase slowing when drones deviate.
3. **Cascaded PID with Safety QP (`controller_node`)**:
   - Evaluates preview RC commands against Control Barrier Functions (CBF) in a Quadratic Program (QP) to guarantee collision-free flight envelopes.
4. **PyBullet Rigid-Body Bridge (`pybullet_plant_node.py`)**:
   - Binds the 48g Pluto dynamics directly to ROS 2 topics `/swarm/rc_candidates`, `/swarm/poses`, and `/swarm/imu`.

---

## 8. Comprehensive Run Guide & Command Reference

### Environment Preparation (Required in every new terminal)
```bash
source /opt/ros/jazzy/setup.bash
```

---

### Execution Mode 1: Integrated ROS 2 Stack with 3D PyBullet Physics & GUI
Runs the complete multi-node stack (GCS V3, Planner V2.1, Cascaded PID, Metrics, PyBullet 3D Window):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated/install/setup.bash

# Run 4 drones in circular wave formation with PyBullet 3D GUI:
ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle simulator:=pybullet gui:=true
```
*(To run line formation instead, pass `task:=line`).*

---

### Execution Mode 2: Lightweight Point-Mass Simulation (Headless or Low-Resource)
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated/install/setup.bash

ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle
```

---

### Execution Mode 3: Base Modular ROS 2 Stack (`pybullet_swarm`)
Runs the 3-node system (`sim_node`, `tracker_node`, `planner_node`):
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch pybullet_swarm swarm.launch.py drones:=4 gui:=true
```

---

### Execution Mode 4: Standalone Monolithic PyBullet Script
Runs the original all-in-one script:
```bash
cd ~/ros2_ws
python3 -m pybullet_swarm.run_pybullet_swarm --drones 4 --gui
```

---

### Execution Mode 5: Fast Offline Numerical Benchmark
Runs pure-Python closed-loop simulation with performance metrics:
```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated
export PYTHONPATH="$PWD/src/swarm_integration:$PWD/src/swarm_cascaded_controller"

# 4 drones in circular wave for 9 seconds:
python3 -m swarm_integration.offline_bench --drones 4 --task circle --seconds 9

# 10 drones in line formation for 23 seconds:
python3 -m swarm_integration.offline_bench --drones 10 --task line --seconds 23
```

---

### Live Telemetry, Introspection & Monitoring Commands
Run these in a separate terminal while any simulation is executing:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated/install/setup.bash

# 1. Swarm Tracking RMSE & Minimum Separation:
ros2 topic echo /swarm/metrics

# 2. Planner State Machine Transitions:
ros2 topic echo /swarm/formation_status

# 3. Controller Safety Barrier Status:
ros2 topic echo /swarm/control_status

# 4. View Active Topic Graph:
rqt_graph

# 5. 3D Visual Trajectory Markers in RViz2:
rviz2
# In RViz2: Set Fixed Frame to 'map', Add MarkerArray topic '/swarm/markers'
```

---

## 9. Developer Guide: Tuning, Modifying & Extending

### Adding Ambient Wind & Gust Disturbances
To inject realistic wind vectors into PyBullet, open [`pybullet_plant_node.py`](file:///home/joker/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated/src/swarm_integration/swarm_integration/pybullet_plant_node.py) or [`run_pybullet_swarm.py`](file:///home/joker/ros2_ws/src/pybullet_swarm/pybullet_swarm/run_pybullet_swarm.py), and apply an external force vector at each physics tick:
```python
# Compute relative airflow velocity
wind_vector = [1.2, 0.5, 0.0]  # Constant 1.2 m/s along X, 0.5 m/s along Y
# Add stochastic gust
wind_vector[0] += np.random.normal(0.0, 0.2)

# Aerodynamic drag force F = 0.5 * rho * Cd * A * (v_rel)^2
v_rel = np.array(drone_velocity) - np.array(wind_vector)
f_drag = -0.5 * 1.225 * 0.8 * 0.015 * v_rel * np.linalg.norm(v_rel)

p.applyExternalForce(drone_id, -1, f_drag.tolist(), [0, 0, 0], p.WORLD_FRAME)
```

### Tuning Controller Gains
In [`swarm_core.py`](file:///home/joker/ros2_ws/src/pybullet_swarm/pybullet_swarm/swarm_core.py#L510) and [`cascaded_pid.py`](file:///home/joker/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated/src/swarm_cascaded_controller/swarm_cascaded_controller/cascaded_pid.py):
* Increase $K_{p,xy}$ for tighter horizontal tracking (default $\approx 1.8-2.2$).
* Increase feedforward gain $k_{ff\_xy}$ (default $0.45$) to eliminate tracking phase lag during high-speed wave orbits.
* Adjust $d_{xy,\text{safe}}$ ($0.35\text{ m}$) and $d_{z,\text{safe}}$ ($0.85\text{ m}$) to tighten or widen the artificial potential field barrier envelope.
