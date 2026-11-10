# Inter-IIT Tech Meet 15.0 · Drona Aviation (SwarmSim-Lite)
## Gazebo Harmonic 8.x Autonomous Swarm Simulation Stack

Full **Gazebo Harmonic (gz-sim 8.15)** 3D simulation environment for the Pluto 1.2 nano-quadcopter swarm, preserving 100% of the mathematical algorithms, vision pipeline, latency models, cascaded PID control, pre-flight analytical validator, and safety barrier supervisor.

---

### Key Architectural Highlights

1. **Auto-Generated 3D Gazebo Arena (`worlds/pluto_swarm_arena.sdf`)**:
   - **Arena Bounds**: Strict indoor flying volume $X \in [-1.0, 1.0]\,\text{m}$, $Y \in [-0.6, 0.6]\,\text{m}$, $Z \in [0.6, 1.4]\,\text{m}$.
   - **Yellow 3D Geofence Wireframe**: Visual boundary rails and corner vertical posts at $Z_{\min} = 0.6\,\text{m}$ and $Z_{\max} = 1.4\,\text{m}$.
   - **Pluto Quadcopter Models**: 4x nano-quadcopters with team colors (Drone 0: Blue, Drone 1: Orange, Drone 2: Green, Drone 3: Red), complete with carbon arms, motor mounts, spinning propeller discs, forward heading arrows, and top marker plates.
   - **Real ArUco Textures (`textures/aruco_*.png`)**: Exact OpenCV `cv2.aruco` `DICT_4X4_50` marker textures dynamically rendered onto each drone's top plate.
   - **Overhead Ceiling Camera Sensor**: Positioned at $[0, 0, 3.0]\,\text{m}$ looking down with $1280 \times 720$ resolution at 30 FPS.

2. **Real-Time Gazebo Transport Bridge (`GazeboSwarmBridge`)**:
   - Built on native `gz.transport13` and `gz.msgs10.Pose_V` using `/world/swarm_arena/set_pose_vector`.
   - Converts body attitudes $(roll, pitch, yaw)$ to unit quaternions $(q_w, q_x, q_y, q_z)$ and streams 6-DOF poses at 25 Hz / 40 Hz into Gazebo.
   - Auto-spawns Gazebo (`gz sim -r`) and gracefully shuts it down on mission completion or `Ctrl+C`.

3. **Core Algorithmic Modules**:
   - **Zero Hardcoding**: Dynamically loads and verifies `config.yaml` with recursive default fallback.
   - **Strict Pluto RC Interface**: Maps cascaded control commands to RC PWM channels in $[1000, 2000]$, accounting for $93\%$ battery sag, aerodynamic drag, and $\pm 0.15\,\text{m/s}^2$ uncalibrated drift.
   - **Rotating Traveling Wave**: Quintic polynomial trajectory generation with exact orbital angle integration $\phi_{\text{orb}}(t)$ and phase-lead feedforward compensation.
   - **Pre-Flight Validator**: Analytical $0.02\,\text{s}$ sampling engine verifying $0.35\,\text{m}$ separation and geofence bounds; automatically catches and rejects impossible $N=10$ configurations with exact $R_{\min}$ and $N_{\max}$ fix formulas.
   - **Vision Pipeline**: Real `cv2.aruco` detection with `SOLVEPNP_IPPE_SQUARE` 3D recovery, $80\,\text{ms} \pm 8\,\text{ms}$ latency buffer, $5\%$ frame drops, $\sigma=3.0$ pixel noise, and dynamic innovation gating.
   - **Safety Supervisor**:
     - Exponential phase-clock lag braking when any drone tracking error $> 0.09\,\text{m}$.
     - Soft Geofence Control Barrier (position pullback + outward velocity damping).
     - 3D Ellipsoidal Downwash APF Cushion.
     - Hard Safety Overrides: `STALE` (>150ms) $\to$ hold, `LOST` (>300ms) $\to$ pause & land, `GEOFENCE` $\to$ land, `SEPARATION` (<0.35m) $\to$ all hold then land.

---

### Command Guide

All scripts can be run from `/mnt/c/Users/Jayendra/SwarmGazebo` (or `/home/joker/swarm_gazebo`):

```bash
cd /mnt/c/Users/Jayendra/SwarmGazebo
```

#### 1. Full Mission (Line Wave $\to$ Hungarian Transition $\to$ Rotating Circle Wave $\to$ Land)
```bash
# Launch Gazebo 3D GUI + Live Matplotlib Telemetry:
./run.sh --task both --fault all_recoverable

# Or run headless (fast execution without graphical windows):
./run.sh --task both --fault all_recoverable --no-gui
```

#### 2. Rotating Circular Wave Task
```bash
./run.sh --task circle --fault all_recoverable
```

#### 3. Line Formation Wave Task
```bash
./run.sh --task line --fault none
```

#### 4. Pre-Flight Validator Analytical N=10 Rejection Demo
```bash
./run.sh --validate-n10
```

#### 5. Specific Fault Drills
```bash
# Fault F1: Drone 2 marker occlusion (0.42s) -> STALE -> LOST -> Controlled Landing:
./run.sh --task line --fault f1

# Fault F3: Drone 1 single-frame +1.0m outlier jump -> Rejected by dynamic gate:
./run.sh --task line --fault f3

# Severe Lag Drill: Drone 2 velocity damping & phase-clock braking:
./run.sh --task circle --fault lag

# Standalone simulation without Gazebo:
./run.sh --task both --fault all_recoverable --no-gazebo
```

---

### Output Telemetry & Post-Run Artifacts

After every simulation run, timestamped files are auto-generated:
- **`plots/dashboard_<task>_<fault>.png`**: 4-panel visual dashboard (3D trajectory, altitude wave tracking, vision latency/age/phase-clock speed, safety separation & outlier gating).
- **`logs/trajectory_<task>_<fault>.csv`**: Full 6-DOF true positions, estimated positions, references, and drone statuses at every control step.
- **`logs/events_<task>_<fault>.csv`**: Timestamped record of every safety transition, fault injection, and outlier rejection.
- **`logs/metrics_<task>_<fault>.csv`**: Post-run performance summary (RMS tracking error, formation shape error, phase sync error, min separation, localization error).
