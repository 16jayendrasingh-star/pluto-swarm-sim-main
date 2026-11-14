# Synchronized Multi-Drone Swarm Execution — Technical Report

**Inter IIT Tech Meet 15.0 · Drona Aviation problem statement · Section 9.3 Technical Documentation**
Repository: `InterIIT_Swarm_v4` (ROS 2 Jazzy package `swarm_v4`) · Branch `Updated_PID` · Evidence window 2026-11-11 → 2026-11-14

---

## 0. How to read this report

Every claim is tied to a file, a commit, or a run folder in `sim_logs/`. Three labels are used throughout:

| Label | Meaning |
|---|---|
| **[SIM]** | Implemented and exercised in the simulator in this repository. Numbers come from `sim_logs/*/summary.txt` and `mission_v4_n*_report.json`. |
| **[PROVISIONAL]** | A parameter that is a placeholder, not a measured Pluto value. It must be measured before any flight claim. |
| **[PENDING HW]** | Not implemented, or implemented only as an offline/read-only stub. Needs physical Airlink hardware work. |

**No physical flight has been performed.** Every result below is simulation. The simulator's own README opens with "SIMULATION ONLY. No hardware bridge, no real arming", and this report keeps that boundary.

### 0.1 Scope check against the requested outline

The brief names several components. I searched the repository (`git ls-files`, `grep -ril`) for them. This is what exists:

| Named in the brief | Present in this repo? | Where / what |
|---|---|---|
| `pluto_ros2_package` | **No** | The ROS 2 package is `swarm_v4` (`src/swarm_v4/`). The vendor's ROS package is referenced only as a thing *not yet connected*. |
| `plutocontrol` | **No** | Not referenced anywhere. |
| Magis V2 | **Partly** | `state_layer/msp.py` is a **read-only** MSP v1 TCP client written against MagisV2's `serial_msp.cpp`. It decodes `MSP_ALTITUDE`, `MSP_ATTITUDE`, `MSP_RAW_IMU`. It sends no arm/throttle command. |
| `eyantra_drone` / `dagger` | **No** | Vision is a **simulated** overhead RGB-D camera plus an ArUco/depth pipeline (`simulation/rgbd_camera.py`, `state_layer/rgbd_perception.py`). |
| Docker / Airlink deployment | **No** | No `Dockerfile`, compose file, or Airlink code exists. §2.6 gives a clearly marked *proposal*. |
| `/drone_command` (vendor `PlutoMsg`) | **No, deliberately** | `docs/controller/README.md` §6 says not to wire RC candidates to it until AUX channels, arming protocol, mode and per-drone routing are verified. |
| Task 1 (line + wave), Task 2 (circle + wave) | **Yes [SIM]** | `--task line`, `--task circle`, `--task both`. |
| 4 → 10 drones | **Yes [SIM]** | `swarm_size.py`: `MIN_DRONES=1`, `MAX_DRONES=10`, `COMPETITION_MIN_DRONES=4`. |

I had no access to the official problem-statement PDF in this session. The task definitions in §1 are taken from your brief and from the project's own README. If the statement's arena size, separation rule, or wave definition differs, §1.3 lists the numbers to re-check.

---

## 1. Executive summary and problem formulation

### 1.1 What was built

A complete **simulated** closed-loop swarm stack, from a camera image to motor-level dynamics. The pipeline, in the order data flows:

```
ground start → overhead RGB-D camera → ArUco + depth perception → GCS fusion (EKF)
 → mission executive → independent fault supervisor → cascaded PID + safety QP gate
 → delayed RC link → 6-DoF rigid-body plant
```

The design has one defining rule, called the **truth boundary**: simulator ground truth reaches only the camera renderer, the plant's barometer model, and the metrics/logger. The estimator, planner, supervisor and controller never see it. The `hide_camera:=true` test proves this: with the camera dark, the mission must end in `PREFLIGHT_REJECTED`. It does (3.02 s, `sim_logs/scenario_preflight_hide_camera_20261111_133307`).

### 1.2 Tasks

| Task | Formation | Wave | Command | Status |
|---|---|---|---|---|
| 1 | Straight line, equal spacing | Vertical travelling wave, phase advancing along the line | `./run_v4_mission.sh -n 4 --task line` | **[SIM]** `land_line_20261113_203542` |
| 2 | Circle, equal chord, slowly rotating | Same wave, phase advancing around the ring | `./run_v4_mission.sh -n 4 --task circle` | **[SIM]** `land_circle_20261113_203728` |
| 1→2 | Line ↔ circle in one flight | Wave on each | `--task both` | **[SIM]** n=3, 4, 6 completed (§8.4) |

"Wave effect" is implemented as a **vertical sinusoid with a per-slot phase lag**, so a crest travels from drone to drone:

$$z_i(t) = h + A\,r(t)\,\sin\!\Big(\omega t - \tfrac{2\pi k\, s_i}{N}\Big),\qquad \omega=\tfrac{2\pi}{T}$$

where $s_i$ is the drone's slot index, $N$ the swarm size, $k$ the number of whole wavelengths across the formation, and $r(t)$ a quintic fade-in/out envelope (§3.3). For $N=4$, $k=1$ the neighbour phase step is $90^\circ$, so the crest reaches the next drone $T/N = 1.5$ s later. For $N=10$ it is $36^\circ$, or $0.6$ s.

### 1.3 Numbers that define the problem in this repo

| Quantity | Value | Source | Status |
|---|---|---|---|
| Arena (planner) | $\pm 3.0$ m in x, y; z 0.20–2.4 m | `PlannerConfig` in `planner/models.py` | **[PROVISIONAL]** — "taken from the project, not an official competition value" (`STATUS_AND_LIMITATIONS.md`) |
| Controller geofence | $\pm 2.78$ m, z 0.42–2.18 m | `controller/core.py` `Config.min_xyz/max_xyz` | **[PROVISIONAL]** |
| Hover height $h$ | 0.90 m | `drone_params.yaml` `flight.hover_height_m` | tuned default |
| Wave amplitude $A$ / period $T$ | 0.22 m / 6.0 s | `drone_params.yaml` `wave.*` | tuned default |
| Formation spacing | 0.68 m | `formation.spacing_m` | tuned default |
| Hard separation (physical) | 0.35 m | `physical_sep_m` | **"NOT an official 20 cm PS number"** (comment in `models.py`) |
| Supported swarm | 1–10 drones; 4 is the task minimum | `swarm_size.py` | **[SIM]** |

### 1.4 Headline simulation results

All from `sim_logs/`, seed 3, 10 s wave, vision pacing on. Method and caveats in §8.

| Run | N | Task | Mission time | Max tracking error | Closest approach | Max tilt | Max touchdown speed |
|---|---|---|---|---|---|---|---|
| `land_circle_20261113_203728` | 4 | circle | 42.6 s | **0.079 m** | 0.707 m | 1.1° | 0.095 m/s |
| `land_line_20261113_203542` | 4 | line | 54.0 s* | **0.078 m** | 0.607 m | 3.0° | 0.089 m/s |
| `v4_20261114_111652_6drones_circle_seed3` | 6 | circle | 43.8 s | **0.081 m** | 0.654 m | 2.4° | 0.077 m/s |
| `tune_baseline_20261113_181248` (before the 13 Nov tuning) | 4 | circle | 63.5 s* | 0.371 m | 0.646 m | 3.4° | 0.428 m/s |

\* The `land_line`/`tune_baseline` figures are logger `duration` (includes pre-mission wait). The first and third rows are executive `mission_seconds`. The two measures differ by about 7 s; compare like with like only.

The drop from 0.371 m to 0.079 m is almost entirely the **landing phase**, not the wave. The baseline run's per-phase table shows 0.114 m worst error in WAVE and 0.371 m in LAND. §7.8 explains the cause.

### 1.5 What is not demonstrated

- No hardware flight, no Airlink link, no real camera, no measured Pluto dynamics.
- Yaw is **not** estimated from vision; the IMU heading is used (§4.6).
- Only 7 of the 34 fault scenarios have a run folder in `sim_logs/`, and those runs predate the 13 Nov tuning (§8.3).
- n = 5…10 have been run with only 1–2 seeds per assignment (`STATUS_AND_LIMITATIONS.md`).

---

## 2. System architecture and software design

### 2.1 Layered view

```mermaid
flowchart LR
  subgraph SIMW["Simulated world (replaced by hardware later)"]
    PLANT["v4_plant_node<br/>6-DoF x N, motors, wind,<br/>RC link delay/loss, faults<br/>publishes /clock"]
    CAM["v4_rgbd_camera_node<br/>20 Hz, 1280x960, HFOV 100°"]
  end
  subgraph GCS["Ground control station (the part that must run on the real system)"]
    PERC["v4_perception_node<br/>ArUco + depth → 3-D"]
    EST["estimator_node<br/>SwarmFusion (11-state EKF/drone)"]
    EXE["v4_executive_node<br/>SwarmPlanner + IdentityMonitor"]
    SUP["v4_supervisor_node<br/>FaultSupervisor"]
    CTL["controller_node<br/>SwarmController + safety QP"]
    CSN["clock_sync_node"]
  end
  subgraph OBS["Observers (use ground truth, never feed back)"]
    MET["metrics_node"]
    LOG["logger_node"]
    VIZ["PyBullet / Gazebo / RViz viewers"]
  end
  PLANT -- "/sim/truth_poses" --> CAM
  CAM -- "color+depth images" --> PERC
  PERC -- "/swarm/perception/detections" --> EST
  PLANT -- "baro_sample, imu_heading" --> EST
  EST -- "estimated_state, health, heading" --> EXE
  EXE -- "/swarm/mission_trajectory" --> SUP
  SUP -- "/swarm/desired_trajectory, formation_status" --> CTL
  EST --> CTL
  CTL -- "/swarm/rc_candidates" --> PLANT
  EXE -- "arm_cmd, supervisor_request" --> SUP
  SUP -- "arm_cmd (disarm)" --> PLANT
  CSN <-- "probe / reply" --> PLANT
  PLANT -. truth .-> MET
  PLANT -. truth .-> LOG
  PLANT -. poses .-> VIZ
```

The right-hand block of that picture is what a hardware port would replace: `v4_plant_node` and `v4_rgbd_camera_node` become the real drones and the real camera. The GCS block should carry over unchanged. `docs/ARCHITECTURE.md` states the same split.

### 2.2 ROS 2 node topology

Entry points are declared in `src/swarm_v4/setup.py` (`console_scripts`). All are started by `launch/v4_mission.launch.py` (216 lines).

| Node | Source | Wraps (ROS-free algorithm) | Subscribes | Publishes |
|---|---|---|---|---|
| `v4_plant_node` | `nodes/v4_plant_node.py` (528 L) | `simulation.rigid_body.RigidBodyQuad` ×N | `rc_candidates`, `arm_cmd`, `mission_status`, `time_sync/probe` | `/clock`, `/sim/truth_poses`, `<id>/baro_sample`, `<id>/imu_heading`, `<id>/telemetry`, `plant_status`, `<id>/time_sync/reply` |
| `v4_rgbd_camera_node` | `nodes/v4_rgbd_camera_node.py` (378 L) | `simulation.rgbd_camera` | `/sim/truth_poses` | `/camera/rgbd/{color,depth}/image_raw`, `camera_info`, `estimated_calibration` |
| `v4_perception_node` | `nodes/v4_perception_node.py` (159 L) | `state_layer.rgbd_perception` | images, calibration | `/swarm/perception/detections`, `<id>/camera_pose`, `/camera/rgbd/overlay` |
| `estimator_node` | `nodes/estimator_node.py` (276 L) | `state_layer.fusion.SwarmFusion` | detections, baro, heading, `time_sync/status` | `<id>/estimated_state` (`nav_msgs/Odometry`), `<id>/estimator_health`, `<id>/heading` |
| `v4_executive_node` | `nodes/v4_executive_node.py` (730 L) | `planner.mission.SwarmPlanner`, `IdentityMonitor` | estimates, perception/plant/supervisor/control status | `mission_trajectory`, `mission_status`, `supervisor_request`, `arm_cmd` |
| `v4_supervisor_node` | `nodes/v4_supervisor_node.py` (233 L) | `controller.supervisor.FaultSupervisor` | mission trajectory, estimates, telemetry, control status | `desired_trajectory`, `formation_status`, `supervisor_status`, `arm_cmd` |
| `controller_node` | `controller/ros_node.py` (448 L) | `controller.core.SwarmController` | estimates, health, heading, `desired_trajectory`, `formation_status` | `rc_candidates`, `<id>/rc_candidate`, `control_status` |
| `clock_sync_node` | `nodes/clock_sync_node.py` (138 L) | `state_layer.clock_sync.SwarmClockSync` | `<id>/time_sync/reply` | `/swarm/time_sync/probe`, `/swarm/time_sync/status` |
| `metrics_node`, `logger_node` | `nodes/` | — | truth + estimates | `/swarm/metrics`; run folder (CSV, summary, JSON report) |

**Design rule: nodes are plumbing, algorithms are ROS-free.** `controller/core.py` (922 L), `planner/mission.py` (903 L), `state_layer/filter_core.py` (707 L) and `simulation/rigid_body.py` (299 L) import no ROS. That is why the test suite (484 tests collected on 2026-11-14) runs without ROS installed, and why `mission/executive.py` (999 L) can run the whole mission as a plain Python process (`v4_standalone`).

### 2.3 Communication protocols and message contracts

| Concern | Choice | Note |
|---|---|---|
| State | `nav_msgs/Odometry`, ENU `map`, position at indices 0,7,14 of the covariance | Orientation quaternion is an **identity placeholder**; yaw travels separately |
| Heading | `geometry_msgs/Vector3Stamped`, yaw in `vector.z` (rad, ENU, CCW) | |
| Trajectory | `trajectory_msgs/MultiDOFJointTrajectory`, one group-atomic point, `joint_names` carries ID order | Group-atomic means all drones share one execution stamp |
| Status, commands | JSON inside `std_msgs/String` | Called a "temporary contract" in `nodes/v4_common.py` |
| RC candidates | `/swarm/rc_candidates` (one JSON snapshot for all drones) and `<id>/rc_candidate` (`Int16MultiArray` `[roll,pitch,yaw,throttle]`) | **Preview only; produces no AUX/arm field** |
| Images | `sensor_msgs/Image` | |

Control-plane rates (README "Timing & Clock Model", with one correction):

| Component | Rate |
|---|---|
| Physics | 100 Hz |
| Truth / heading | 50 Hz |
| Barometer / telemetry | 20 Hz |
| Camera | 20 Hz |
| Estimator, executive, supervisor | 50 Hz |
| Controller inner loop (velocity + safety + RC) | 50 Hz |
| Controller **outer** (position) loop | **25 Hz** |

> **Documentation drift found while writing this report.** `README.md` and `docs/ARCHITECTURE.md` still say the position loop is 10 Hz. Commit `7938c8a` changed it to 25 Hz (`config/drone_params.yaml` `pid.outer_hz: 25.0`; `controller/core.py` `Config.outer_hz = 25.0`). The 10 Hz figure survives in `docs/controller/README.md` §10, which describes the V2 design as of 8 Nov. The code is authoritative; the docs should be updated.

### 2.4 Clock architecture

The **plant is the clock master** and publishes `/clock`. Simulated time advances only when physics steps actually complete, so a host stall pauses the simulation instead of looking like a sensor outage. The plant runs with `use_sim_time:=false`; every other node runs `use_sim_time:=true`. This came from a measured host behaviour: WSL2 pauses for 1–2 s about once a minute (`docs/ARCHITECTURE.md`).

A second mechanism, the **`VisionPacer`** (`sim_pacing.py`), couples the physics clock to the vision pipeline (§7.2).

### 2.5 Configuration: one parameter file

Commit `7938c8a` consolidated the flight parameters into `src/swarm_v4/config/drone_params.yaml`, loaded by `swarm_v4/params.py`. Reasons recorded in the file header and in `params.py`:

- The executive, supervisor, controller and the offline mission (`mission/executive.py`) previously carried separate copies of speeds, wave and landing numbers. One file means they cannot drift apart.
- The schema is closed: an unknown section or key raises `ValueError` naming the key. A misspelled gain can never be silently ignored.
- Lookup order: explicit `params_file:=` → env `SWARM_PARAMS_FILE` → source-tree file → installed share file. Edits apply on the next run with no rebuild.
- `tests/test_params.py` (158 L) covers the loader.

### 2.6 Deployment on Airlink: status and a proposal

**Status [PENDING HW].** There is no Docker setup in this repository, and nothing that talks to an Airlink or to the vendor's ROS package. The only hardware-facing code is read-only MSP (`state_layer/msp.py`).

**What a container would need**, derived from the repo's actual dependencies (this is a *proposal*, not an implemented design):

| Layer | Requirement | Evidence |
|---|---|---|
| Base | Ubuntu 24.04, ROS 2 Jazzy | README prerequisites |
| Python | `numpy>=1.24`, `scipy>=1.10`, `opencv-contrib-python>=4.7` (for `cv2.aruco`) | `requirements.txt` |
| Optional | `pybullet`, `gz-harmonic` (viewers only) | README |
| Build | `colcon build --symlink-install` | `run_v4_mission.sh` |
| Test | `pytest>=7`, run with `pythonpath = . src/swarm_v4`, `-p no:nose` | `pytest.ini` |

A real deployment also needs a bridge node that does what the simulator's plant does today: accept `/swarm/rc_candidates`, apply per-drone routing, packet freshness and a watchdog, and emit vendor RC/AUX packets. Section 8.6 lists it as the first hardware blocker.

---

## 3. Swarm coordination and trajectory generation

### 3.1 Mission state machine

The executive (`nodes/v4_executive_node.py`) sequences the whole flight.

```mermaid
stateDiagram-v2
  [*] --> WAIT_SENSORS
  WAIT_SENSORS --> DISCOVER: camera, perception, supervisor, controller live + clock_sync + 2 s settle
  DISCOVER --> PREFLIGHT_REJECTED: 3 s timeout / spacing / geofence / FOV / clock
  DISCOVER --> TAKEOFF: 5 consecutive full frames, sigma < 2.5 cm
  TAKEOFF --> SETTLE: staggered 0.6 s, 0.30 m/s
  SETTLE --> PLAN: stable 0.5 s
  PLAN --> ACQUIRE: slot assignment + collision-free paths
  ACQUIRE --> WAVE: all in slot
  ACQUIRE --> RECOVERY: tracking error grows
  RECOVERY --> ACQUIRE: local replan
  WAVE --> COMPLETE: wave_seconds elapsed, ramp-down
  COMPLETE --> TRANSITION: another task queued
  TRANSITION --> PLAN
  COMPLETE --> LAND
  WAVE --> LAND: wave of a single task
  LAND --> DONE: touchdown + disarm
  DONE --> [*]
```

A single-task flight goes `WAVE → LAND` directly. Only chained tasks pass through `COMPLETE`. Section 8.2 explains why this matters for how the logger labels runs.

### 3.2 Formation geometry

**Slots.** `planner/geometry.py` generates $N$ slots at hover height $h$.

Line, through centre $\mathbf c$ at heading $\alpha$ with spacing $d$:

$$\mathbf p_j = \mathbf c + \Big(j-\tfrac{N-1}{2}\Big)\,d\,[\cos\alpha,\ \sin\alpha]^{\!\top},\quad j=0..N-1$$

Circle, radius $R$, rotation offset $\alpha$:

$$\mathbf p_j = \mathbf c + R\,[\cos\theta_j,\ \sin\theta_j]^{\!\top},\qquad \theta_j=\alpha+\tfrac{2\pi j}{N}$$

The auto-selected radius makes the neighbour chord equal the requested spacing, plus a 3 cm pad (`AUTO_RADIUS_PAD_M`):

$$R=\frac{d}{2\sin(\pi/N)}+0.03\ \text{m}$$

For $d=0.68$ m this gives $R(4)=0.511$ m (matches the logged `planning_radius_m: 0.5108`), $R(6)=0.710$ m, $R(10)=1.130$ m. A single drone has no neighbour, so `min_circle_radius` returns $d/2$ for $N<2$.

**Choosing pose and assignment.** `choose_formation` searches 7 centre offsets × 12 rotation angles. A candidate is rejected if any slot leaves the inset arena, if the *whole circular orbit* leaves it (not just the sampled slots), if the camera-visible rectangle is violated, or if any pair is closer than the planning clearance of 0.50 m. Among survivors the lowest score wins:

$$\text{score}=\sum_i\lVert \mathbf s_i-\mathbf p_{\pi(i)}\rVert^2 + w_c\,\lVert\mathbf c-\mathbf c_{\text{arena}}\rVert^2 + 0.04\,R^2$$

where $\pi$ is the **Hungarian** assignment (`scipy.optimize.linear_sum_assignment`) minimising total squared travel. Arena-centred candidates are tried first ($w_c=50$); centroid-centred ones ($w_c=0.08$) are only a fallback.

Slot inset: formations must sit inside $\pm(3.0-0.22-0.25)=\pm2.53$ m (`boundary_margin` + `slot_margin_m`), keeping them clear of the controller geofence at $\pm2.78$ m. A 10-drone line at $0.68$ m spacing is $9\times0.68=6.12$ m long, which does not fit along an axis of the 5.06 m inset box, so the planner picks a diagonal orientation (the box diagonal is about 7.2 m). A 10-drone circle has diameter $\approx 2.26$ m and fits easily.

### 3.3 Wave kinematics

The closed-form reference is `SwarmPlanner._wave_reference` (`planner/mission.py:465`). With $w=2\pi/T$ and drone $i$ in slot $s_i$:

$$\text{arg}_i = w\,(t+\delta_i) - \frac{2\pi k\,s_i}{N},\qquad \delta_i=\text{local phase offset (§3.5)}$$

$$z_i = h + A\,r\,\sin(\text{arg}_i)$$
$$\dot z_i = A\big(\dot r\sin(\text{arg}_i) + r\cos(\text{arg}_i)\,\dot{\text{arg}}_i\big)$$
$$\ddot z_i = A\big(\ddot r\sin + 2\dot r\cos\,\dot{\text{arg}} + r(-\sin\,\dot{\text{arg}}^2+\cos\,\ddot{\text{arg}})\big)$$

The envelope $r(t)$ is a **quintic** $10x^3-15x^4+6x^5$ with $x=t/T_r$, $T_r=3$ s. It has zero velocity and acceleration at both ends, so the wave starts and stops without a command step. It is shared by all drones: per-drone phase corrections cannot make drones start the wave at different times (comment at line 473). The stop ramp mirrors the start ramp: $r_{\text{total}} = r_{\text{up}}(1-s_{\text{down}})$.

Steady-state peaks with the shipped values $A=0.22$ m, $T=6$ s:

$$\lvert\dot z\rvert_{\max}=A w = 0.230\ \text{m/s},\qquad \lvert\ddot z\rvert_{\max}=A w^2 = 0.241\ \text{m/s}^2$$

**Circle rotation.** The circle also spins: $\theta_i = \alpha + 2\pi s_i/N + \phi(t)$, with $\omega_{\text{rot}}=2\pi/18=0.349$ rad/s, spun up over 5 s with its own quintic-integral profile (`smooth_rotation`). Tangential speed is $R\omega_{\text{rot}}$ and centripetal acceleration $R\omega_{\text{rot}}^2$:

| N | R (m) | Speed (m/s) | Centripetal (m/s²) | Combined speed bound with wave | Limit |
|---|---|---|---|---|---|
| 4 | 0.511 | 0.178 | 0.062 | 0.29 | 0.55 |
| 6 | 0.710 | 0.248 | 0.087 | 0.34 | 0.55 |
| 10 | 1.130 | 0.395 | 0.138 | 0.46 | 0.55 |

These are my derived values from the formulas above, with the vector sum bounded by $\sqrt{v_{xy}^2+\dot z^2}$. They are not logged numbers. The planner enforces the real check itself.

**Feasibility gate.** `nominal_wave_peaks` (line 62) samples the start-up and one steady period at 36 phase values and returns the *true* peak speed and acceleration. `_nominal_wave_valid` refuses to start a wave that exceeds `velocity_max=0.55` m/s or `accel_max=0.70` m/s², or a circle wave with a non-integer $k$. The earlier bound summed the per-term maxima as if they coincided and wrongly refused feasible waves (for 0.32 m / 6 s it claimed 0.98 m/s² against a true peak near 0.4 m/s²). Fixing that is why amplitudes up to 0.32 m now run (`fix_A0.32_20261113_200152`, `COMPLETED`).

### 3.4 Acquisition: from the ground into formation

`planner/mission.py::_plan` hands the start layout to `planner/acquisition_planner.py::plan_acquisition`, which tries planners from cheapest to most conservative (`docs/V5_PLANNER_AND_CLOCK_SYNC.md` §1). Nothing is returned unless every pair of routes passes `paths.paths_clear_over_time`.

| Tier | Method | Notes |
|---|---|---|
| 0 | Degraded input (drones already too close or outside arena) | falls to v4 planners |
| 1 | `direct` — everyone flies straight at once | solves most layouts; logged as `planner_tier: 'direct[margin]'` in `land_circle` |
| 2 | `cbs` — Conflict-Based Search on a grid, 9 resolutions × 0.35 s | first with extra clearance, then plain |
| 3 | `cbs_deep` — 2 resolutions × 1 s | |
| 4 | `prioritized` — one drone at a time, 86 priority orders | lowest start delay wins |
| 5 | v4 `plan_transition`, then `plan_transition_adaptive` | final fallback |

Acquisition flies at $v_{acq}=0.22$ m/s, $a_{acq}=0.40$ m/s², slower than the wave envelope, with 0.12 m extra safety margin. Paths are quintic segments (`paths.py`).

**Offline benchmark** (`tools/planner_benchmark.py`, every plan re-verified outside the planner, zero unsafe plans in any suite):

| Suite | Layouts | Solved v4 / zip / integrated | Mean makespan (s) | Median planning time (s) |
|---|---|---|---|---|
| Mission arena, random start, n=4..10 | 140 | 140 / 140 / 140 | 20.35 / 19.99 / **19.18** | 3.50 / 7.53 / **0.87** |
| Mission arena, line↔circle, n=4..10 | 112 | 112 / 112 / 112 | 14.03 / 14.25 / **13.93** | 4.65 / 11.20 / **2.20** |
| Mission arena, n=1..3 | 60 | 60 / 60 / 60 | 19.35 / 19.33 / **19.27** | 0.10 / 0.66 / **0.06** |
| Compact 3×3 m, random, n=4..10 | 165 | 159 / 160 / 160 | 5.84 / 6.09 / **5.64** | 3.02 / 4.33 / **2.94** |
| Compact 3×3 m, line↔circle, n=4..10 | 64 | 61 / 61 / 61 | **4.39** / 5.37 / 4.64 | **0.60** / 7.42 / 4.06 |

"zip" is the externally delivered optimized planner (`interiit_optimized_planner.zip`); "integrated" is what is now in the repo. Planning times were taken with 12–14 planners running in parallel, so they are pessimistic and comparable only to each other. Start-delay p95: 16.43 s (v4), 5.38 s (zip), 2.85 s (integrated).

**Known weak spot (from the same document):** in the compact arena with chained formations, v4 is slightly faster and plans faster, because the ladder spends its CBS budget before reaching the tier that solves those layouts. The delivered planner's own report recorded 17/20 against v4's 18/20 on a chained closed-loop stress test; closed-loop behaviour of the integrated planner was **not** benchmarked.

Mid-mission replans (`replan_after_recovery`, `resume_after_hold`) deliberately still use the v4 planners. The new tiers move every drone at once, which is exactly what `AcquisitionSafety` reacts to right after a RECOVERY.

### 3.5 Time synchronisation across drones

There are three distinct meanings of "synchronised" in this system, and each has its own mechanism.

**(a) One shared mission clock.** All drones evaluate the wave at the same $t$. The planner never gives a drone its own clock except through the bounded correction below.

**(b) Relative phase recovery.** If one drone lags its reference, the swarm does *not* stop. `planner/phase_sync.py::LocalPhaseCoordinator` nudges **virtual clocks** by a few percent, solved as one centralised problem:

1. *Lag estimate.* Project each drone's error onto the tangent of its nominal trajectory with position-and-velocity weighted least squares:
$$\hat\tau_i=\frac{\mathbf v_i^{\top}\mathbf e_{p,i}+T^2\,\mathbf a_i^{\top}\mathbf e_{v,i}}{\lVert\mathbf v_i\rVert^2+T^2\lVert\mathbf a_i\rVert^2+\epsilon},\quad T=0.30\ \text{s}$$
with a noise dead-band $\max(0.035,\ 0.65\,\sigma/\sqrt{\text{energy}})$ s and a clip at $\pm0.45$ s. Near a crest the velocity vanishes; the acceleration term keeps timing observable.
2. *Remove the common mode.* $\tilde\tau_i=\tau_i-\bar\tau$, because the PIDs own collective error.
3. *Gain schedule.* $u_i=\operatorname{sign}(\tilde\tau_i)\min\!\big(0.24,\ 0.115\,(e^{3.5\,x_i^2}-1)\big)$, $x_i=\min(\lvert\tilde\tau_i\rvert/0.25,1)$. The source calls this "a bounded gain schedule, not a physical error law".
4. *One QP* (SLSQP) over all rate corrections $d_i$:
$$\min_{\mathbf d}\ \tfrac12\Big(\lVert\mathbf d-\mathbf d^\star\rVert^2+0.12\lVert\Delta\mathbf d\rVert^2+0.15\lVert\boldsymbol\delta+\Delta t\,\mathbf d\rVert^2+0.08\lVert N\mathbf d\rVert^2\Big)\ \ \text{s.t.}\ \ \textstyle\sum_i d_i=0$$
with $|d_i|\le0.24$, slew $\le0.55\ \text{s}^{-1}$, and offset $|\delta_i|\le0.15$ s. The bound also reserves braking distance before the offset budget is hit. For circles, adjacent drones keep an angular gap of at least $2\arcsin\!\big(c/(2R)\big)$ with $c=0.50$ m.

Because the corrections sum to zero, the **average clock is preserved**. Because it is one global solve, no two drones can request conflicting corrections. If no valid allocation exists, `CoordinationInfeasible` is raised and the planner stops the wave.

**(c) GCS ↔ drone clock offset** (added in v5). Safety gates compare timestamps (state age, heading age, reference age), so the GCS must know each drone's clock offset. `state_layer/clock_sync.py` uses the classic NTP exchange:

$$\hat\theta=t_{\text{drone}}-\frac{t_{\text{send}}+t_{\text{recv}}}{2},\qquad \lvert\theta-\hat\theta\rvert\le\frac{t_{\text{recv}}-t_{\text{send}}}{2}$$

The estimate is the median offset of the 4 fastest probes in a 32-probe window; uncertainty is half their slowest round trip plus one clock tick. The offset is **applied only if larger than its own uncertainty**, so identical clocks are never "corrected" by noise. A drone is "synchronised" when:

| Condition | Limit |
|---|---|
| Probes answered | ≥ 8 |
| Offset uncertainty | ≤ 20 ms |
| Spread of best offsets | ≤ 10 ms |
| Latest probe age | ≤ 5 s (refresh before arming) |
| Probes discarded as unusable | round trip > 100 ms |

`clock_sync` is a start condition of the executive, and `PREFLIGHT_CLOCK_SYNC` rejects arming. **[SIM]** result in `land_circle`: 32 probes per drone, 0 rejected, offset 0.0 ms, uncertainty 10.0 ms (this is the simulated clock tick, `clock_resolution_s`). Demonstration: `./run_v4_mission.sh --no-gui drone_clock_offset_s:=0.5,-0.3,1.0,0.0`.

**[PENDING HW]** On a real Pluto the reply must come from the drone link. A drone that cannot report its clock still yields the link delay (a reply without `drone_time_s`), which is what arrival-time stamping needs. No real clock measurement exists yet.

### 3.6 Scalability to 10 drones

The stack was made size-agnostic on purpose. `swarm_size.py` is the single source of truth, and every limit check goes through `check_drone_count()` instead of hard-coding "4..10". `min_flying_drones(n)=min(4,n)` decides when the swarm must land after losses.

| Abstraction | How it scales |
|---|---|
| IDs | `D1..DN` from `drone_ids`; `controller.yaml` default is `[D1..D4]`, the launch file builds the list from `-n` |
| Geometry | closed form in $N$ (§3.2); radius grows as $1/\sin(\pi/N)$ |
| Assignment | Hungarian, $O(N^3)$, negligible at $N\le10$ |
| Phase step | $2\pi k/N$; $k$ must be an integer on a circle |
| Safety QP | one coupled problem over all drones, with union-find conflict clusters (§5.4) |
| Phase QP | one $N$-variable QP |
| Tests | `tests/test_swarm_size_and_options.py`, `tests/planner/test_planner_small_swarms.py`, `tests/controller/test_small_swarms.py` |

**Evidence at N=10 [SIM]:** `matrix_n10_circle` completed (min separation 0.610 m), and `fix_n10_both_1x_40` reached `MISSION_COMPLETED`. But `fix_n10_both_1x` ended in a fault landing after a near-collision of 0.261 m, and n=10 results were noise-sensitive before the slot-margin repair (§7.6). Reliability at N≥5 is **not established**; seeds per size are too few.

---

## 4. External vision-based localisation pipeline

> Everything in this section describes a **simulated** camera and a **simulated** world. The algorithms are real (OpenCV ArUco, `calibrateCamera`, `solvePnP`), but they are validated on rendered images, not on a real lens. The source says so in its own docstring: "they validate the algorithms, NOT a real lens".

### 4.1 Frames and conventions

| Frame | Definition |
|---|---|
| World / `map` | ENU. Origin on the ground directly under the camera centre; $z=0$ is the floor |
| Camera | OpenCV optical frame, camera at about 5.01 m, looking down (`NADIR`) |
| Body | FLU (x forward, y left, z up) |

The camera model is 1280×960, horizontal FOV 100°, mild distortion, 20 Hz (**[PROVISIONAL]**, "not any real lens"). Camera height is the launch argument `camera_height_m`, default 5.01.

### 4.2 Calibration from images only

`state_layer/rgbd_perception.py` estimates the camera model without reading simulator truth:

| Step | Method | Output |
|---|---|---|
| Intrinsics | `cv2.calibrateCamera` over 18 rendered chessboard views, tilted and spread over the FOV | $K$, distortion $D$ |
| Extrinsics | `cv2.solvePnP` over surveyed floor ArUco tags at known $(x,y,0)$ | $R_{cw}$, camera centre $C$ |
| Depth bias | median(measured floor depth − expected floor depth) over several frames | `depth_bias_m` |

Eight surveyed floor tags are used (`FLOOR_TAGS` in `mission/executive.py`). They show up in the perception report as marker IDs 40–47, counted as "unknown_marker_ids" because they are not drones. Calibration is cached in `~/.ros/swarm_v4/` after the first run (about 1 minute).

Run `land_circle` logged the calibration error against truth, **evaluation only**: camera position error $(-4.5,\ 7.8,\ -14.7)$ mm, rotation error $0.07^\circ$, depth bias estimate 12.6 mm. Depth *scale* error is unobservable from a floor plane and is not corrected (stated in `STATUS_AND_LIMITATIONS.md`).

### 4.3 Detection to world position

For a detected marker with centre pixel $(u,v)$ and median depth $d$ taken inside a shrunk marker polygon (with outlier and occlusion rejection and a size-versus-depth consistency check):

$$\begin{bmatrix}x_n\\y_n\end{bmatrix}=\operatorname{undistort}_{K,D}(u,v),\qquad \mathbf P_c = (d-b_d)\begin{bmatrix}x_n\\y_n\\1\end{bmatrix},\qquad \mathbf P_w=R_{cw}^{\top}\mathbf P_c + C$$

where $b_d$ is the calibrated depth bias. The code is `EstimatedCamera.pixel_to_ray` and `cam_to_world`. The marker plane is then lowered by the design constant `MARKER_HEIGHT_ABOVE_COM_M = 0.015` m to the airframe centre. The marker side is 0.16 m (`MARKER_SIDE_M`, "hypothetical, to be measured"). Per-axis $\sigma$ combines the depth noise model (sd $0.005+0.002\,z^2$ m) with the calibration error (`sigma_xy_m = 0.010`, `sigma_z_m = 0.005`).

### 4.4 Drone identity association

Marker ID → radio ID is a fixed table. Two guards stop swapped identities:

1. **Takeoff identity check.** `IdentityMonitor` compares *when each drone was commanded to lift off* with *when its marker actually rose*. A mismatch lands the swarm. Covered by `vision_identity_swap_at_takeoff` (expected `PREFLIGHT_REJECTED`).
2. **Preflight uniqueness.** All markers must appear in 5 consecutive frames.

**Known gap.** An identity swap *in flight* is not detected in time; `IdentityMonitor` only checks during takeoff. The outcome is a flyaway, single-drone disarm at altitude, and hard landings (`STATUS_AND_LIMITATIONS.md`). The scenario `vision_identity_swap_midflight` is labelled "Hard case — likely `FAULT_LANDING`" and has no run folder.

### 4.5 Fusion and latency compensation

`state_layer/filter_core.py` (707 L) runs one **11-state** filter per drone:

$$\mathbf x=[x,y,z,\ v_x,v_y,v_z \mid b_{\text{baro}},\ b_{\text{cam2}},\ b_{\text{vario}},\ b_{a_x},\ b_{a_y}]^{\top}$$

The ArUco camera (`cam1`) is the absolute reference. Every other source (barometer, vertical-speed "vario", accelerometer, optional second camera) has its bias estimated *against* it, and is trusted only while it stays consistent with it. The motion model is constant velocity with white-acceleration process noise (base $\sigma_a$: xy 1.0, z 0.6 m/s²).

**Out-of-order and delayed packets.** Each measurement is a `Packet(channel, t_sample, t_receive, xyz, sigma, quality, ...)` where `t_sample` is the **physical capture time** in the same clock domain as "now". The estimator keeps a 1 s history sorted by capture time. A late packet makes the filter rewind to a cached snapshot and replay forward ("fixed-lag replay"). A measurement is thereby applied at the instant it was taken, not when it arrived. This is the latency compensation mechanism, and it is exact for a linear model. (The README's wording: "Frames are stamped with the capture time of the truth sample they show; the estimator applies measurements at capture time, not arrival time.")

**Command-delay prediction.** The estimator then predicts to $t+0.03$ s, the planner generates the reference for $t+0.03$ s, and the controller computes the command for $t+0.03$ s. The 0.03 s is `control_lead_s` (planner) = `command_delay_s` (controller) = launch `lead`. They must match; the controller must **not** extrapolate the state a second time (`State.at()` in `core.py` only advances by `max(0, t − stamp)` and rejects stamps outside a small window, so an already-predicted state is not shifted again).

**Adaptation.**

| Mechanism | Parameters |
|---|---|
| Process noise grows when innovations are large | ×1.25 per update while smoothed NIS > 2.0; ×1.005 decay below 0.9; cap ×25 |
| Outlier gate | NIS > 16 |
| Baro/vario trust | variance inflates when they disagree with camera (cap ×25) |
| Persistent rejection | 6 consecutive xy rejections, 8 camera rejections → widen covariance to re-acquire |
| Baro re-zero | 6 consecutive same-sign baro rejections |

**Measured latency in simulation** (`land_circle`, 912 camera frames): processing 6.7 ms mean (8.9 max); capture-to-detection 39.7 ms mean, 40.0 ms p95. The camera model *allows* 55 ± 8 ms (**[PROVISIONAL]**); the observed 40 ms is bounded by the vision pacer (§4.7), not by physics. RC transport: 2.5 ms mean, 10 ms max.

Rewind cost is not measured separately in the logs; the per-tick compute time is reported by the controller (§5.7) but I found no per-update estimator timing in the run records.

### 4.6 Heading

The estimator publishes an identity quaternion with huge rotational covariance on purpose. Yaw comes from a separate `/swarm/<id>/heading` input (the IMU, in simulation). **Vision does not estimate yaw** (all docs and the report `notes` field say so).

`SwarmController._command` rotates the desired world acceleration into the body frame by measured yaw and **holds** the yaw the drone had; it flies sideways or backwards rather than turning first. `tests/controller/test_heading_alignment.py` checks 8 nose directions × 6 destination directions against the plant's independent RC mapping.

### 4.7 Stale and dropped frames

Three layers, from the sensor side up:

| Layer | Mechanism | Threshold |
|---|---|---|
| Pacer (simulation) | Physics may not step more than `max_lag_s` past the oldest unprocessed frame; a frame pending > `stale_wall_s` of wall time is dropped so a lost frame cannot freeze the sim | 0.04 s / 2.0 s |
| Estimator | Source age limits; status labels | `cam1` max age 0.18 s; TRACKING ≤ 0.12 s, DEGRADED ≤ 0.40 s, LOST ≥ 0.75 s (xy); z lost 0.95 s |
| Supervisor | Detection-gap ladder | coast 0.30 s → HOLD 0.70 s → drone LANDs 1.20 s; a HOLD not clearing in 6.0 s lands everyone |
| Controller | Input age gates | state packet ≤ 0.15 s, reference ≤ 0.12 s, heading ≤ 0.15 s |

**Fault tests [SIM]** (7 of the 34 scenarios have run folders):

| Scenario | Fault | Observed |
|---|---|---|
| `preflight_hide_camera` | camera dark from t=0 | `PREFLIGHT_REJECTED`, `PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_3S` (3.0 s) |
| `vision_camera_blackout_long` | camera off 4 s | `PERCEPTION_COAST` at gap 0.31 s → `PERCEPTION_GAP` HOLD at 0.37 s → `FAULT_LANDING_COMPLETED` |

---

## 5. Closed-loop control and drift correction

### 5.1 Architecture

```mermaid
flowchart TB
  REF["Reference p_ref, v_ff, a_ff<br/>(planner, 50 Hz, group-atomic)"] --> OUT
  EST["Estimate p_hat, v_hat<br/>(predicted to t_a)"] --> OUT
  OUT["Outer loop · 25 Hz<br/>P on position → velocity correction"] --> IN
  EST --> IN
  IN["Inner loop · 50 Hz<br/>PI + filtered D on velocity → a_nom"] --> QP
  QP["Coupled safety QP · tiers 0/1/2<br/>separation, geofence, accel limits"] --> MAP
  MAP["World a → body roll/pitch/thrust<br/>using measured yaw"] --> RC
  RC["Quantise → RC [roll,pitch,yaw,thr]<br/>re-verify after rounding"] --> LINK["RC link (delay, jitter, loss)"]
  LINK --> PLANT["Plant / drone"]
  PLANT --> EST
```

The PID owns *tracking error*. Planner phase offsets own *swarm timing*. The PID does not run a second phase clock or adjust wave speed (`docs/controller/README.md` §5).

### 5.2 Control law

Let $t_a$ be the actuation time and $\delta=t_a-t_{\text{est}}$.

**State and reference at actuation time**

$$\hat{\mathbf p}(t_a)=\hat{\mathbf p}+\max(0,\delta)\,\hat{\mathbf v},\qquad \mathbf p_{\text{ref}}(t_a)=\mathbf p_r+\tau\mathbf v_r+\tfrac12\tau^2\mathbf a_r,\ \ \tau=t_a-t_r$$

**Outer (position) loop**, componentwise gains:

$$\mathbf e_p=\mathbf p_{\text{ref}}-\hat{\mathbf p},\qquad \mathbf v_{sp}=\operatorname{clamp}\big(\mathbf v_{ff}+K_{pp}\,\mathbf e_p+K_{ip}\!\int\!\mathbf e_p\big)$$

**Inner (velocity) loop** with derivative taken on the *measured* signal, so reference steps cause no derivative kick:

$$\mathbf e_v=\mathbf v_{sp}-\hat{\mathbf v},\qquad \mathbf a_{nom}=\mathbf a_{ff}+K_{pv}\,\mathbf e_v+K_{iv}\!\int\!\mathbf e_v - K_{dv}\,\operatorname{LPF}_{\tau}\!\big(\dot{\hat{\mathbf v}}\big)$$

The planner's $\mathbf a_{ff}$ matters: it is what lets a 6 s wave be tracked at centimetre level.

**Body-frame mapping**, with $\mathbf a_s$ the safe acceleration and $\psi$ the measured yaw:

$$\begin{bmatrix}a_{bx}\\a_{by}\end{bmatrix}=R_z(-\psi)\begin{bmatrix}a_{sx}\\a_{sy}\end{bmatrix},\quad \frac{T}{m}=\big\lVert[a_{sx},a_{sy},g+a_{sz}]\big\rVert$$
$$\phi=\arcsin\!\Big(\frac{-a_{by}}{T/m}\Big),\quad \theta=\operatorname{atan2}\big(a_{bx},\,g+a_{sz}\big),\quad \dot\psi_{cmd}=\operatorname{clip}\big(K_{\psi}\,\mathrm{wrap}(\psi_{ref}-\hat\psi),\pm0.7\big)$$

Tilt is capped at 12° (`max_tilt_deg`). The yaw reference defaults to the yaw at the first valid controller step (yaw hold).

**RC mapping — [PROVISIONAL], a local linearisation, not calibrated:**

$$\text{roll}=1500+350\,\phi,\quad \text{pitch}=1500+350\,\theta,\quad \text{yaw}=1500+100\,\dot\psi,\quad \text{thr}=1500+75\big(\lVert\mathbf a+g\hat{\mathbf e}_z\rVert-g\big)$$

clipped to `rc_min=1150`, `rc_max=1850`. Saturation is rejected rather than silently changing control authority.

### 5.3 Gains and the 13 November retune

Source: `config/drone_params.yaml` `pid:` and `controller/core.py::Config`.

| Parameter | Before (`Config`, ≤ `c86722d`) | After (`7938c8a`) | Unit |
|---|---|---|---|
| `pos_kp` [x, y, z] | 1.25, 1.25, 1.15 | **2.0, 2.0, 1.1** | 1/s |
| `vel_kp` | 2.1, 2.1, 1.8 | **1.25, 1.25, 1.9** | 1/s |
| `vel_ki` | 0.5, 0.5, 0.5 | **0.15, 0.15, 0.45** | 1/s² |
| `vel_kd` (on measured accel) | 0, 0, 0 | **0.2, 0.2, 0.4** | s |
| `outer_hz` | 10 | **25** | Hz |
| `derivative_filter_tau_s` | 0.06 | 0.06 | s |
| `int_accel_limit_xy / z` | 0.25 / 0.30 | 0.25 / 0.30 | m/s² |
| `yaw_kp`, `yaw_rate_max` | 1.7, 0.7 | 1.7, 0.7 | 1/s, rad/s |

The commit comment gives the measured reason: the estimator's velocity lags truth by about **0.16 s in xy and 0.30 s in z**, so the old gains over- and under-shot, with "a sustained ~±5 cm, ~2.2 s altitude limit cycle and xy overshoot". The fix keeps the *position* loop stiff (position is predicted and lag-free) and softens the loop that sits on the lagged *velocity*. In z, damping comes from the measured-acceleration D term rather than extra velocity gain.

> **Stand-in plant.** All gains were tuned against `RigidBodyQuad` plus the simulated estimator. The source repeats "Stand-in plant → MUST be re-tuned on hardware".

### 5.4 Drift compensation

Drift sources and the mechanism for each:

| Drift | Mechanism | Evidence |
|---|---|---|
| Hover-throttle error, battery sag, mass error | Velocity-loop integral $K_{iv}$; its authority is capped as an **acceleration** contribution (0.25 xy, 0.30 z m/s²), not as a state | V2.1 fix #3 |
| Wind, steady offset | Same integral | `wind_steady` expected `COMPLETED` ("integral action"); no run folder |
| Integrator wind-up under saturation | Integrators freeze when the safety layer intervenes or acceleration saturates; slow bleed ($\tau=5$ s) **only for the affected drone** | V2.1 fix #4 |
| Short blocks or phase changes | `reset(keep_trim=True)`; trim cleared only after `integral_keep_s = 1.0` s without a good tick | V2.1 fix #5 |
| Barometer drift or jump | Baro bias is a filter state estimated against the camera | `sensor_baro_jump_one` (no run folder) |
| Accelerometer offset | $b_{a_x}, b_{a_y}$ states, self-calibrated against the camera | `filter_core.Config` |
| Camera position bias | Extrinsic calibration against 8 floor tags | §4.2 |
| Relative phase drift between drones | Centralised bounded virtual-clock QP | §3.5 |

The V2.1 review on a closed-loop bench (`tests/controller/test_pid_fixes.py`, `examples/closed_loop_bench.py`) recorded, same plant, before → after: **hover RMS 6.7 cm → 0.6 cm; Z-wave RMS 6.8 cm → 1.1 cm; max Z error 10.6 cm → 1.7 cm.** That bench used a stand-in plant and predates the git history.

### 5.5 Multi-rate scheduling

The position loop runs on every second inner tick (25 Hz against 50 Hz); the ratio must be a positive integer, checked in `Config.__post_init__`. The outer integral updates on measured elapsed time only on scheduled outer ticks, and only if no safety or actuator limit intervened. A gap larger than `max_inner_gap_s = 0.050` or `max_outer_gap_s = 0.160` **blocks** candidates and resets held commands rather than pretending only 20 ms passed. A unit test asserts 51 inner and 11 outer ticks in one second at the original 50/10 setting.

### 5.6 Why the outer loop moved from 10 to 25 Hz

The comment in `core.py`: "was 10 Hz: the 100 ms hold added lag to the outer loop". A held position correction that is up to 100 ms old is a phase lag inside the loop. At 25 Hz the hold is at most 40 ms. I have no isolated A/B run changing only `outer_hz`; the tuned result in §7.7 mixes the rate change with the gain changes.

### 5.7 Telemetry and visualisation

| Tool | Role | Source |
|---|---|---|
| `logger_node` | Per-run folder: `timeseries.csv`, `summary.txt`, `console.log`, `mission_v4_n*_report.json` | `nodes/logger_node.py` (465 L) |
| `metrics_node` | Live tracking RMSE, min separation, max position error (uses truth) | `/swarm/metrics` |
| `summary.txt` | Per-phase table: samples, time, mean/max error, max tilt, min separation; per-drone maxima; controller status counts | |
| `/swarm/control_status` | Per tick: status, reason, min distance, whether safety modified a command, tier, QP diagnostics, `diagnostics.dt_inner_s`, `dt_outer_s`, input rate p95/p99, observation ages | `controller/ros_node.py`, `timing.py` |
| PyBullet 3-D window | Bright line = actual path; dark line and ball = desired path. Runs in its own process, so closing it does not stop the flight | `nodes/pluto_viewer.py` |
| Gazebo Harmonic window | Render-only viewer (`--gazebo`); adds arena edge, flight limit, axes, camera box | `nodes/gazebo_viewer.py` |
| RViz | Desired vs actual paths (`--rviz`) | `v4_path_viz_node.py` |

The Gazebo decision was explicit: physics stays in `v4_plant_node`. Replacing it "would drop the link model, the fault injection and the controller tuning that every result here depends on" (`V5_PLANNER_AND_CLOCK_SYNC.md` §4).

Per-tick compute time is also logged: plant physics p50 0.04 ms, p99 5.14 ms (`land_circle`). The controller measures its own compute time and suppresses output if it exceeds the tick budget (`compute_deadline_s`). That is a deadline *check*, "not a real-time scheduler".

---

## 6. Safety mechanisms and fault handling

Safety is layered, with each layer able to override the one above it. All thresholds below are from source; all are **[PROVISIONAL]** until measured on hardware.

```mermaid
flowchart TB
  A["1. Preflight gates<br/>(executive, before arming)"] --> B["2. Planner safety<br/>(AcquisitionSafety, path validation, phase-QP limits)"]
  B --> C["3. Supervisor<br/>CONTINUE → HOLD → LAND → DISARM, independent of the executive"]
  C --> D["4. Controller safety QP<br/>tier 0 → 1 → 2, plus input validity gates"]
  D --> E["5. Plant failsafe<br/>(ASSUMED: level + descend after 0.6 s RC loss)"]
```

### 6.1 Preflight validation

Executed in `DISCOVER` (`nodes/v4_executive_node.py` lines ~410–445). Arming is refused unless **all** hold:

| Check | Limit | Failure reason |
|---|---|---|
| Every marker seen in consecutive frames | 5 frames (`preflight_frames`) | `PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_3S` |
| Position uncertainty of every drone | $\sigma<2.5$ cm | same timeout |
| Ground spacing | ≥ 0.84 m (`min_start_sep_m`) | `PREFLIGHT_START_SPACING` |
| Inside geofence | ±2.78 m | `PREFLIGHT_GROUND_GEOFENCE` |
| On the ground | $\lvert z\rvert<0.08$ m | `PREFLIGHT_NOT_ON_GROUND` |
| Chosen formation fits camera field of view | per planner `camera_wave_bounds_xy` | `PREFLIGHT_FORMATION_FOV` |
| GCS–drone clocks synchronised | §3.5 limits | `PREFLIGHT_CLOCK_SYNC` |
| Camera, perception, supervisor, controller alive | + 2 s settle | stays in `WAIT_SENSORS` |

Takeoff then staggers arming 0.6 s apart, climbs at 0.30 m/s with a trapezoidal profile (0.40 m/s²), and `IdentityMonitor` verifies the right marker rose.

### 6.2 Collision avoidance and minimum separation

The distances form a ladder. Each inner threshold sits below the outer one on purpose, so noise cannot latch an alarm:

| Distance | Value | Role |
|---|---|---|
| Ground start spacing | 0.84 m | preflight |
| Formation spacing | 0.68 m | nominal |
| Planning clearance | 0.50 m | planner rejects anything tighter |
| Controller tier-0 `nominal_sep` | 0.42 m (+ $3\sigma$ term) | comfort |
| Supervisor `hard_sep_m` | 0.36 m | forces HOLD |
| Controller `hard_sep` (tier 1) | 0.36 m (+ $1\sigma$) | hard |
| Physical separation | 0.35 m | **project value, not an official 20 cm PS number** |

`PlannerConfig.check()` asserts the consistency: the runtime gate (structural separation + pad 0.06 + $3\sqrt2\times0.012$) must not exceed the planning clearance. A lesson from V2.1 fix #2 is encoded here: with `nominal_sep = 0.50 + 3σ` the controller blocked a swarm sitting on the planner's own slots once σ reached 1.5 cm.

**Predictive constraint in the controller.** For a pair with $\mathbf r=\mathbf p_i-\mathbf p_j$, $\mathbf v=\mathbf v_i-\mathbf v_j$, lookahead $\tau$ and actuator lag $L$:

$$\mathbf r_{\text{future}}=\mathbf r+\tau\mathbf v+\tfrac12\max(0,\tau-L)^2(\mathbf a_i-\mathbf a_j),\qquad \hat{\mathbf n}\cdot\mathbf r_{\text{future}}\ge d_{\text{safe}}$$

sampled at 0.10, 0.22, 0.45 and 0.80 s (`prediction_horizon_s = 0.80`, `actuator_lag_s = 0.025`). The constraints are linear in the accelerations, so all drones are solved **together** in one small problem; this avoids pairwise "you speed up, I slow down" deadlocks. Downwash is handled by enforcing XY clearance (`downwash_xy_m = 0.33`) when vertical separation is under `downwash_vertical_m = 0.80`. Geofence and acceleration limits are rows of the same problem.

**Three tiers (v4 repair).** The v3 gate raised `QP_INFEASIBLE` and aborted the mission when clearance rows could not be met.

| Tier | Behaviour |
|---|---|
| 0 | Comfort clearance |
| 1 | Hard clearance |
| 2 | Max-min-margin LP, best effort, **always flagged `emergency=True`**; acceleration rows stay hard |

Every returned command is re-verified, including after integer RC rounding (the QP rows are tightened by half an RC count so the re-check cannot fail on the boundary: V2.1 fix #1, previously ~50 % of interventions ended `POST_MAPPING_SAFETY_VIOLATION`). `diagnostics/qp_fuzz_v4.py` is cited as 300 random encounters with 0 exceptions and 0 verification failures. **That script is not in this repo snapshot** (see §7.1 note).

**Honest limit, from `STATUS_AND_LIMITATIONS.md`:** the gate is "a sampled, linearised prospective-clearance gate, not a control barrier function and not a proof of collision avoidance".

### 6.3 Geofencing

| Boundary | Value | Action |
|---|---|---|
| Planner arena | ±3.0 m, z 0.20–2.4 m, `boundary_margin` 0.22 | slot selection, path validation |
| Slot inset | + `slot_margin_m` 0.25 → ±2.53 m | keeps formations off the controller fence |
| Controller fence | x, y ±2.78 m; z 0.42–2.18 m | QP rows |
| Supervisor operating area | ±2.78 m; z −0.10–2.20 m | outside by > 0.10 m → that drone **LANDs** |
| Supervisor kill margin | outside by > 0.80 m | that drone **DISARMs** (flyaway) |
| Attitude | tilt ≥ 40° → LAND; ≥ 60° → DISARM | single drone |

### 6.4 Supervisor ladder

`controller/supervisor.py` (423 L). Swarm mode latches `CONTINUE → HOLD → LAND`. Per-drone modes are `NOMINAL / HOLD / LAND / DISARMED`.

| Trigger | Response |
|---|---|
| Estimated separation < 0.36 m | HOLD; still < 0.36 m after 0.8 s → LAND all |
| Controller tier-2 emergency | HOLD immediately; persisting 2.0 s → LAND all |
| Controller `BLOCKED` for 25 ticks | HOLD |
| Controller `BLOCKED` for 100 ticks | LAND |
| Detection gap > 0.30 / 0.70 / 1.20 s | coast / HOLD / that drone LANDs |
| $\sigma$ > 0.12 m | drone degraded; planner reports `BLOCKED` → HOLD |
| HOLD cannot clear in 6.0 s | LAND all |
| HOLD cleared for 1.0 s | may release; executive may resume up to 3 times, then LAND |
| Fewer than `min(4,N)` drones flying | LAND all |
| No RC uplink acknowledgement for 0.5 s | `RC_LINK_LOSS` flag — **cannot act** |
| Mission reference older than 0.08 s | not forwarded |
| Touchdown confirmed | DISARM (only after touchdown, or the single-drone cases above) |

DISARM is deliberately limited. The v3 gate disarmed every motor at altitude on any ordinary fault; the v4 supervisor disarms only after confirmed touchdown, or for a single drone beyond the tilt or flyaway limits.

### 6.5 Landing safety

LAND uses a smooth sink profile (`FaultSupervisor._land_ref`, added in `7938c8a`):

$$v(h)=v_{td}+(v_{s}-v_{td})\big(1-e^{-h/h_0}\big),\qquad v_s=0.25,\ v_{td}=0.08\ \text{m/s},\ h_0=0.25\ \text{m}$$

giving about 0.25 m/s high up, 0.17 at 0.3 m, 0.12 at 0.1 m, 0.08 at contact. The descent fades in over 0.8 s (smoothstep), and the reference is never allowed more than 0.12 m below the drone (so a lagging drone is not dragged into a dive). The reference floor sits at $z=-0.08$ m so the drone is pressed down after contact. Disarm requires $z<0.06$ m, speed $<0.05$ m/s (kept below the 0.08 m/s touchdown sink so the drone never disarms while still descending), for 0.40 s. A drone with no valid camera state descends open-loop at 0.18 m/s.

### 6.6 Failsafe behaviour for dropouts [SIM, assumptions flagged]

| Dropout | Behaviour | Observed |
|---|---|---|
| Camera dark in preflight | `PREFLIGHT_REJECTED` | 3.0 s |
| Camera off 4 s in flight | coast → HOLD → LAND | `FAULT_LANDING_COMPLETED`, `fix_camblackout` |
| One drone's RC lost 0.4 s (below failsafe) | absorbed | `COMPLETED`, `scenario_link_rc_blackout_short_one_20261111_140210` |
| One drone's RC lost 3 s | that drone lands; swarm then below 4 flying → land all | `FAULT_LANDING_COMPLETED` |
| Estimator uncertainty spike (tilt kick 63°) | `SIGMA_HIGH` → planner `BLOCKED` → HOLD → LAND | `FAULT_LANDING_COMPLETED`, max tilt 36.9° |
| Controller `BLOCKED` | emits **no command**; `fallback_hover_on_block: True` in the launch config | but see below |

**The RC-loss failsafe is an assumption.** The plant models "level + gentle descent after 0.6 s" (`RigidBodyQuad.failsafe_timeout_s`). The real Pluto firmware behaviour is **unverified**. The supervisor can only *flag* a lost uplink (`RC_LINK_LOSS … airframe failsafe unknown (UNVERIFIED)`); it cannot command a drone whose link is down. And `BLOCKED` producing no output does not stop an airborne drone. The hardware bridge therefore needs its own watchdog and hold policy (§8.6).

---

## 7. Engineering evolution: iterations, failures and root causes

### 7.1 Chronology

Six commits exist, all on 2026-11-11 and 2026-11-13 (UTC). The repository history starts at the "clean v4 workspace". Earlier work (v1–v3, the 8 Nov V2 controller, the V2.1 review) is described in documents but not in git.

| Commit | Time (UTC) | Message | Scale | What it did |
|---|---|---|---|---|
| `a7ec373` | 11-11 16:25 | Add clean v4 workspace: single swarm_v4 package, fault scenarios, docs | initial | One ROS 2 package with namespaced libraries (nodes, controller, planner, state_layer, simulation, mission); legacy v3 nodes removed; 32 scenarios + runner + validator; "194 fast tests"; ARCHITECTURE doc |
| `5f52871` | 11-11 18:21 | Update swarm mission scripts | mid-size | Launcher rework (`run_v4_mission.sh`, +104/−), two phase-offset scenarios, RViz config, small controller/executive/logger/metrics edits |
| `da2776a` | 11-11 19:40 | Updated some files | 13 files, +324/−82 | Viewer rework (`pluto_viewer.py`), pacing tests (`test_sim_pacing.py`, 68 L), `test_process_viewer.py`, test rename |
| `67e037f` | 11-11 20:10 | Adding the Detailed Readme | README +866/−58 | Full user guide |
| `c86722d` | 11-13 00:55 | Updated changes suggested by reviewer + gazebo sim + updated planner | **75 files, +11,934/−5,940** | v5: optimized acquisition planner, CBS, clock sync, Gazebo viewer, AST-verified reformat of 54 files |
| `7938c8a` | 11-13 20:43 | Tuned the PID also made the landing better | 21 files, +1,434/−252 | PID retune, smooth landing, `drone_params.yaml` + `params.py`, new Gazebo window/backend |

Untracked in the working tree on 2026-11-14: `launch/view_drone.launch.py`, `models/pluto_1_2/model.urdf`, `rviz/view_drone.rviz`, `view_drone_urdf.sh` (a URDF viewer for the Pluto model; not described in any document, so I do not characterise it further).

The `log/build_2026-11-11_13-24-01 … build_2026-11-14_13-18-38` folders are the colcon build logs, one per rebuild, so rebuilding was frequent across the four days. I did not mine them for failures. Two of the changelog's evidence directories, `diagnostics/` and `validation/`, are cited in `CHANGELOG_AUDIT_REPAIRS.md` but **do not exist in this snapshot**, so claims sourced from them (fuzz counts, head-on grids) are reproduced here as cited, not re-verified.

### 7.2 Failure → root cause → fix, in order

The table lists each problem, the evidence for it, and the repair. Section 7.3 onward gives the detail where the evidence supports it.

| # | Date | Symptom | Root cause | Fix | Evidence |
|---|---|---|---|---|---|
| 1 | pre-git (v3 audit) | Mission aborted on infeasible clearance | Hard QP; infeasible rows raised `QP_INFEASIBLE` | Tiered gate 0/1/2, tier 2 flagged best-effort | `CHANGELOG_AUDIT_REPAIRS.md` |
| 2 | pre-git | Head-on min separation 0.149 m | 0.4 s look-ahead cannot brake 0.55 m/s closing at 0.7 m/s² (needs ≈ 0.8 s) | Horizon 0.40 → 0.80 s | changelog |
| 3 | pre-git | Whole swarm motor kill at altitude | Any fault → `ABORT` disarmed all | Independent `FaultSupervisor` | changelog |
| 4 | pre-git | Barometer treated as camera z | Double counting | Baro fused with estimated bias | changelog |
| 5 | pre-git | 9-drone line ended in tier-2 emergency | End slots on the geofence (±3.0 − 0.22 = ±2.78) | `slot_margin_m` 0.25 | changelog |
| 6 | 11-11 17:44 | 1× / 2× runs never reach the wave | Wall-clock vision latency became simulated latency | `VisionPacer` | §7.4 |
| 7 | 11-11 | n=10 `both` collisions / fault landings | Acquisition planning at scale | Optimised planner ladder (v5) | §7.5 |
| 8 | 11-11 | Chained circle→line stalls in RECOVERY | Static proximity kept re-triggering recovery | Non-closing proximity no longer yields | changelog + §7.5 |
| 9 | 11-13 | Altitude limit cycle ±5 cm, 2.2 s; xy overshoot | Velocity estimate lags truth 0.16/0.30 s | PID retune + 25 Hz outer loop | §7.7 |
| 10 | 11-13 | Hard / bouncing touchdown (0.43–0.97 m/s) | Landing reference sat 0.35 m below the drone; floor reference at −0.04 m | Smooth sink profile, floor −0.08 m | §7.8 |
| 11 | 11-13 | Gazebo window: odd trails, square at origin, orphan `gz sim` | Marker scale, light gizmo, service timing, process group | See §7.9 | V5 doc §4 |
| 12 | 11-13 | Parameter drift across 4 consumers | Duplicated constants | `drone_params.yaml` + strict schema | §2.5 |

### 7.3 Pre-git defects inherited from v3 (items 1–5)

These were found by an adversarial review of the v3 integrated source and repaired before the first v4 commit. I summarise only what the changelog states.

- **Head-on separation (B2).** Prediction horizon raised from 0.40 to 0.80 s with four sampled instants. The changelog reports 40 head-on 6-DoF cases, with supervisor on and off: worst minimum separation **0.471 m**, no contact. It also notes an intermediate run at 0.40 s gave 0.208 m, "that is why the horizon was changed".
- **Planner CBF (B3).** `ACQUISITION_CBF_INFEASIBLE` came from counting *planned* fast crossings as unsafe. The barrier is now driven by "unplanned closing" speed only, with a tier ladder.
- **Unsafe recovery.** Recovery kept braking pairs that were not closing; once stopped, a static proximity warning could never clear and the replan re-entered recovery in a loop (n=5/6 circle→line stalled to timeout). Static, non-closing, non-critical proximity no longer triggers yielding.
- **Plant failsafe.** `last_delivered_t` was never updated, so the assumed RC-loss failsafe fired immediately. Covered by `test_failsafe_descends_when_uplink_dies`.
- **Estimator follower.** The planner fixture's idealised follower amplified 12 mm noise into 0.8 m/s; a second-order follower replaced it.
- **Slot margin.** The 0.8 s horizon was tested as the cause of the 9-drone failure and **ruled out**; the actual cause was geometric.

**Disclosed test changes** (changelog): `test_v2_fixes.py` hard-coded 0.42 m, which now trips the 0.427 m hard threshold, so the test derives the value from config (assertion unchanged). Two `test_controller.py` tests that expected an exception on infeasible geometry now assert the tier-2 contract. "No safety threshold, clearance or tolerance in any test was relaxed to obtain a pass."

### 7.4 Simulation clock and vision pacing (11 Nov)

**Symptom.** Runs at 1× and 2× never started or kept being held. In `sim_logs/index.txt`: `matrix_n4_speed1x` → `NEVER_REACHED_WAVE HOLD_USED(4)`; `matrix_n4_speed2x` → `NEVER_STARTED`, 304 s, outcome `TIMEOUT`; `verify_warn_1x` → `NEVER_REACHED_WAVE HOLD_USED(3)`, 196 s. Runs at 0.5× worked.

**Root cause** (documented in `sim_pacing.py`): the camera renders and the GCS detects in *wall-clock* time, about 60–100 ms per frame on the dev PC, while everything else runs in *simulated* time at speed $s$. At 0.5× a 70 ms wall delay is 35 ms of simulated latency, inside the 55 ms the camera model allows. At 1× or 2× the same delay becomes 70–500 ms of simulated latency. Estimates go stale, the supervisor holds or lands, and the drones never get going.

**Fix.** `VisionPacer`. The camera announces each frame it starts; perception announces each frame it finishes. Before every physics step the plant asks `may_advance(t_next)`; if the oldest unfinished frame was captured more than `max_lag_s = 0.04` s of *simulated* time before `t_next`, the step waits. Simulated vision latency is thereby bounded at any requested speed, and `--speed` becomes an upper bound. Safety valves: pacing starts only after the first processed frame; a frame pending over 2.0 s of wall time is dropped; a blackout produces no captures, so time runs freely.

**Result.** `fix_n4_1x` (49.0 s) and `fix_n4_2x` (51.6 s) both reached the wave with zero HOLDs. Cost: the achieved real-time factor is about 0.55–0.63 (`land_circle`: 0.547; 35.1 s of pacing, 2,287 blocked steps). A run "at 1×" is therefore really slower than real time.

Related hardware-facing lesson: the Python vision path is slow (about 40 ms render in the model, 6.7 ms detect in `land_circle`). The wall-time cost on real hardware is a different measurement not yet made.

### 7.5 Scale and the planner (n = 6, 10)

**Observed (11 Nov).** Several n=10 `both` runs ended `NEVER_STARTED` with a HOLD and fault landing (`v4_20261111_180949`, `_181259`, 59 s and 195 s). Later n=10 runs: `fix_n10_both_1x` fault-landed after the planner reported "Predicted actual collision risk D8/D6 in 0.150s (constant velocity)", then a tier-2 controller emergency, then `SEPARATION_BREACH D6/D8 0.355<0.36` → `hold timeout` → LAND; minimum separation **0.261 m**. `fix_n10_both_1x_40` completed with minimum separation 0.542 m. I could not determine from the records what `_40` changed, so I do not attribute the improvement.

**Chained transitions.** The 6-drone `both` run `tune_tuned6_20261113_182522` completed but shows the instability the status document describes: after `COMPLETE` at 41.0 s the log reads

`ACQUIRE@46.9 → RECOVERY@51.2 → ACQUIRE@53.3 → RECOVERY@53.6 → ACQUIRE@55.7 → RECOVERY@56.3 → ACQUIRE@58.4 → RECOVERY@58.7 → ACQUIRE@60.8 → RECOVERY@61.4 → ACQUIRE@64.1 → RECOVERY@64.7 → ACQUIRE@65.9 → WAVE@67.9`

i.e. five RECOVERY cycles, 12.3 s in RECOVERY, before the line wave started. Minimum separation in that phase was 0.518 m, so it was safe but not smooth. `STATUS_AND_LIMITATIONS.md` lists this as an open gap.

**Response (v5, commit `c86722d`).** The acquisition ladder of §3.4. Concretely, the v5 doc records these design corrections to the externally delivered planner:

| Issue in the delivered planner | Correction |
|---|---|
| Timed everything with `velocity_max` while missions fly at `acquisition_velocity_max = 0.22` | Reference timing and grid search use the acquisition envelope |
| A drone waiting in its start cell hopped to the cell centre, silently discarding the chosen wait | Leading waits kept at the true start |
| Start and goal in the same grid cell collapsed the route to `[start, start]` | Goal counts as reached |
| No cheap path for easy layouts | `direct` tier added |
| Formation drifted to where the drones happened to be | Arena-centred candidates tried first (the old travel cost, a sum of squared metres, dwarfed the 0.08-weighted centring term) |

The delivered `mission.py` and `geometry_FIXED.py` were **not** copied because they were from an older snapshot and would have removed 1..10 drone support and the phase-fault hook.

**What remains weak.** Closed-loop behaviour of the new planner on chained transitions has not been benchmarked, and the n≥5 seed count is low.

### 7.6 Formation slots on the geofence

A 9-drone line placed end slots at the planner arena limit minus margin, which equals the controller geofence ($\pm2.78$ m). Tier-1 clearance rows near those slots became infeasible and the run ended in a tier-2 emergency, then a swarm HOLD, then LAND. Fix: `PlannerConfig.slot_margin_m` (library default 0.0, mission default 0.25) and `choose_formation` selecting a diagonal when the swarm is wide. Evidence in the changelog: `validation/v4_results/assign1.jsonl`, `assign2.jsonl` (not in this snapshot).

### 7.7 PID tuning (13 Nov, 18:12 → 18:25)

Three runs, same seed, 4 drones, circle, bracket this change:

| Run | Time | Max track err (LAND) | Max tilt | Closest approach | Max touchdown speed | gcs RMSE | Note |
|---|---|---|---|---|---|---|---|
| `tune_baseline_20261113_181248` | 18:12 | 0.371 m | 3.4° | 0.646 m | 0.428 m/s | 0.0144 m | old gains |
| `tune_tuned_20261113_181517` | 18:15 | 0.355 m | **0.8°** | 0.712 m | 0.779 m/s | — | new gains |
| `tune_tuned6_20261113_182522` | 18:25 | 0.356 m | 3.4° | 0.518 m | 0.866 m/s | 0.0108 m | n=6, `both` |

Reading these carefully:

- **The wave and hover improved.** Max tilt fell from 3.4° to 0.8° with the new gains, and the 4-drone closest approach rose from 0.646 to 0.712 m.
- **The headline tracking error did not improve at this stage.** It stayed near 0.36 m, because the maximum occurred in `LAND`, not in the wave (baseline per-phase maxima: TAKEOFF 0.090, SETTLE 0.075, ACQUIRE 0.077, WAVE 0.114, LAND 0.371).
- **Touchdown got worse** (0.43 → 0.78 m/s for the worst drone) while the flight phases got better. That exposed the landing problem, which is the next item.

I did not find a separate 1-D step-response log for the retune, so the gain choice is supported by the three runs above and the in-code comment, not by a controlled sweep.

### 7.8 Landing: hard touchdown and the bounce (13 Nov, ≈ 19:00 → 20:37)

**Symptom.** Touchdown impact speeds of 0.33–0.43 m/s (baseline), then 0.78–0.97 m/s in later runs (`v4_20261113_183618`: 0.966 m/s; `fix_A0.12/0.20/0.32`: 0.87, 0.95, 0.94 m/s). `LAND` carried the run's worst tracking error (0.37 m).

**Root causes, from code comments in `supervisor.py` and the diff:**

1. *Reference too far below the drone.* The old LAND reference was `max(z − 0.35, −0.05)`: always 0.35 m below the current height, "so the PID always descended at max speed". The reference never slowed near the ground.
2. *Step in velocity at LAND start.* The sink rate was a step, not a ramp.
3. *Floor reference too shallow.* With the reference floor at −0.04 m, "a light drone with excess thrust" floated about 2 cm back up and **dropped when disarmed at 0.68 m/s**. Moving the floor to −0.08 m "kept every drone on the ground".
4. *Disarm test too loose.* `touchdown_speed_mps = 0.12` exceeded the final sink rate, so a drone could disarm while still descending. It is now 0.05, below the 0.08 m/s touchdown sink.

**Fix** (`FaultSupervisor._land_ref`, §6.5): exponentially decaying sink rate with height, 0.8 s fade-in, 0.12 m maximum lead, floor at −0.08 m, 3 cm taper into the floor, tighter touchdown test.

**Result [SIM]:**

| Run | Max track err | Max touchdown speed | Hard landings |
|---|---|---|---|
| `tune_baseline_20261113_181248` | 0.371 m | 0.428 m/s | none flagged |
| `land_circle_20261113_203728` (N=4) | **0.079 m** | **0.095 m/s** | none |
| `land_line_20261113_203542` (N=4) | **0.078 m** | **0.089 m/s** | none |
| `v4_20261113_204833_6drones_circle_seed3` (N=6) | 0.091 m | 0.079 m/s | none |
| `v4_20261114_111652_6drones_circle_seed3` (N=6) | 0.081 m | 0.077 m/s | none |

`LAND`-phase error in `land_circle` is 0.072 m maximum versus 0.371 m before. Unit test: `tests/supervisor/test_smooth_landing.py` (49 L).

**Not yet explained.** Two runs during the integration window, `v4_20261113_191454` and `_191838`, ended `NEVER_REACHED_WAVE` with 4 HOLD entries. The run records do not state a cause and I did not investigate them. Likewise the `fix_A*` amplitude runs (0.12, 0.20, 0.32 m) all `COMPLETED`, which shows the wave feasibility gate (§3.3) works, but they were run before the landing fix and show touchdown speeds of 0.87–0.95 m/s.

### 7.9 Viewer and tooling issues

Measured and fixed while adding Gazebo (`V5_PLANNER_AND_CLOCK_SYNC.md` §4):

| Issue | Cause | Fix |
|---|---|---|
| Trails wrong size | Gazebo applies a marker's scale to the whole line strip | Trails use scale 1 |
| Square at origin | The sun's light gizmo | Removed |
| Camera-move call appeared to hang | Service replies only after its ~3 s animation | Confirm the move from `/gui/camera/pose` |
| ~5 % of marker requests slow | One render frame wait (p50 1.3 ms, max ~100 ms) | Not treated as a lost window |
| `gz sim` outlived a killed run | Started without its own process group | Own process group; next run cleans up stale Gazebo |
| `--viewer` documented but never parsed in `run_v4_mission.sh` | Missing option parsing | Parsed; `--gazebo` added |

Environment lessons (host-specific, relevant to Docker later):

- `pytest.ini` carries `-p no:nose`: Ubuntu 24.04's pytest 7.4 has a nose plugin that treats a module-level `setup()` helper as a hook.
- `state_layer/cv_aruco_compat.py` exists because the `cv2.aruco` API differs between OpenCV versions.
- The full pytest run takes about 80 min serially and about 8 min with `pytest-xdist -n 7`; xdist is not installed system-wide, so use a `--system-site-packages` venv.
- Editing through the `\\wsl.localhost` share can drop the executable bit on scripts; `git diff --summary | grep 'mode change'` after an edit session catches it.
- `git` from the Windows side fails with "dubious ownership"; run it inside WSL.

### 7.10 Code hygiene

Commit `c86722d` reformatted 54 files that had statements clumped with semicolons or on one line (1,618 occurrences) with `black --line-length 120 --skip-string-normalization`. The abstract syntax tree of every file was compared before and after and is **identical**, so behaviour is unchanged. Existing file and internal variable names were deliberately kept, and the safety-critical state machines (`SwarmPlanner.step`, `SwarmController.step`) were not restructured by hand.

---

## 8. Simulation validation, testing methodology and hardware readiness

### 8.1 Simulation environment

| Item | Value |
|---|---|
| OS / middleware | Ubuntu 24.04 (WSL2), ROS 2 Jazzy |
| Plant | `RigidBodyQuad` 6-DoF per drone: motor first-order lag τ = 0.075 s, thrust coefficient $1.7\times10^{-7}$, drag, gravity, wind + gusts, impact tracking |
| Plant parameters | mass 0.050 kg, arm radius 0.069 m, inertia (1.2, 1.2, 2.2)×10⁻⁴ kg·m², max motor 1350 rad/s — "Illustrative, explicitly UNMEASURED values, not Pluto or Crazyflie specs" |
| Attitude loop | stand-in angle-mode PD (kp 90, kd 16), "not firmware emulation" |
| RC link | delay 0.03 s, jitter 0.01 s, configurable loss probability, blackouts |
| Barometer | σ 0.02 m, bias random walk 0.004 m/√s, lag 0.10 s |
| Camera | analytic ray-caster, 1280×960, 20 Hz, distortion, z-buffer occlusion, depth noise |
| Not modelled | lighting, motion blur, rolling shutter, lens flare, propeller wash, reflective surfaces, battery sag |
| Viewers | PyBullet (default), Gazebo Harmonic (render-only), RViz |
| Headless | `GUI=false ./run_scenario.sh 00_nominal` writes `mission_v4_n<N>_report.json` and exits |

### 8.2 Methodology, and a labelling caveat

Each run writes `sim_logs/<name>/{console.log, summary.txt, timeseries.csv, mission_v4_n<N>_report.json}`. The JSON report's `outcome` is set by the executive (`COMPLETED`, `FAULT_LANDING_COMPLETED`, `PREFLIGHT_REJECTED`, `TIMEOUT`). `summary.txt` has a separate `VERDICT` from the logger.

> **The logger's `VERDICT` under-reports single-task success.** `logger_node.py` lines 379–386 assign `MISSION_COMPLETED` only if a `COMPLETE` phase was seen. A single-task flight goes `WAVE → LAND` and never passes `COMPLETE`, so a clean 4-drone circle shows `REACHED_WAVE_NOT_COMPLETED` in the summary while the report says `outcome: COMPLETED`. Throughout this report I use the executive `outcome` and note the verdict only where they disagree. This is a labelling artifact, not a failed mission. It should be fixed in the logger.

Run-folder name decoder: `v4_<date>_<time>_<N>drones_<task>_seed<S>` are direct launches; `scenario_*` are `run_scenario.sh` runs; `matrix_*`, `fix_*`, `verify_*`, `tune_*`, `params_*`, `land_*` are named experiment series.

### 8.3 Test suite

`pytest --collect-only` on 2026-11-14 collected **484 tests** (the README says "340+", the first commit message "194 fast tests"; both are stale). I did **not** run the suite in this session, so this report states no pass count. Run `python3 -m pytest -q -m "not slow"` for the fast subset, and `pytest -n 7` with an xdist-capable venv for the full set.

| Area | Directory | Examples |
|---|---|---|
| Controller | `tests/controller/` | cascaded PID, heading alignment (8×6), small swarms, PID fixes (V2.1) |
| Planner | `tests/planner/` | formation planning, phase sync, tier ladder, acquisition planner (190 L), small swarms |
| Estimator | `tests/estimator/` | EKF core, checkpoint/replay, MSP, `test_clock_sync.py` (99 L) |
| Perception | `tests/perception/` | RGB-D ArUco |
| Supervisor | `tests/supervisor/` | state ladder, smooth landing |
| Simulation | `tests/simulation/` | plant link/mismatch, integrated flight, ground vision |
| Mission | `tests/mission/`, `tests/scenarios/` | end-to-end (slow), JSON scenario validation |
| Viz | `tests/viz/` | Gazebo viewer (235 L, live round trip when Gazebo is installed), render backend, PyBullet paths |
| Misc | `tests/` | params, CLI, pacing, swarm size, acquisition recovery |

### 8.4 Results by swarm size and task

Executive `outcome`, seed 3 unless stated, selected from `sim_logs/`. Runs from different code states are grouped by date; the 13 Nov 20:35+ and 14 Nov rows reflect the current tuning.

| Run | N | Task | Outcome | Closest approach | Note |
|---|---|---|---|---|---|
| `matrix_n1_circle` | 1 | circle | COMPLETED | — | 11 Nov |
| `matrix_n2_line` | 2 | line | COMPLETED | 0.666 m | 11 Nov |
| `fix_n3_both` | 3 | both | COMPLETED | 0.598 m | `MISSION_COMPLETED` verdict |
| `fix_n4_1x` / `fix_n4_2x` | 4 | circle | COMPLETED / COMPLETED | 0.644 / 0.626 m | after pacing fix |
| `verify_n4_both` | 4 | both | COMPLETED | 0.560 m | 70.9 s |
| `land_circle_…203728` | 4 | circle | COMPLETED | 0.707 m | current |
| `land_line_…203542` | 4 | line | COMPLETED | 0.607 m | current |
| `v4_20261111_132404_6drones_both_seed1` | 6 | both | FAULT_LANDING_COMPLETED | 0.576 m | early run |
| `v4_20261113_004752` / `014749` / `015231` | 6 | both | COMPLETED ×3 | 0.578–0.581 m | seed 3, 85.7–97.7 s |
| `v4_20261113_204833` | 6 | circle | COMPLETED | 0.695 m | current |
| `v4_20261114_105533`, `_111158`, `_111652` | 6 | circle | COMPLETED ×3 | 0.650–0.656 m | current |
| `matrix_n10_circle` | 10 | circle | COMPLETED | 0.610 m | 11 Nov |
| `fix_n10_both_1x` | 10 | both | FAULT_LANDING_COMPLETED | **0.261 m** | near-collision flag |
| `fix_n10_both_1x_40` | 10 | both | verdict MISSION_COMPLETED | 0.542 m | no `outcome` field recorded |

What this supports: N=1…6 behave consistently; the stack has completed single-task circles at N=10. What it does not support: reliable N≥7, or chained N=10, with the current planner. No N=7, 8, 9 run exists in `sim_logs/`.

### 8.5 Fault scenarios actually run

34 scenario files exist and validate (`python3 tools/scenario.py validate all`; `tests/scenarios/test_scenarios.py`). Seven have a run folder. All seven ran on **11 Nov**, before the PID retune and landing change, so they have not been re-validated on the current build.

| Scenario | Expected (README) | Observed `outcome` | Min sep | Max tilt | HOLDs |
|---|---|---|---|---|---|
| `00_nominal` | COMPLETED | COMPLETED (3 runs) | 0.603–0.648 m | 3.0–3.9° | 0 |
| `link_rc_blackout_short_one` (0.4 s) | COMPLETED | COMPLETED | 0.590 m | 3.9° | 0 |
| `link_rc_blackout_long_one` (3 s) | FAULT_LANDING | FAULT_LANDING_COMPLETED, D2 hard landing 1.185 m/s | 0.518 m | 3.8° | 1 |
| `vision_camera_blackout_long` (4 s) | FAULT_LANDING | FAULT_LANDING_COMPLETED | 0.579 m | 4.3° | 1 |
| `phase_lag_tilt_kick_extreme` (1.1 rad) | FAULT_LANDING | FAULT_LANDING_COMPLETED | 0.448–0.455 m | 36.9° | 1–2 |
| `phase_offset_90deg_one_drone` | COMPLETED | COMPLETED (3 runs) | 0.497–0.503 m | 4.0–4.2° | 0 |
| `preflight_hide_camera` | PREFLIGHT_REJECTED | PREFLIGHT_REJECTED | 0.845 m | 0° | 0 |

All seven match their documented expectation. Two details worth stating plainly:

- In the long RC blackout the faulted drone D2 touched down at **1.185 m/s** and is listed under `hard_landings`; the fault itself is a link loss the supervisor cannot act on.
- In the tilt-kick run, `hard_landings` lists D1 in one run and all four drones in another (`…164638`, touchdown speeds up to 1.115 m/s). Those runs used the old landing profile (§7.8).

The 90° phase-offset case is the direct test of synchronisation: one drone runs a quarter wave ahead, and the swarm completes with minimum separation about 0.50 m, above the 0.36 m hard threshold.

### 8.6 Quantitative metrics logged so far

From `land_circle_20261113_203728` (current build, N=4, circle):

| Metric | Value |
|---|---|
| Mission time | 42.57 s (phases: DISCOVER 0.21, TAKEOFF 4.92, SETTLE 1.22, PLAN 0.10, ACQUIRE 14.26, WAVE 15.52, LAND 6.34 s) |
| Tracking RMSE (final) | 0.0239 m |
| GCS estimation RMSE vs truth (final) | 0.0101 m |
| Max tracking error | 0.079 m (WAVE: mean 0.038, max 0.071 m) |
| Per-drone worst GCS error | 0.032–0.037 m |
| Closest approach | 0.707 m (preflight spacing 0.845–0.851 m) |
| Max tilt | 1.1° |
| Controller tiers | tier 0 for all 1,737 ticks; **0 emergency ticks** |
| Supervisor | 0 HOLD, 4 LAND, 4 DISARM (the normal end-of-mission landing) |
| Camera | 912 frames, 0 dropped, 0 overrun; render 39.6 ms mean |
| Perception | 3,647 detections, processing 6.7 ms mean / 8.9 max |
| RC link | 6,776 packets sent, 0 lost; transport 2.5 ms mean, 10 ms max |
| Real-time factor | 0.547 achieved (requested 1.0) |
| Touchdown speeds | 0.078–0.095 m/s |

A per-phase view from `tune_baseline` (pre-tuning) is the only run where I used the phase table to separate wave from landing error, which is why §7.7 uses it.

### 8.7 Hardware readiness checklist (Airlink)

Nothing below is done. Items are ordered by what blocks the next step. Each row names the code that currently stands in for the unmeasured thing.

**A. Build before a first power-up**

| # | Item | Current stand-in |
|---|---|---|
| A1 | **Hardware bridge node**: subscribe `/swarm/rc_candidates`, route per drone, send vendor RC/AUX packets, enforce packet freshness | None. `rc_candidates` deliberately has no AUX/arm fields |
| A2 | **Arming protocol and mode selection** (ANGLE, throttle mode, altitude hold semantics) | Plant arms on `arm_cmd`; firmware mode unverified |
| A3 | **Bridge-level watchdog and hold policy** when the controller emits `BLOCKED` or stops | `fallback_hover_on_block` exists but `BLOCKED` otherwise emits nothing |
| A4 | **Real-camera front end**: replace `v4_rgbd_camera_node` with the real driver; keep `v4_perception_node` interfaces | Simulated renderer |
| A5 | **Drone-side clock reply** over the real link | `v4_plant_node` plays the drones |
| A6 | **Telemetry in**: MSP attitude/altitude, and a calibrated yaw source into `/swarm/<id>/heading` | `msp.py` read-only decode only; yaw is simulated IMU |
| A7 | Container image and launch for the GCS | None (§2.6) |
| A8 | Operator emergency override path independent of ROS | None |

**B. Measure on one isolated drone, props off first (from `docs/controller/HARDWARE_TIMING_HANDOFF.md`)**

| # | Measurement | Replaces |
|---|---|---|
| B1 | RC roll/pitch/yaw signs, neutral trim, angle-per-count | `roll_sign`, `pitch_sign`, `yaw_sign`, `rc_per_rad = 350` |
| B2 | Hover throttle vs battery voltage, thrust curve | `hover_rc = 1500`, `rc_per_mps2 = 75` |
| B3 | Mass, inertia, motor time constant, max acceleration, stop distance | `QuadParameters` |
| B4 | Camera capture→arrival latency p50/p95/p99, real frame rate and drop distribution | 55 ± 8 ms model, 20 Hz |
| B5 | Barometer acquisition vs report time; IMU yaw precision | `baro_lag_s = 0.10` |
| B6 | Command → actuator response p50/p95/p99, worst credible | `command_delay_s = 0.03`, `actuator_lag_s = 0.025` |
| B7 | ROS executor tick-interval distributions at N=10 worst-case CPU | `max_inner_gap_s = 0.05` |
| B8 | RC-loss failsafe behaviour of the actual firmware | assumed "level + descend after 0.6 s" |
| B9 | Real marker size and height above the airframe | 0.16 m, 0.015 m |
| B10 | Real arena size and the official separation rule | ±3.0 m, 0.35 m |

**C. Re-tune and re-verify**

| # | Step |
|---|---|
| C1 | Retune `pos_kp`, `vel_kp`, `vel_ki`, `vel_kd` on one drone, position first, low energy |
| C2 | Re-derive safety distances from measured latency and braking authority |
| C3 | Test 1 → 4 → 10 drones; inject delayed frames, wrong markers, yaw glitches, packet loss, laggers, low battery, solver timeouts |
| C4 | Re-run the 7 existing fault scenarios, then the remaining 27, on the current build |
| C5 | Address the open gaps: in-flight identity swap, wave phase continuity across HOLD/resume, hover oscillation (±4 cm, ~3 s) cause unknown, chained-transition RECOVERY loops |
| C6 | Run the full pytest suite and record the pass count in this report |

**D. Reserved space for physical results (the five-page buffer)**

| Slot | To record |
|---|---|
| D1 | Single-drone hover: RMS error, latency measurements B4–B6 |
| D2 | Two-drone line: spacing held, clock-sync offsets measured |
| D3 | Four-drone Task 1 (line + wave): tracking error, min separation, wave phase error between drones |
| D4 | Four-drone Task 2 (circle + wave): same |
| D5 | Fault injection on hardware: link drop, camera drop, with observed failsafe behaviour |
| D6 | Comparison against §8.6 simulation numbers |

### 8.8 Known limitations, consolidated

From `STATUS_AND_LIMITATIONS.md` and observed in this report's evidence:

1. Simulation only. Do not route `/swarm/rc_candidates` to hardware.
2. All plant, camera, RC-mapping and failsafe numbers are provisional.
3. Yaw comes from the IMU, not vision.
4. The renderer is analytic; a real depth sensor has failure modes it does not model.
5. Wave phase continuity is not preserved across HOLD/resume; the wave restarts.
6. In-flight identity swap is not detected in time.
7. The safety gate is a sampled linear approximation, not a certified controller.
8. The wave lags its offset-free global reference by about 0.25–0.3 s on average (RC delay + motor lag). The spread *between drones*, which is the actual synchronisation error, is far smaller. The docs say each report carries `wave_sync`; in the three reports I inspected that field was `null`, so I could not quote a numerical inter-drone phase error. **Producing that number is the most valuable missing measurement for the synchronisation claim.**
9. A hover altitude oscillation of ±4 cm with a ~3 s period near the end of a wave has no established cause (`STATUS_AND_LIMITATIONS.md`; the 13 Nov retune targeted a similar ±5 cm, 2.2 s oscillation, but I have no record that the 3 s one was re-measured afterwards).
10. Blocking planner calls up to 6.5 s of wall time inside the control loop were recorded in the v4 campaign (the last command is held during the stall). I did not find whether the v5 planner changed this.
11. One degraded motor (70 % / 40 %) causes a hard landing of that drone, and an 8 % thrust loss or 40-count hover offset exceeds the integrator's authority (takeoff aborted on the ground).

---

## Appendix A — Parameter reference (current defaults)

`config/drone_params.yaml` unless noted.

| Section | Key | Value |
|---|---|---|
| flight | `max_speed_mps`, `max_accel_xy_mps2`, `max_accel_z_mps2`, `max_tilt_deg`, `hover_height_m` | 0.55, 0.70, 0.55, 12.0, 0.90 |
| formation | `spacing_m`, `slot_margin_m`, `acquisition_speed_mps`, `acquisition_accel_mps2`, `acquisition_schedule`, `safety_early_margin_m` | 0.68, 0.25, 0.22, 0.40, parallel, 0.12 |
| wave | `amplitude_m`, `period_s`, `wavelengths_across_formation`, `ramp_s` | 0.22, 6.0, 1, 3.0 |
| rotation | `period_s`, `ramp_s` | 18.0, 5.0 |
| takeoff | `climb_speed_mps`, `climb_accel_mps2`, `stagger_s` | 0.30, 0.40, 0.60 |
| landing | `sink_mps`, `touchdown_sink_mps`, `slowdown_height_m`, `start_ramp_s`, `max_lead_m`, `touchdown_height_m`, `touchdown_speed_mps`, `touchdown_dwell_s` | 0.25, 0.08, 0.25, 0.8, 0.12, 0.06, 0.05, 0.40 |
| pid | `pos_kp`, `vel_kp`, `vel_ki`, `vel_kd` | [2.0,2.0,1.1], [1.25,1.25,1.9], [0.15,0.15,0.45], [0.2,0.2,0.4] |
| pid | `outer_hz`, `derivative_filter_tau_s`, `int_accel_limit_xy/z`, `yaw_kp`, `yaw_rate_max_radps` | 25, 0.06, 0.25/0.30, 1.7, 0.7 |
| perception_loss | `coast_s`, `hold_gap_s`, `lost_gap_s`, `hold_timeout_s` | 0.30, 0.70, 1.20, 6.0 |

Note: the library default `PlannerConfig.wave_amplitude` is 0.12 m. The YAML overrides it to 0.22 m. The YAML is what flights use.

## Appendix B — Reproduction commands

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_v4

# Task 1 / Task 2 / chained, 4 drones, headless
GUI=false ./run_scenario.sh 00_nominal
./run_v4_mission.sh --no-gui -n 4 --task line   --wave 10
./run_v4_mission.sh --no-gui -n 4 --task circle --wave 10
./run_v4_mission.sh --no-gui -n 6 --task both   --wave 10

# Scale
./run_v4_mission.sh --no-gui -n 10 --task circle --speed 0.5x

# Faults and safety
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_long_one
./run_v4_mission.sh -n 4 hide_camera:=true              # must end PREFLIGHT_REJECTED
./run_v4_mission.sh --no-gui drone_clock_offset_s:=0.5,-0.3,1.0,0.0

# Tuning file
./run_v4_mission.sh params_file:=/path/my_params.yaml

# Offline planner benchmark
python3 tools/planner_benchmark.py --config mission

# Tests (no ROS needed)
python3 -m pytest -q -m "not slow"
python3 -m pytest -m slow tests/mission/ -v
```

## Appendix C — Source map

| Topic | File |
|---|---|
| Formation geometry | `src/swarm_v4/swarm_v4/planner/geometry.py` |
| Wave reference, state machine | `planner/mission.py` (`_wave_reference` line 465, `nominal_wave_peaks` line 62) |
| Phase-sync QP | `planner/phase_sync.py` |
| Acquisition ladder, CBS | `planner/acquisition_planner.py`, `planner/conflict_based_search.py` |
| Config contracts | `planner/models.py` (`PlannerConfig`) |
| Estimator | `state_layer/filter_core.py`, `fusion.py` |
| Perception | `state_layer/rgbd_perception.py`, `simulation/rgbd_camera.py` |
| Clock sync | `state_layer/clock_sync.py`, `nodes/clock_sync_node.py` |
| MSP (read-only) | `state_layer/msp.py` |
| Controller, safety QP | `controller/core.py` |
| Supervisor, landing | `controller/supervisor.py` |
| Mission executive (ROS) | `nodes/v4_executive_node.py` |
| Plant | `simulation/rigid_body.py`, `nodes/v4_plant_node.py` |
| Vision pacing | `sim_pacing.py` |
| Parameters | `params.py`, `config/drone_params.yaml` |
| Scenarios | `scenarios/*.json`, `tools/scenario.py`, `run_scenario.sh` |
