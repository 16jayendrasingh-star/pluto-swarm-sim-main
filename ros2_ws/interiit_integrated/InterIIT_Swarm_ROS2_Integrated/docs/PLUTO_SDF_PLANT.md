# Pluto 1.2 (Primus V5) SDF plant

`simulator:=sdf` (now the default) replaces the old point-mass / "PyBullet mesh" plants with a 6-DoF
rigid-body model driven by `src/swarm_integration/models/pluto_1_2/model.sdf`.

## What is real and what is assumed

| Item | Source |
|---|---|
| Mass 54.0 g, full 3x3 inertia about the COM (Ixx 6.9e-5, Iyy 7.0e-5, Izz 1.32e-4), rotor hub positions, collision box, marker height | **SDF** (parsed at start-up, `pluto_dynamics.load_sdf_params`) |
| Thrust-to-weight 2.0, rotor speed limit 3000 rad/s, torque/thrust 0.012 m, rotor time constant 30 ms | **ASSUMED** (`MotorParams`) - replace with thrust-stand data |
| Drag (0.010 N s/m linear + 0.012 N s^2/m^2 quadratic), wind field | **ASSUMED** |
| On-board angle-mode FC: angle P (10 1/s) -> body-rate PID (35/25/0.25) -> X mixer, gyro/attitude noise | **ASSUMED** (`FcParams`), RC scales match `swarm_cascaded_controller` |
| RC link delay 15 ms, camera delay 20 ms, baro delay 100 ms | **ASSUMED** |

The SDF has no motor plugin and no thrust constants, so propulsion and FC numbers must still be measured.

## Signal path

planner -> PID `/swarm/rc_candidates` -> RC delay -> emulated FC -> mixer -> rotor-speed lag -> thrust/torque
-> 6-DoF integration (2 ms sub-steps) -> camera (marker on the airframe, 20 ms old) / baro / heading -> GCS V3.

Extra topics: `/swarm/D*/ground_truth_rpy`, `/swarm/plant_status` (JSON: tilt, motor saturation, physics tick p50/p99), `/swarm/wind`.

## Issues fixed in this change

1. **No real Pluto physics**: the old "PyBullet" plant only used the mesh for looks; the motion was the 75 ms lag point mass. Now real rigid-body dynamics from the SDF.
2. **Filter outliers from attitude wobble**: caused by an uncontrolled airframe. The FC emulator holds attitude to ~0.05 deg at hover, and the camera measures the marker *on top of* the airframe, so tilt-induced error is physical, not random. The detector subtracts the calibrated vertical marker height (`camera_marker_compensation`), which cut GCS error from 2.6 cm to ~1 cm.
3. **Start-up drift**: the SDF's rotor layout is not perfectly symmetric about the COM, so untrimmed integrators drifted the swarm ~0.6 m before the mission. `PlutoSwarm.settle()` pre-trims the FC (drones start in steady hover).
4. **Gust realism**: gusts are now one travelling wave (neighbours feel nearly the same gust) instead of independent per-drone phases.
5. **Planner diagnostics**: a rejected plan now reports readiness and the drift per drone.
6. **Silent hang after killed runs**: stale Fast-DDS `/dev/shm/fastrtps*` files made the next launch hang with no output; `run_simulation.sh` clears them when nothing is running.

## Measured results (this machine, WSL2, no GUI)

| Case | Result |
|---|---|
| 4 drones, circle, no wind | ACQUIRE -> WAVE -> COMPLETE; WAVE tracking error max 3.3 cm |
| 4 drones, circle, mean wind 0.45 m/s + gust 0.15 (default) | completes; ACQUIRE max 8.9 cm, WAVE max 5.1 cm |
| 4 drones, gust 0.30 | **does not finish**: ACQUIRE <-> RECOVERY loop (planner `tracking_slow_m` = 7.5 cm) |
| 10 drones, circle, no wind | completes; physics tick p99 7.7 ms |
| 10 drones, circle, default wind | **does not finish**: RECOVERY loop |
| Attitude step (5 deg roll) | 10-90 % rise 120 ms, overshoot < 3 % |

The realistic plant is slower than the 75 ms lag the PID/planner thresholds were tuned for; the remaining work is controller gain
and planner threshold tuning (`tracking_slow_m`, safety margins) against measured hardware data, not loosening safety to hide it.
The drone itself has no position hold (as a real angle-mode drone); the HOLD supervisor below provides one while the planner is silent.

## Why the drones sometimes "went somewhere" (diagnosed from two real logs)

Every incident had the same mechanism: **the swarm stopped receiving commands and a 0.45 m/s wind carried it away.**
An angle-mode drone with no RC input only levels itself; it has no position hold, so it drifts at wind speed
(about 0.5 m per second of silence; 10-20 m after a minute).

Triggers seen:
1. `ACQUISITION_CBF_INFEASIBLE: Positive directional derivative for linesearch` - the planner's SLSQP solver failed numerically during
   acquisition -> `REPLAN_REQUIRED`. The upstream planner is terminal in that state ("external safety supervisor REQUIRED"), nothing
   replanned, controller reported `MISSION_NOT_ACTIVE` forever.
2. `D4:XY_OBSERVATION_STALE` -> `BLOCKED: Predicted actual collision risk` - a camera sample went stale. The Gazebo viewer called a
   blocking gz service (200 ms timeout) on the plant's own thread; with the Gazebo GUI loading the CPU, that starved the physics/camera
   timers.
3. Replanning from RECOVERY takes 3-4 s and the planner published no references meanwhile (drift ~0.5 m per replan).

"Then works perfectly" = runs where none of these triggers fired; wall-clock timing, CPU load and the wind phase differ per run.

Fixes:
* `ThreadedViewer` (pluto_viewer.py): Gazebo/PyBullet rendering runs in its own thread, drops frames when slow, and can no longer stall
  physics or sensors (`/swarm/plant_status` now shows `viewer_ms_p50/p99`).
* Safety supervisor in `planner_node` (params `auto_hold`, `auto_replan`, `max_auto_replans`, `hold_settle_s`): on `BLOCKED` /
  `REPLAN_REQUIRED` / while replanning it publishes position-hold references (status `HOLD`), then replans automatically once the swarm
  is steady (max 5 tries, never restarts a finished show). The controller accepts `HOLD` as an active phase.
* Plan-rejection log now says why (`Plan rejected: ready=... drift_m=...`).

Verified: 4 drones with a 2 s camera blackout during WAVE: before = swarm drifted 21 m; now = HOLD (max 0.27 m error) -> replan -> ACQUIRE -> WAVE -> COMPLETE.
10 drones with default wind: stays together (<= 9 cm error, separation >= 0.48 m) but keeps cycling ACQUIRE/RECOVERY/HOLD without reaching WAVE
(planner `tracking_slow_m` 7.5 cm vs wind-induced tracking error) - needs controller/planner tuning.
Known limit: the controller's own gates (e.g. `ALREADY_UNSAFE_DOWNWASH`, stale observations) can still block commands during HOLD.

## Per-run log files

Every launch (`log:=true` by default) creates a folder `sim_logs/run_<date>_<time>_<N>drones_<task>/` (or `log_dir:=...`):

| File | Content |
|---|---|
| `simulation_log.txt` | header (launch args, SDF mass/inertia/rotor positions, assumed motor + flight-controller constants), timestamped events (planner phase changes, controller status changes, HOLD, tilt/saturation/separation/arena warnings), a SNAPSHOT line every second, a per-drone table every 5 s, and the final SUMMARY |
| `summary.txt` | the SUMMARY block, rewritten every 5 s so it survives a crash: verdict (`MISSION_COMPLETED`, `REACHED_WAVE_NOT_COMPLETED`, `NEVER_REACHED_WAVE`, ...), flags (`LEFT_ARENA`, `NEAR_COLLISION`, `HOLD_USED`), per-phase error/tilt/separation stats, per-drone maxima, controller block-reason counts |
| `timeseries.csv` | 10 Hz truth position/velocity/attitude, planner reference, tracking error and estimator error per drone |
| `console.log` | the whole launch console (written by `run_simulation.sh`) |
| `sim_logs/index.txt` | one line per run: time, setup, duration, verdict, max error, closest approach, hold count |

Truth data is used only for logging. Disable with `log:=false`.
