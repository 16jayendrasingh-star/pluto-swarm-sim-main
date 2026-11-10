# Inter IIT Swarm — ROS-independent Python algorithms

This package extracts the **same patched** planner, safety layer, phase coordinator,
GCS estimator and cascaded PID **core** from the accompanying integrated ROS 2 workspace.
No `rclpy`, DDS, colcon, ROS nodes, Gazebo, or ROS message definitions are required.

## Files

| Directory | Content |
|---|---|
| `swarm_planner/mission.py` | planner state machine, acquisition / RECOVERY / WAVE |
| `swarm_planner/acquisition_safety.py` | dynamic separation, acceleration QP / second-order CBF |
| `swarm_planner/paths.py`, `geometry.py` | routing, Hungarian assignment, parallel/sequential acquisition |
| `swarm_planner/phase_sync.py` | wave phase coordination and local correction |
| `swarm_planner/models.py` | settings, limits, SI data contracts |
| `swarm_state_layer/` | non-ROS GCS estimator, sensor fusion, calibration helpers |
| `swarm_cascaded_controller/core.py` | non-ROS cascaded controller and safety projection |
| `swarm_simulation/plant.py` | **simplified synthetic point-mass** plant |
| `swarm_simulation/offline_bench.py` | camera+barometer+planner+PID synthetic loop |
| `swarm_simulation/recovery_stress.py` | injected D2/D3 closing-velocity stress test |
| `swarm_simulation/planning.py` | plain-Python replacement for ROS node `make_plan` utility |
| `tests/` | unit and synthetic integration tests (no ROS) |

**Do not feed the generated RC previews to real drones.** The plant's inverse RC mapping,
actuator lag, delays, dimensions, sensor quality and collision envelope are provisional.
The code has no validated independent hardware failsafe on camera/command loss.

## Install and run (Windows PowerShell)

Requires Python **3.10+**:

```powershell
cd InterIIT_Swarm_PurePython_No_ROS
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements-dev.txt
python run.py --mode headon --drones 4 --task circle --seconds 12 --trace-file headon_trace.csv
python run.py --mode nominal --drones 4 --task circle --seconds 12
python run.py --mode planner --drones 4 --task line --seconds 25
python -m pytest tests/test_acquisition_recovery.py -q
```

On Linux/macOS, activate with `source .venv/bin/activate`.

Run parallel versus sequential acquisition:

```bash
python run.py --mode headon --drones 4 --task circle --schedule parallel --seconds 12
python run.py --mode headon --drones 4 --task circle --schedule sequential --seconds 12
```

For 4–10 drones set `--drones N`. Use `--mode nominal` for full synthetic
camera/barometer + estimator + planner + PID + plant integration; `--mode headon`
for direct true-state injected-disturbance recovery. These are different tests.

## Correct interpretation of results

A successful wave means the algorithm reached `WAVE` in the **toy model**;
it does not establish flight stability, controller timing or collision safety on Pluto.
The head-on mode assumes near-perfect state knowledge and does **not** use the
camera/barometer estimator. The nominal mode uses synthetic observations, but
its bundled offline loop does **not** automatically handle a `RECOVERY` replan:
use head-on mode for that feature until it is implemented in the full fused loop.
`PLANNER BLOCKED` / `CONTROLLER BLOCKED` / missing WAVE means a failure or
limitation worth investigating. Inspect the JSON and optional CSV traces.

For any real-world flight, first establish calibration, timing, physical margins,
independent failsafe and ROS-specific integration separately.

## Source fidelity

The planner, estimator and core controller files have been copied without
algorithmic changes. The only compatibility adaptations are copying the
ROS-free synthetic plant, replacing ROS-node `make_plan` with its source-equivalent
helper, and changing test/harness imports. This is **not a new independently
tuned controller**.
