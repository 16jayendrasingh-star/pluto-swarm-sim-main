# Inter-IIT Swarm — Integrated Ground / Vision / Six-DoF Demo

**This ZIP includes the original Python-only planner, GCS fusion, cascaded controller and CBF/QP code, and a new single closed-loop simulator.** It is *not* a complete flight-qualified ROS package or Pluto firmware replica. Calibration is required.

## Installation

Python 3.11+ recommended (tested under Python 3.13 in this session).

```powershell
python -m pip install -r requirements.txt
python -m pip install -r requirements-vision.txt
python -m pip install -r requirements-dev.txt
```

## Integrated flight — start here

```powershell
python run.py --mode full-flight --drones 4 --task circle --seconds 28
python run.py --mode full-flight --drones 7 --task circle --seconds 28
python run.py --mode full-flight --drones 10 --task circle --seconds 40
```

Or with fault injection / physics calibration:

```powershell
python -m swarm_simulation.integrated_flight --drones 10 --task circle --seconds 40 --out full_flight_outputs
python -m swarm_simulation.integrated_flight --drones 7 --camera-hfov 30 --seconds 5
python -m swarm_simulation.integrated_flight --drones 4 --camera-drop-after 1.2 --seconds 5
python -m swarm_simulation.integrated_flight --drones 4 --plant-params calibrations/my_measured_parameters.json
```

Outputs: `full_flight_outputs/full_circle_N_report.json`, `full_N_telemetry.csv`, `full_N_preflight_raw.png`, `full_N_last_camera.png`, and, if reached, `full_N_wave_camera.png`. A failure exits with code 2 when run as a module; the JSON explains why. `run.py` prints the JSON but does not fail the process on ABORT.

## Automated tests

```powershell
python -m pytest -q tests/simulation/test_integrated_flight.py
```

## Important

- `run.py --mode nominal` is the **old point-mass shortcut**. It still exists for backwards-compatible unit tests, but it is **not** the validated camera pipeline.
- `full-flight` uses a raster camera whose *rendering* knows the simulator state; the detector knows pixels and a separate height observation. It never gets direct drone world XY.
- The simulated onboard PID is a stand-in, **not** MagisV2 or actual angle-mode firmware.
- This archive has no STEP CAD, so no geometrically exact collision meshes, measured inertia or airframe model can be generated.
- See `docs/INTEGRATED_SYSTEM.md` and `docs/ROS_TEAM_HANDOFF_V2.md` before ROS integration.
