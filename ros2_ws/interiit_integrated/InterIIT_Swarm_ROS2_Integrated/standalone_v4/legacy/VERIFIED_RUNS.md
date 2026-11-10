# Reproducible validation records — do not confuse with hardware validation

**All results below use the uncalibrated 6-DoF quadrotor demo plant, overhead raster ArUco detector, GCS fusion, cascaded PID and safety filter in one loop.** Running the simulator to 28 seconds does NOT prove continuous-time, worst-case or hardware safety. `min separation` is computed in the *evaluation harness* using physics ground truth; these coordinates are not sent to the estimator.

## Default-configuration testing history (same geometry and camera, older acquisition rate)

These are the first integrated results with **0.30 m/s acquisition path speed and 0.45 m/s² acquisition path acceleration**. The current ZIP config is slower, **0.22 m/s and 0.40 m/s²**, so do not represent these as the results of the present defaults.

| N | Seed | Seconds simulated | WAVE entry (s) | Min true center distance (m) | 99th percentile control tick (ms) | Outcome |
|---:|---:|---:|---:|---:|---:|---|
| 4 | 22 | 28 | 15.20 | 0.640 | 37.81 | WAVE, no reported abort |
| 7 | 22 | 28 | 13.52 | 0.618 | 83.85 | WAVE, no reported abort |
| 8 | 22 | 28 | 14.62 | see JSON | 48.49 | WAVE, no reported abort |
| 10 | 22 | 28 | 18.46 | 0.639 | 83.41 | WAVE, no reported abort |
| 10 | 42 | 28 requested | **Never** | see JSON | 76.76 | **ABORT at 9.35 s: acquisition CBF infeasible** |

The timing results include concurrent local benchmarking and should not be treated as a reproducible hard worst-case. They show **missed intended 20 ms 50Hz budget**, so a real-time ROS execution claim is not supported.

## Slower envelope (current defaults)

The archive contains the latest available slow-envelope outcomes under `validation_outputs/slow_0p22/`. Results from additional full runs should be obtained by rerunning `tools/acceptance.py` on the target system; a short simulation may still be in `ACQUIRE` without having failed.

- N=10, seed 22, 32 s: WAVE at **14.78 s**, no abort, min center separation 0.6535 m; controller tick p99 46.47 ms.
- N=4, seed 22, 28 s: WAVE at **18.68 s**, no abort, min separation 0.6519 m, controller tick p99 33.57 ms.
- N=7, seed 22, 28 s: WAVE at **16.40 s**, no abort, min separation 0.6457 m, controller tick p99 40.07 ms.
- N=8, seed 22, 28 s: WAVE at **17.80 s**, no abort, min separation 0.6328 m, controller tick p99 92.18 ms.
- N=10, seed 42, 25 s: **ACQUIRE**, no abort yet, min center separation 0.6386 m, controller tick p99 89.84 ms. This intermediate snapshot was **not a wave success**.
- N=10, seed 42, 42 s: **WAVE at 25.16 s**, no abort, min center separation 0.6384 m, controller tick p99 **105.06 ms**. The extended run finally completed acquisition after three same-slot recovery replans. Real-time timing still fails.

## Targeted tests

- `python -m pytest -q tests/simulation/test_integrated_flight.py`: **6 passed**, covering generated raster + ArUco detection, blank-frame rejection, motor/attitude response, full-loop ground-start smoke test, narrow FOV preflight block and camera dropout abort.
- `python -m pytest -q tests/simulation/test_integrated_flight.py tests/controller/test_pid_fixes.py tests/planner/test_phase_sync.py`: **34 passed** during development.
- A full-project test-suite attempt exceeded the execution budget. We do **not** claim all original tests passed after these changes.

## What successful WAVE does and doesn't establish

It verifies that the architecture is wired through real pixel-detection calls and that the simulated plant can follow the nominal mission for those exact initial positions and simulated conditions. It does **not** establish real camera rate, camera resolution, rotor inertia, motor thrust, Cleanflight/MagisV2 gains, Wi-Fi latency, real-time deadlines, collision probability or emergency land/kill policy. No flight-ready claim is made.

## How to reproduce / falsify

```
python -m swarm_simulation.integrated_flight --drones 10 --task circle --seed 22 --seconds 35 --out acceptance_seed22
python -m swarm_simulation.integrated_flight --drones 10 --task circle --seed 42 --seconds 45 --out acceptance_seed42
python tools/acceptance.py --drones 4 7 8 10 --seeds 22 42 --seconds 45
python tools/acceptance.py --drones 4 7 8 10 --seeds 22 42 --seconds 45 --strict-50hz
```

A case must fail acceptance if it aborts, never reaches WAVE within the specified horizon, crosses the evaluated hard minimum, or misses the strict timing budget when requested. Do not suppress non-passing cases.
