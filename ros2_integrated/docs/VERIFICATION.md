# Verification performed when packaging — 2026-11-09

**Important distinction:** The Python math/closed-loop harness was executed here. ROS 2 `rclpy`, colcon, RViz and Gazebo are NOT installed in this execution environment. The ROS nodes are supplied as source and syntax-checked, but their runtime behavior must be tested by the teammate on a ROS installation.

## Source preservation

All three original algorithm source folders are copied from the uploaded archives without modification:

- `swarm_planner/*` from `Swarm_Planner_v2_1_Corrected_Tested (1).zip`
- `swarm_state_layer/*` from `GCS_Z_Estimation_Standalone_v3.zip`
- `swarm_cascaded_controller/*` from `InterIIT_Cascaded_PID_ROS2_v2_1_reviewed.zip`

New ROS adapters, synthetic sensor/plant implementation and offline integration harness live in `swarm_integration/*`. Simulation previews remain previews; no hardware bridge.

## Automated tests rerun in integration workspace

| Selection | Result | Notes |
|---|---:|---|
| Controller original tests + GCS original tests + new integration tests | **82 passed** | `upstream_tests/controller upstream_tests/estimator src/swarm_integration/tests`; original `examples/` imports also included |
| Planner original selected correctness, phase and base tests | **48 passed, 6 deselected** | Excluded some expensive planning/long simulations for this run |
| Planner selected V2 fixes | **12 passed, 6 deselected** | Excluded long sequence and long stop-ramp simulations |
| Python source compilation | **Passed** | `python -m compileall -q src` |
| ROS2 package build / launch / DDS / RViz | **NOT RUN** | No ROS2 installed |

Thus **142 selected executed tests passed**. This is **not** a claim that all original planner tests were run in this packaging pass.

## End-to-end three-core offline scenarios

Each test used 30-Hz synthetic camera packets, 20-Hz synthetic biased barometer, actual GCS V3 Kalman filter, corrected planner, original cascaded PID and a simplified first-order acceleration-lag RC-preview plant. The initial drones are airborne and spaced ~0.57 m apart. Random generator seed 22. No Gazebo physics or Pluto hardware.

| Drones | Formation | Time when WAVE began (simulated) | Tracking RMSE | Minimum true separation | Controller |
|---:|---|---:|---:|---:|---|
| 4 | line | 2.50 s | 0.0135 m | 0.5465 m | 369 SAFE_CANDIDATE; no blocks |
| 4 | circle | 6.04 s | 0.0165 m | 0.5198 m | 419 SAFE_CANDIDATE; no blocks |
| 7 | line | 1.80 s | 0.0143 m | 0.5521 m | Reached WAVE, no block |
| 7 | circle | 7.04 s | 0.0204 m | 0.5463 m | 419 SAFE_CANDIDATE; no blocks |
| 10 | line | 5.60 s | 0.0133 m | 0.5495 m | 1,119 SAFE_CANDIDATE; no blocks |
| 10 | circle | 8.38 s | 0.0207 m | 0.5509 m | 469 SAFE_CANDIDATE; no blocks |

Reported separations and RMSE are entirely dependent on the **idealized** plant, sensor assumptions and initial geometry; do not advertise them as hardware flight specifications.

## Runtime observations and limitations

Individual 4/7/10 offline runs succeeded. In the measured 4-circle and 10-circle runs, PID core P99 was 3.95 ms and 7.45 ms respectively, and whole offline-loop P99 was 8.84 ms and 19.77 ms. **A 20 ms controller tick is therefore tight for the integrated 10-drone Python workload** even without DDS. See `offline_benchmark_results.json`. However, repeatedly executing 10-drone circle after other runs in one driver occasionally caused unusually long completion times, so no dependable real-time guarantee has been established. The controller's 10-drone safety-constrained optimization and ROS scheduling must be profiled for 50-Hz deadlines in the teammate's installation. The offline core test is run faster than realtime for simple cases, but its wall-clock speed does not validate a multi-process DDS launch.

For initial reproduction:

```bash
cd InterIIT_Swarm_ROS2_Integrated
export PYTHONPATH="$PWD:$PWD/src/swarm_integration:$PWD/src/swarm_cascaded_controller"
python -m pytest -q upstream_tests/controller upstream_tests/estimator src/swarm_integration/tests
python -m swarm_integration.offline_bench --drones 4 --task circle --seconds 9
python -m swarm_integration.offline_bench --drones 10 --task circle --seconds 10
```

## Required teammate follow-up

1. Build ROS 2 packages with colcon.
2. Confirm 5 node processes start (sim plant, GCS estimator, planner, PID, metrics).
3. Verify 30/20/50-Hz topic rates and age/timestamp monotonicity.
4. Confirm `SAFE_CANDIDATE` during active acquisition and wave for each N=4,7,10.
5. Confirm minimum true separation and tracking RMSE using `/swarm/metrics`, with RViz visually validating formation/wave.
6. Inject camera dropout, check `BLOCKED` and absence of new RC candidates.
7. Record controller callback compute P95/P99, particularly N=10.
8. Only after these pass, consider Gazebo physical dynamics and actual camera-marker detection; still no real Pluto motor link.
