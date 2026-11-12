# Planner V2.1 — Correctness Patch (9 November 2026)

## Scope

This patch updates the **standalone swarm reference planner**, not the estimator, cascaded PID, Pluto firmware, or ROS 2 runtime. Inputs remain `DroneState`; outputs remain `PlannerOutput` with per-drone position, velocity, acceleration setpoints. The mission/formation API remains compatible with V2.1. Basic safety response is to enter `BLOCKED` or `REPLAN_REQUIRED`, report the cause, and stop publishing normal motion references. An external independent safety-command source is REQUIRED for real flight.

## Confirmed corrections

1. `paths.py`: the straight-segment clearance test now evaluates the closest 3D point and the closest 2D point *within the intersection with the vertical downwash slab*. The old check could miss some diagonal downwash crossings. Implemented with scalar math to keep graph search efficient.
2. `phase_sync.py`: added optional `circle_order` to describe the actual physical ring. All circular spacing constraints, circle gap verification, and the neighboring-rate smoothness term now use assigned slot order, not drone ID order. `mission.py` supplies the Hungarian-derived order.
3. `phase_sync.py`: circular neighbor constraints now reserve approximate relative-rate braking distance before consuming the remaining angular clearance. This prevents a reproducible constrained-optimizer deadlock from excessive persistent lag correction. Phase corrections are still bounded by speed, slew, and offset limits; infeasibility still stops the normal planner references.
4. `mission.py`: strong tracking-error detection now runs during ACQUIRE and WAVE. The ACQUIRE timeline is no longer allowed to continue blindly when actual drone position differs grossly from its reserved path.
5. `mission.py`: COMPLETE/HOLD references are no longer returned before health checks. Estimator freshness, separation and workspace are checked, and hold references are revalidated.
6. `mission.py`: short-horizon measured closing-motion check added to the health gate. Uses constant-velocity prediction for 0.15 s by default; not a high-fidelity collision avoidance mechanism.
7. `mission.py`: acquisition starts are projected from recent stamped states to the common planning epoch; a drone moving faster than `max_start_speed_m_s=0.15` is rejected rather than given a zero-velocity start trajectory. **Future-dated state extrapolations are not rewound.**
8. `paths.py` and `models.py`: the A* search actually honors `cfg.max_astar_nodes`; the default is now explicitly 2500, corresponding to the old effective 3D search cap. Adjust only after profiling.

## Verify

From this directory, with Python 3.10+:

```bash
python -m pip install -r requirements.txt
python -m pytest tests -q
python -m swarm_planner.simulate --drones 4 --task both --duration 30
python -m swarm_planner.simulate --drones 10 --task circle --duration 100
python -m swarm_planner.cli --task line --drones 7 --noise 0.012
```

The `verification_results` folder contains generated JSON reference-tracking demonstration records, summary output and a chained-task demonstration. These are from an idealized kinematic follower and must not be presented as evidence that Pluto hardware or the PID works.

## What still needs engineering and physical validation

- No full GCS V3 state-estimator adapter, cascade PID, yaw/heading interface, ROS 2 node, real telemetry transport, or Pluto command mapping is included here.
- A planner status with **no setpoints is not a hover, brake or land command**. Real drone flight requires an independent, tested safety controller and communication watchdog.
- Simple constant-velocity collision prediction does not model disturbances, covariance growth, motor lag, downwash forces or uncertain delayed measurements. No flight-safety guarantee.
- Acquiring a formation starts with near-hovering drones. Velocity-matched trajectory generation from arbitrary flying initial conditions is not implemented.
- Geometric formation selection and priority planning are heuristics; they may reject physically feasible arrangements, and long staged acquisitions are possible.
- Extremely large errors, repeated local saturation, or collisions require the separate advanced recovery policy planned for the next development stage.
- Run `plan_now(now)` outside any timing-critical control callback: path search can take seconds for a crowded 10-drone problem.

## New regression coverage

`tests/test_correctness_patch.py`: downwash cross-slab segment, nontrivial 10-drone slot mapping and sustained lags, invalid slot order, extreme ACQUIRE tracking error, stale/fresh HOLD handling, fast initial motion, measured closing risk, and time-aligned acquisition start.
