# Standalone planner verification — 9 November 2026

## Automated test suite

- Command: `python -m pytest -q`
- Result: **72 passed** (includes 9 new targeted tests for this patch).
- Additional phase stress: five persistent random 10-drone lag/lead patterns, 500 coordinator updates each, with a deliberately shuffled circular slot order and narrow clearance margin. All five completed without phase-optimizer infeasibility. This is a finite test, not a global guarantee.

## Full idealized reference-following missions

All runs use initial positions generated with seed=8, a 20 ms discrete simulation step, and independently sampled position noise with standard deviation 0.012 m. Simulated robots track the planner with an 80% position correction each step. **No physics-engine dynamics, actual PID, Pluto RC commands, camera delay or ROS 2 middleware are modeled.**

| Drones | Formation | Mission result | Wave began at simulated time | Minimum observed 3-D separation |
|---:|---|---|---:|---:|
| 4 | Line | WAVE reached | 4.04 s | 0.5600 m |
| 4 | Circle | WAVE reached | 6.04 s | 0.6022 m |
| 7 | Line | WAVE reached | 12.80 s | 0.5294 m |
| 7 | Circle | WAVE reached | 5.14 s | 0.5832 m |
| 10 | Line | WAVE reached | 18.94 s | 0.5297 m |
| 10 | Circle | WAVE reached | 5.98 s | 0.5635 m |

The configured *planned* clearance is 0.50 m. The observed separations above are from the idealized follower only; no collision margin is proven for physical drones.

At N=10 the outputs show a true moving travelling wave: Z ranged approximately 0.78–1.02 m. In the line scenario one drone's XY position stayed fixed (0 m displacement between selected WAVE samples); in the rotating circle scenario its XY moved roughly 1.48 m between those same selected samples. This confirms nontrivial trajectory generation, not simply a static formation label.

## Stop, HOLD and chaining

- N=4 line -> stop -> HOLD -> circle -> stop -> HOLD: completed both missions; minimum observed separation 0.528 m, maximum successive reference-position step 0.0096 m.
- N=10 circle -> stop -> HOLD: completed, minimum observed separation 0.564 m, maximum successive reference-position step 0.011 m.
- Stale estimates during HOLD now return BLOCKED with no normal references.
- Large acquisition deviations beyond the configured abort threshold now return REPLAN_REQUIRED with no normal references.

## Run on your machine

After extracting this folder and opening a terminal **inside** it:

```powershell
python -m pip install -r requirements.txt
python -m pytest tests -q
python -m swarm_planner.cli --task circle --drones 10 --noise 0.012 --wave-seconds 8
python -m swarm_planner.simulate --drones 10 --task line --duration 100 --noise 0.012
```

The `verification_results/` JSON files contain the complete recorded synthetic drone positions and planner setpoints for each of the six missions. The small `sequence_*.json` files record complete stopped and held missions.

## Scope of validity

These results demonstrate that the **standalone planner** can produce and evolve trajectories in tested synthetic scenarios, and that targeted failure conditions are detected. They do **not** prove that the entire GCS V3 → PID → Pluto system works. The real-time ROS 2 wiring, controller dynamics, physical command adapter, measurement latency and independent emergency response are still outstanding.
