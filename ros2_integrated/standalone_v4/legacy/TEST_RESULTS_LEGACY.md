# Verified local Python-only tests (2026-11-09)

- `python -m pytest -q tests/controller tests/estimator tests/test_acquisition_recovery.py -x`: **80 passed**.
- `python -m pytest -q tests/planner/test_correctness_patch.py tests/planner/test_phase_sync.py -x`: **24 passed**.
- `python run.py --mode headon --drones 4 --task circle --seconds 12 --relative-speed 0.30`: replan once, wave 8.24 s, min true separation 0.5057 m, first_failure null.
- `python run.py --mode nominal --drones 4 --task circle --seconds 12 --schedule parallel`: wave ~6.04 s, min true separation 0.5198 m, 569 SAFE_CANDIDATE ticks.
- `python run.py --mode planner --drones 4 --task line --seconds 12`: reached WAVE.
- `python run.py --mode estimator`: completed synthetic estimator benchmark.

Remaining planner legacy tests are included for independent review but were **not** included in the 104 verified passes. The full exhaustive test run was not completed; do not cite 104 as an all-suite total.

All simulations are idealized point-mass/measurement benchmarks, not live flight/ROS certification. Hardware timing, packet delivery and failsafe remain unverified.
