# Claude working history — pluto-swarm-sim hardware tuning

Read on demand (CLAUDE.md is the short, always-loaded summary). Newest at the bottom. One line per change/finding:
`date — what — why/evidence (log id) — undo`. Log ids are folders in `~/swarm_hw_logs/`.

## Findings that still hold
- Falls from height = thrust loss on low packs (3.70–3.80 V, after back-to-back runs, hot motors): throttle pinned at
  line+75, baro confirms, attitude level. Not a tuning error. (062802, 065203, 082754, 212138)
- Thrust needed rises ~50 counts over ~90 s of flight (motor/pack heating) and recovers after rest; a 1/V + warm-up
  model fits better than a voltage polynomial (sd 8.2 vs 11.8): need ≈ 1604 + 224(4.13−V) + 38(1−e^(−t/40)). Not implemented.
- Overshoot at take-off = feed-forward surplus at lift-off (resting voltage reads lower than in flight → line gives more;
  no ground-effect compensation) + soft z loop brakes with only 40–65 of the allowed 120 counts. (183910, 204641, 205319)
- Lost drones near y ≈ 0.8–0.9 m = left the camera view (view shrinks with height), not geofence. (204641, 205319)
- Marker 3 vs marker 2 (211336): xy err 6.8 vs 1.8 cm, z sd 9.4 vs 3.6 cm, tilt sd 1.5° vs 0.3°, roll corr ±26 vs ±4.
  Camera tracking and marker orientation verified equal → drone hardware.
- `CONTROLLER_EMERGENCY` holds in multi-drone runs were geofence (floor/ceiling/edge), not separation.
- Depth sometimes reads the floor under climbing drones; `small_marker_geometry` (tracker repo) can lock onto it.
  Fix proposed ("depth at floor but size says >0.3 m higher → use size"), not applied.

## Change log
- 2026-11-30 — tracker detection-consistency changes (ROI memory, hunt) — reverted on request; kept as
  `d455f_aruco_swarm.py.detect_changes_reverted` in the tracker repo.
- 2026-11-30 — separation layers: repulsion ~0.45 m, strong ~0.40 m, breach < 0.35 m; planner radius kept (0.50/0.62) —
  `params.layer_separations`, tests `tests/hardware/test_separation_layers.py` — undo: `params.py.bak_sep_075903`.
- 2026-11-30 — `min_start_sep_m` 0.80 → 0.55 in 4-drone/2-3-drone hardware files — `*.bak_startsep_*`.
- 2026-11-30 — formation spacing 1.00 → 0.75 (4-drone line at 1.0 m failed PREFLIGHT_FORMATION_FOV).
- 2026-11-30 — throttle fits: marker 1 → 1626+239; marker 2 → 1606+221; marker 0 → 1605+228 then set by hand
  1614+254 (user); marker 3 → 1610+230 with trims +25/−8 (21:21) — undo `*.bak_fit_20261130_212107`.
- 2026-11-30 — voltage fast-settling after arming (bridge) — reverted on request.
- 2026-11-30 — take-off z-command smoothing `takeoff.command_smoothing_s: 0.20` (jerky lift-off, 100–170 count jumps,
  183126) — `core.py`/`params.py` `*.bak_smooth_190135`; 0 = off. KEPT.
- 2026-11-30 — `tools/export_battery_dataset.py` + `Drone_Battery_Modelling/` (263 flights, NA = not available).
- 2026-11-30 — ceiling: `arena.max_height_m` 1.60 → 2.22 (z fence 1.38 → 2.00) — `*.bak_ceiling_*`.
- 2026-11-30 — take-off overspeed brake + marker 3 fit 1612+249 — reverted on request (`*.bak_brake_210101`).
- 2026-12-01 — CLAUDE.md + this file created.
- 2026-12-01 — git set up in place: `git init`, origin = GitHub `pluto-swarm-sim-main`, `reset origin/main`,
  `core.filemode false` (folder perms differ from the repo); `.gitignore` + logs/, log/, .venv/, *.bak_*, *.bak,
  .claude/settings.local.json, Drone_Battery_Modelling.zip — undo `.gitignore.bak_git_*`.
- 2026-12-01 — README rewritten: merged the GitHub sim README with the local v4.2 one, added real-hardware sections,
  removed the project name (as GitHub's last commit did) — undo `README.md.bak_readme_011450`.
- 2026-12-01 — CLAUDE.md hard rule: code is confidential — never fork / make public / push elsewhere (user request).
  `Drone_Battery_Modelling/` git-ignored. Today's backups (README/.gitignore/CLAUDE.md) deleted on request — undo via git history.
