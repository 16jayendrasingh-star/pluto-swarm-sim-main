# CLAUDE.md — pluto-swarm-sim (real Pluto drones + D455 camera)

Context for Claude Code. Loaded every session: keep it SHORT and CURRENT. Long history lives in
`docs/claude/HISTORY.md` (read it before tuning, or when something "was tried before").

## ⟳ Keep this file up to date (mandatory)
After ANY change to code, config, tuning values, drone hardware facts, or workflow — and whenever a flight-log
analysis finds something new — update this file in the same turn:
- Edit the affected section (current values, open issues, commands). Replace stale facts; do not append contradictions.
- Add one dated line to `docs/claude/HISTORY.md` (what changed, why, evidence log id, how to undo).
- Keep this file under ~200 lines; move detail to HISTORY.md.
- Tell the user in your reply that CLAUDE.md / HISTORY.md were updated.

## Hard rules
- **This code is CONFIDENTIAL and must NEVER become public.** Never fork it, never change the repo visibility, never
  push to any remote other than `origin` (the private GitHub repo), never create gists/public repos/pastes, and never
  send code, configs or logs to any external service or website. Push to `origin` only when the user asks.
  If any request would expose it, refuse and warn the user.
- **Never arm or fly drones yourself.** The user flies, with `./kill.sh` ready. You only give commands.
- Before touching drones/camera/network: `pgrep -af "hardware_mission|tracker_node"`. While a launch runs: only
  passive reads (logs, files). Do not open the camera while the tracker holds it.
- **Change code/config only when the user explicitly asks.** Offer fixes, do not apply them unasked.
- Every edit: back up first as `<file>.bak_<tag>_<HHMMSS>` and say how to undo. Re-verify after writing.
  Undo a whole tagged change set: `./tools/revert_backup.sh <tag>` (dry run) then `--apply`.
- Treat the user's personal info as private.
- Other copies of this project may exist on the machine (e.g. `~/DRONAV3/...`, `~/Documents/ChatGPT/v2/...`). Say which
  copy your change is in.

## Environment
- ROS 2 Jazzy. Live flights: `ROS_DOMAIN_ID=42`. Tests: `ROS_DOMAIN_ID=77`.
- `build/swarm_v4/swarm_v4` is a symlink to `src/` → code/config edits apply on the next launch, no rebuild.
  (New machine: `colcon build --symlink-install` once.)
- Camera tracker is a SEPARATE repo: `~/d455f_aruco/d455f_aruco_ros2` (not in git here), started by
  `./run_d455_tracker.sh`. It stops publishing to ROS after ~25–30 min → restart it.
- Git: origin = PRIVATE GitHub repo `pluto-swarm-sim-main`, branch `main`, `core.filemode false`. Git-ignored:
  `logs/` (tracker logs ~1 GB), `log/`, `.venv/`, `*.bak_*`, `Drone_Battery_Modelling/` (regenerate with
  `tools/export_battery_dataset.py`). NOT in the repo: flight logs `~/swarm_hw_logs/` and the tracker repo — a new
  machine has neither unless copied. Commit/push only when the user asks.
- Tests: `ROS_DOMAIN_ID=77 python3 -m pytest -q -p no:cacheprovider tests/hardware tests/mission tests/controller tests/supervisor tests/planner`
  Known pre-existing failure: `tests/hardware/test_bridge_core_and_web_camera.py::test_page_config_time_and_status`.
  mission/supervisor/planner take ~13 min; controller+hardware ~35 s.

## Commands (give these to the user)
```bash
cd <repo> && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=42
./run_d455_tracker.sh                          # T1 camera (first)
./kill.sh                                      # T2 emergency disarm (motors stop, drone falls)
ros2 launch swarm_v4 hardware_mission.launch.py drones:=D1,D2 vision:=d455 d455_port:=0 dry_run:=false \
  task:=hover wave_seconds:=60 max_seconds:=110 \
  hardware_config:=$PWD/src/swarm_v4/config/<hardware_file>.yaml \
  params_file:=$PWD/src/swarm_v4/config/drone_params_d1_1m.yaml       # T3 mission; task:=line|circle (wave_seconds 15)
./operator.sh land        # gentle land of all drones (needs ROS_DOMAIN_ID=42 exported)
./battery.sh              # battery of all drones (only when no mission runs)
```
- `drones:=` must be consecutive from D1 → to fly a subset, use a config that puts those drones in D1..Dn:
  solo: `hardware_m0_alone` (marker 0), `hardware_d2_alone` (marker 1), `hardware_d3_alone` (marker 3);
  pairs: `hardware_m2_m3` (D1=m2, D2=m3), `hardware_m2_m0` (D1=m2, D2=m0), `hardware_m1_m3`; trio `hardware_3drone_m0`; all four `hardware.yaml`.
- Preflight: drones ≥ 0.55 m apart on the floor (refuses < 0.50), inside the start area; ACC calibration runs at
  every launch — don't touch drones until `ACC_CAL DONE`; `ACC_CALIBRATION_FAILED ... armed` = drone was still armed.
  (Was paused 04:55–05:54 on 2026-12-01 in the m2_m3 / m2_m3_m0 / m2_m0 files; re-enabled — now ON in every file.)

## Drones (identify by MARKER / MAC — IPs and slot names change; `./update_ips.sh` rewrites IPs by MAC)
`hover throttle = hover_throttle + hover_counts_per_volt × (4.13 − V)`; V = smoothed per-cell reading; 4.13 is just
the pivot. Controller adds −120…+75 counts around it; clamp 1100–1940 (1880 in the `*_alone` m0/d3 files).

| hardware.yaml | Marker | IP | MAC | Line | Trims r/p | Yaw off | Notes |
|---|---|---|---|---|---|---|---|
| D1 | 2 | .102 | 2c:f4:32:11:f7:50 | 1595 + 229 | 0 / +10 | 0 | best drone; holds well but sat on the floor 8 s at lift-off → `liftoff_boost_counts: 40` (only drone with a boost) |
| D2 | 1 | .104 | 2c:f4:32:51:af:29 | 1645 + 246 | +5 / +12 | 180 | comp cap 230 |
| D3 | 3 | .100 (was .105/.107) | 2c:f4:32:51:af:b7 (.100 answers as ..ae:82!) | 1618 + 240 | +25 / −8 | 0 | weakest: wobbles (tilt sd 5× D1), varying lean; suspect props/motors; most falls |
| D4 | 0 | .103 | 2c:f4:32:51:a9:69 | 1597 + 294 | +10 / 0 | −90 | sudden 15° flip + fall at 1 m (031252): check props |
Values must match in every `hardware*.yaml` that contains the marker. Refit with `./fit_throttle.sh --marker N --last 6`
(add `--write`; it backs up and edits all files with that marker).

## Key settings (`src/swarm_v4/config/drone_params_d1_1m.yaml`)
- Arena 3×3 m. **Fixed fence: x/y ±1.50 m** (controller, supervisor area, planner `inside()`; `params.ARENA_FENCE_XY_INSET_M
  = 0`), never shrunk by sigma (core.py no longer subtracts 3σ). z unchanged: 0.42…2.00 controller/planner, −0.10…2.02
  supervisor (`max_height_m: 2.22`). Supervisor lands a drone > 0.10 m outside (±1.60), disarms > 0.80 m (±2.30);
  controller drops it > 0.15 m outside (±1.65). Preflight start area stays ±1.20. Formation slots stay inset (0.32 m).
- LINE fixed along world y (`formation.line_angle_deg: 90`, `line_center_xy: [0, -0.05]` = camera y), no search;
  fails with `Fixed line ... does not fit` otherwise. Circle unchanged. Simulator defaults keep the old search/margins.
- Hover **0.70 m** (2026-12-01; wave 0.55–0.85 m); wave amplitude 0.15 m, period 6 s; formation spacing 0.75 m (separation
  unchanged → minimum spacing 0.64). At 0.70 m a 4-drone LINE along y does not fit the camera (refused); 2–3-drone lines
  and 2–4-drone circles plan.
- Separation: planner `min_separation_m 0.50` (clearance 0.62, Hungarian radius unchanged); controller repulsion starts
  ~0.45 m, stronger ~0.40 m (`controller_comfort/hard_base_m 0.36`); supervisor breach HOLD < 0.35 m xy (`params.layer_separations`).
- Take-off: climb 0.20 m/s, accel 0.12 (2026-12-01; ramp to 0.70 m ≈ 5.2 s; 0.25/0.20 leapt to 1.19 m), `stagger_s: 1.00`; `command_smoothing_s: 0.20`. Identity check (hardware node
  `v4_executive_node.py` → `IdentityMonitor` args): judged at 15 cm lift (rise/spurious 0.15 m held 0.3 s, ground = median
  of 10 samples), tolerance 0.4 × stagger = 0.40 s, no-rise 4 s. Was 5/7 cm instant, 0.25 s → false `IDENTITY_MISMATCH`. (z-command low-pass in TAKEOFF/SETTLE only).
  Ground-effect feed-forward ON, mild (2026-12-01): −30 counts at 0.10 m, −15 at 0.25, 0 from 0.40 (TAKEOFF/SETTLE/HOLD).
  Height integrator winds DOWN at ¼ rate in TAKEOFF and the first 6 s of SETTLE (`settle_slow_windup_s`, core.py);
  the hover task stays in SETTLE for the whole hover, hence the time limit. Same 6 s limit for the 0.2 s z-command
  smoothing in SETTLE (`settle_az_smoothing_window_s`); TAKEOFF always smoothed.
- Lift-off base (2026-12-01): F1 bridge `LineVoltage` (bridge_core.py): hover line uses reading +0.05 V while disarmed and
  max(reading, arm reading +0.05) tracked with τ 0.5 s for 6 s after arming (hardware `telemetry.liftoff_v_jump_per_cell`,
  `post_arm_fast_s`, `post_arm_tau_s`; failsafes use raw V). F2 `takeoff.base_offset_rc: -20` in TAKEOFF + first 3 s of SETTLE,
  faded over 3 s, bumpless into the integrator (core.py `takeoff_base_offset`). Flown: peaks m1 0.86–0.95, m3 0.71, m0 0.73.
  Per-drone lift-off boost (bridge `LiftoffBoost`, hardware `drones.Dn.liftoff_boost_counts/_s/_fade_s`, default 0): +counts from
  the first throttle > 1300 after arming, held 3 s, faded 3 s. Only marker 2 = 40 (2026-12-01). UNTESTED in flight.
- Planner `formation.recovery_hold_height: true`: in RECOVERY braked drones steer back to the planned height and the
  re-plan hold is at hover z (was: a sag became the new height). PLANNER_RECOVERY events log `trigger`
  (tracking error vs 0.24 m pause; yielding pairs with distance/closing).
- z gains soft on purpose, tightened a little 2026-12-01 (pos_kp z 0.65 was 0.55, vel_kp z 1.0 was 0.9, vel_ki z 0.75 was 0.60); max_accel_z up 1.0 / down 1.6.
- Failsafe: `batt_land_v 3.50`, `batt_warn_v 3.60` (too low — see open issues).
- Camera: D455 at 2.80 m, ~90° HFOV, mount (0.24, −0.05). Visible y at 1.0 m ≈ −1.06…+0.96, at 1.3 m ≈ −0.89…+0.79,
  at 2.0 m ≈ −0.50…+0.40 → **start drones within x ±1.0, y ±0.6**; above ~1.3 m off-centre drones leave the view.

## Flight logs
- `~/swarm_hw_logs/live_<YYYYmmdd_HHMMSS>/record.jsonl` (+ `mission_v4_n*_report.json`: outcome, `faults_logged`).
  Lines: `{"t", "topic", "data"}`. Useful topics: `/swarm/mission_status` (phase, mission_t0, events),
  `/swarm/Dn/telemetry` (rc_sent [roll,pitch,thr,yaw], battery_v_per_cell(_smoothed), hover_throttle_eff, roll/pitch rad,
  baro, state, link_ok), `/swarm/Dn/estimated_state` (p, v), `/swarm/Dn/estimator_health`, `/swarm/rc_candidates`
  (accel_world_mps2), `/swarm/control_status`, `/swarm/perception/detections` (drone_id↔marker_id).
- Quick summary: `python3 tools/flight_log_index.py --since live_<stamp>`. Dataset export:
  `python3 tools/export_battery_dataset.py` → `Drone_Battery_Modelling/`.
- Pitfalls: recorder keeps ~4–5 msgs/s per topic; detections are one marker per message, so counts per marker are a
  sampling artifact. The reference/target height is NOT recorded. The Pluto battery reading jumps UP 0.03–0.13 V within
  2–4 s of arming. Tracker raw logs: `logs/aruco_swarm_raw_*.log` (rotating `.1`, `.2`).

## Open issues (update as they change)
1. **Touchdown not detected** after landing: drones sit armed at ~hover throttle, hopping (speed noise > 0.05 m/s test;
   baro unreliable). Workaround: `./operator.sh land` again or `./kill.sh`. Fix proposed, not applied.
2. **Low batteries cause falls**: at 3.70–3.83 V (reported) a hovering drone suddenly sinks, controller hits the +75 cap, floor
   GEOFENCE → SWARM_LAND (2026-12-01: 031626, 032032, 032130). Charge to ≥4.1 V. Proposed (not applied): preflight min V ~3.85,
   `failsafe.min_flying: 1`, `batt_land_v` ~3.75, `max_accel_z` 1.4.
3. **Marker 3**: flew one pack all day 2026-12-01 without recharge (4.10 V 02:45 → 3.79 V 04:58). Below ~3.9 V its pack sags
   steeply (needs ~410 counts/V vs line 240): 1720 at 3.90 V, > hover+75 cap at 3.80 V → stuck hopping at 0–0.3 m. Fine at 4.10 V
   (z 0.98 ± 6 cm). Charge it; no preflight battery minimum exists. Wobble/lean still higher than D1.
4. **Wi-Fi RC link drops** right after arming on low packs (`RC_LINK_LOSS_PERSISTS` → swarm land).
5. Take-off leaps (ground effect + lift-off push + late, soft brake): marker 1 0.87–1.19 m then dip 0.29–0.41 m
   (064139…071306); after climb 0.20/0.12 + mild ground effect + slow SETTLE windup: smoother climb, still 1.05–1.50 m
   (0722–0732). Cause: lift-off base 10–50 counts too high (post-arm battery jump +0.02…0.12 V, pack spread ±15,
   ground effect). F1+F2 applied 07:38: UNTESTED in flight.
   Overspeed brake was tried earlier and reverted on request.
6. Planner camera-bounds check ignores the camera mount offset (0.24, −0.05) (5 cm conservative for the y-line). Not fixed.
7. 0.45 m spacing would need planner separation changes (formula floor, sigma factor); user chose to keep separation
   (2026-12-01). Offline sim `mission/executive.py` now takes `image_size` and `floor_tags` for the real D455 setup.
