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
  pairs: `hardware_m2_m3` (D1=m2, D2=m3), `hardware_m1_m3`; trio `hardware_3drone_m0`; all four `hardware.yaml`.
- Preflight: drones ≥ 0.55 m apart on the floor (refuses < 0.50), inside the start area; ACC calibration runs at
  every launch — don't touch drones until `ACC_CAL DONE`; `ACC_CALIBRATION_FAILED ... armed` = drone was still armed.

## Drones (identify by MARKER / MAC — IPs and slot names change; `./update_ips.sh` rewrites IPs by MAC)
`hover throttle = hover_throttle + hover_counts_per_volt × (4.13 − V)`; V = smoothed per-cell reading; 4.13 is just
the pivot. Controller adds −120…+75 counts around it; clamp 1100–1940 (1880 in the `*_alone` m0/d3 files).

| hardware.yaml | Marker | IP | MAC | Line | Trims r/p | Yaw off | Notes |
|---|---|---|---|---|---|---|---|
| D1 | 2 | .128 | 2c:f4:32:11:f7:50 | 1606 + 221 | 0 / 0 | 0 | best drone: hover ±2 cm; learns roll ≈ −22, pitch +5 |
| D2 | 1 | .132 | 2c:f4:32:51:af:29 | 1626 + 239 | 0 / 0 | 180 | comp cap 230 |
| D3 | 3 | .150 | 2c:f4:32:51:af:b7 | 1610 + 230 | +25 / −8 | 0 | weakest: wobbles (tilt sd 5× D1), varying lean; suspect props/motors; most falls |
| D4 | 0 | .199 | 2c:f4:32:51:a9:69 | 1614 + 254 | +10 / 0 | −90 | — |
Values must match in every `hardware*.yaml` that contains the marker. Refit with `./fit_throttle.sh --marker N --last 6`
(add `--write`; it backs up and edits all files with that marker).

## Key settings (`src/swarm_v4/config/drone_params_d1_1m.yaml`)
- Arena 3×3 m; `max_height_m: 2.22` → z geofence 2.00 m (controller), 2.02 (supervisor); xy fence ±1.28 m.
- Hover 1.00 m; wave amplitude 0.15 m, period 6 s; formation spacing 0.75 m.
- Separation: planner `min_separation_m 0.50` (clearance 0.62, Hungarian radius unchanged); controller repulsion starts
  ~0.45 m, stronger ~0.40 m (`controller_comfort/hard_base_m 0.36`); supervisor breach HOLD < 0.35 m xy (`params.layer_separations`).
- Take-off: climb 0.15 m/s, accel 0.20; `command_smoothing_s: 0.20` (z-command low-pass in TAKEOFF/SETTLE only).
  Ground-effect feed-forward is DISABLED.
- z gains soft on purpose (pos_kp z 0.55, vel_kp z 0.9, vel_ki z 0.60); max_accel_z up 1.0 / down 1.6.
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
2. **Low batteries cause falls** (thrust at +75 cap at ~3.60–3.80 V). Proposed `batt_land_v` → ~3.70. Not applied.
3. **Marker 3 hardware** (wobble/lean/weak lift) — prop-swap test pending.
4. **Wi-Fi RC link drops** right after arming on low packs (`RC_LINK_LOSS_PERSISTS` → swarm land).
5. Take-off still leaps on some drones (feed-forward surplus + ground effect + soft brake). Overspeed brake was tried
   and reverted on request.
6. Planner camera-bounds check ignores the camera mount offset (0.24, −0.05). Not fixed.
