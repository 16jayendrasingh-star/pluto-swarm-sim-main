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
- Laptop LAPTOP-NJC9LBKJ (WSL): tracker installed 2026-12-01 from `d455_pipeline.zip` (old copy kept as
  `~/d455f_aruco/d455f_aruco_ros2.bak_pipeline_161133`). WSL needs the camera attached first, from Windows:
  `usbipd attach --wsl --busid <id of 8086:0b5c>` (again after every replug/reboot). Scripts need `chmod +x`.
- `camera.calibration_file` in `hardware*.yaml` is a bare file name (relative to the config's folder); never an absolute path.
- Camera tracker is a SEPARATE repo: `~/d455f_aruco/d455f_aruco_ros2` (not in git here), started by
  `./run_d455_tracker.sh`. It stops publishing to ROS after ~25–30 min → restart it.
  The tracker that RUNS is the copy in `ros2/install_jazzy/.../swarm_world.py` (not the source next to it): patch both.
  Works with a RealSense D435 too (opens the first device). Floor calibration (2026-12-02, tag anyheight_220046):
  `--floor-height-hint` (launcher passes 2.77) is only a first try; if no plane is found there it searches any height
  0.3–6 m (bench tests; camera must still face down, floor/desk ≥ 45 % of depth samples). Real flights unchanged.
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
ros2 run swarm_v4 dashboard_node --ros-args -p mode:=hardware   # T4 live 3-D web dashboard, http://<host>:8085/
ros2 run swarm_v4 dashboard_node --ros-args -p mode:=hardware -p control:=true   # T4 + LAUNCH/LAND/KILL, http://localhost:8085/
```
- **Pitfall:** if only the first line of the launch command runs (lost `\` continuation), the defaults are used:
  `task:=circle`, wave 10 s, `config/hardware.yaml`, and `drone_params_hardware.yaml` (0.85 m hover, OLD soft z gains,
  no take-off fixes) → leap to ~1.1 m and dip to ~0.4 m (live_20261201_122623). Give users one-line commands.
- Dashboard (`nodes/dashboard_node.py`, page + vendored three r147 in `src/swarm_v4/dashboard/`): `mode:=hardware`
  (default) is read-only, publishes nothing, POST /api/sim/* → 403. `mode:=sim` (judge sandbox) launches/kills one
  headless `v4_mission.launch.py` in its own process group; refuses ROS_DOMAIN_ID=42 and refuses to start while
  pluto_bridge/hardware_mission runs. Hardware params default `drone_params_d1_1m.yaml` (`-p params_file:=` to match the
  flight); `-p overlay_url:=http://localhost:8080/overlay.jpg` shows the browser-webcam overlay. Tests: `tests/viz/test_dashboard.py`.
  Sim task: circle | line only ('both' removed 2026-12-02). Cards hide the nominal CLOSED_LOOP pill; show CAM ms (camera-fix
  age, VISION STALE > 200 / LOST > 500 ms). Top bar: TASK chip, 'In formation k/N' (error ≤ 8 cm).
- Dashboard control (2026-12-02, `-p control:=true`, hardware only, binds 127.0.0.1): LAUNCH 1–4 drones = D1..Dn of the
  chosen hardware*.yaml (all files list 4; order decides), circle|line, LIVE/DRY; needs confirm tick, tracker running, no
  mission running, domain 42 (dry run: any). Mission survives dashboard exit (log `~/swarm_hw_logs/dashboard_launch_*.log`).
  LAND ALL / KILL (= operator.sh land / kill.sh) fixed bottom right; STOP PROCESS refused while armed. RGB-D/RGB = display
  only. CAMERA FEED (key C) shows `/tmp/d455_preview.jpg`, written by the tracker (patched, env D455_PREVIEW_JPEG, set by
  run_d455_tracker.sh; DASH_PREVIEW=0 off; not in --headless). KILL shows emergency_disarm's verdict in the panel.
  E2E-tested with fakes (41/41, 2026-12-02); NOT flown yet; ./kill.sh stays the primary kill.
- `drones:=` must be consecutive from D1 → to fly a subset, use a config that puts those drones in D1..Dn:
  solo: `hardware_m0_alone` (marker 0), `hardware_d2_alone` (marker 1), `hardware_d3_alone` (marker 3);
  pairs: `hardware_m2_m3` (D1=m2, D2=m3), `hardware_m2_m0` (D1=m2, D2=m0), `hardware_m1_m0` (D1=m1, D2=m0), `hardware_m1_m3`, `hardware_m0_m3` (D1=m0, D2=m3); trios `hardware_3drone_m0` (m2,m1,m0), `hardware_m1_m0_m3` (D1=m1, D2=m0, D3=m3); all four `hardware.yaml`.
- Preflight: drones ≥ 0.55 m apart on the floor (refuses < 0.50), inside the start area; ACC calibration runs at
  every launch — don't touch drones until `ACC_CAL DONE`; `ACC_CALIBRATION_FAILED ... armed` = drone was still armed.
  (Was paused 04:55–05:54 on 2026-12-01 in the m2_m3 / m2_m3_m0 / m2_m0 files; re-enabled — now ON in every file.)

## Drones (identify by MARKER / MAC — IPs and slot names change; `./update_ips.sh` rewrites IPs by MAC)
`hover throttle = hover_throttle + hover_counts_per_volt × (4.13 − V)`; V = smoothed per-cell reading; 4.13 is just
the pivot. Lines should sit ~+20…+25 above the steady-hover need (marker 3 holds −19…−33): that margin gives
a clean lift-off against the −20 take-off offset and ground-effect reduction; the controller removes it in hover. Controller adds −120…+75 counts around it; clamp 1100–1940 (1880 in the `*_alone` m0/d3 files).

| hardware.yaml | Marker | IP | MAC | Line | Trims r/p | Yaw off | Notes |
|---|---|---|---|---|---|---|---|
| D1 | 2 | .102 | 2c:f4:32:11:f7:50 | 1610 + 256 | 0 / −7 | 0 | best drone; tuned 14:4x like marker 3: line ~+22 above the steady-hover need at every V (need 1621 at 4.00 V, fit of 8 flights 141320..143649 weighted to 4.0 V); an exact-need line (1588) lifts slower; was 1608 + 224, pitch trim +10; offsets shifted ~13–14h; boost OFF; not flown yet |
| D2 | 1 | .104 | 2c:f4:32:51:af:29 | 1645 + 246 | +5 / +12 | 180 | comp cap 230; 09:30–09:42 lost thrust (sank to the floor 093430, could not lift 094240); after the user's hardware check 10:06 fine again (−18, ±0.03 m); 14:5x margin check: line ~+15 above need at 4.0 V but only +4 at 3.9 (needs ~358/V) — proposed 1640 + 340 (not applied); **16:55 sudden drop again** at 4.00 V: 0.70 → 0.33 m in 1 s at 1697–1749 (~+40…+95 over need), link fine → check props/motors before tuning |
| D3 | 3 | **.101** (18:3x on request; was .100 → taken by another device dc:45:…; earlier .105/.107) | 2c:f4:32:51:af:b7 (board answers as ..ae:82! → `./update_ips.sh` can't find it) | 1618 + 240 | +25 / −8 | 0 | weakest: wobbles (tilt sd 5× D1), varying lean; suspect props/motors; most falls |
| D4 | 0 | .103 | 2c:f4:32:51:a9:69 | 1630 + 220 | +10 / 0 | −90 | **14:5x like marker 3**: ~+22 above the steady-hover need at 4.0 V (need ~1637; old 1605 + 267 was +3, −9 at 4.1); slope from 3 flights only; boost OFF since 14h (was 40); 15° flip + fall at 1 m (031252) and AGAIN 170915 (−16° in 0.4 s, 0.6 m → floor, sticks opposing, 3.85 V; tilt sd 4.6° in ACQUIRE vs m2 1.3°): check props/motors; 193336 (3.92 V): line +42…+46 over need (fit 1594 + 177, 6 flights) → leapt to 1.06 m in 1.7 s, hung 0.9–1.0 m for 10 s, bobs most (sd 7.8 cm); proposed ~1616 + 177 (not applied) |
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
  and 2–4-drone circles plan. **Min circle radius 0.75 m** (`formation.min_circle_radius_m`; 19:2x on request, was 0.55; 1.0 m tried 17:13,
  undone): 2 drones 1.50 m apart, 3 drones 1.30, 4 drones 1.06. Start drones near r ≈ 0.75, nobody in the centre. Lines unchanged (2-drone line 0.75 apart).
- Separation: planner `min_separation_m 0.50` (clearance 0.62, Hungarian radius unchanged); controller repulsion starts
  ~0.45 m, stronger ~0.40 m (`controller_comfort/hard_base_m 0.36`); supervisor breach HOLD < 0.35 m xy (`params.layer_separations`).
- Take-off: climb 0.20 m/s, accel 0.12 (2026-12-01; ramp to 0.70 m ≈ 5.2 s; 0.25/0.20 leapt to 1.19 m), `stagger_s: 1.00`; `command_smoothing_s: 0.20`. Identity check (hardware node
  `v4_executive_node.py` → `IdentityMonitor` args): judged at 15 cm lift (rise/spurious 0.15 m held 0.3 s, ground = median
  of 10 samples), tolerance 0.4 × stagger = 0.40 s, no-rise 15 s (was 4 → 10 → 15, 2026-12-01); TAKEOFF_TIMEOUT = ramp + n×stagger + 12 + 6×n s (3 drones ≈ 38 s; was +12,
  +8 before); SETTLE_TIMEOUT needs > 25 s since take-off AND > 15 + 3×n s since ALTITUDE_REACHED (was 25 s only). TAKEOFF
  ends only when ALL drones are within ±0.10 m of hover height at the same instant (slow with 3 drones). Was 5/7 cm instant, 0.25 s → false `IDENTITY_MISMATCH`. (z-command low-pass in TAKEOFF/SETTLE only).
  Ground-effect feed-forward ON, mild (2026-12-01): −30 counts at 0.10 m, −15 at 0.25, 0 from 0.40 (TAKEOFF/SETTLE/HOLD).
  Height integrator winds DOWN at ¼ rate in TAKEOFF and the first 6 s of SETTLE (`settle_slow_windup_s`, core.py);
  the hover task stays in SETTLE for the whole hover, hence the time limit. Same 6 s limit for the 0.2 s z-command
  smoothing in SETTLE (`settle_az_smoothing_window_s`); TAKEOFF always smoothed.
- Lift-off base (2026-12-01): F1 bridge `LineVoltage` (bridge_core.py): hover line uses reading +0.05 V while disarmed and
  max(reading, arm reading +0.05) tracked with τ 0.5 s for 6 s after arming (hardware `telemetry.liftoff_v_jump_per_cell`,
  `post_arm_fast_s`, `post_arm_tau_s`; failsafes use raw V). F2 `takeoff.base_offset_rc: -20` in TAKEOFF + first 3 s of SETTLE,
  faded over 3 s, bumpless into the integrator (core.py `takeoff_base_offset`). Flown: peaks m1 0.86–0.95, m3 0.71, m0 0.73.
  **Re-lift push** (2026-12-01, all drones, controller `relift_rc`, params `takeoff.relift_push_rc: 40`): a drone that has
  been above 0.40 m and drops below 0.30 m (any phase but LAND) gets +40 counts on top of the +75 cap until above 0.45 m,
  faded 1.5 s, max 8 s per sink. Status `/swarm/control_status` → `relift_rc`.
  **Take-off fixes a/b/c (19:30, tag lift3_193002, untested in flight):** (a) after a HOLD in TAKEOFF/SETTLE each ramp resumes
  at max(own height, ramp height when the hold began) — was: restart from the current height (executive node
  `resume_ramp_start`; not-yet-armed drones keep their stagger; sim `mission/executive.py` unchanged). (b) re-lift push also
  in TAKEOFF/SETTLE for a drone < 0.30 m whose target is ≥ 0.20 m above it for 2 s (once until it flew > 0.40 m).
  (c) `takeoff.floor_row_free_below_m: 0.30`: no controller floor row below 0.30 m in TAKEOFF/SETTLE/HOLD (a hopping drone
  made it demand > +1.0 m/s² → tier-2 emergency → HOLD of all drones); cruise floor 0.42 unchanged.
  First flight 193336 (m2/m3/m0, 3.9 V): take-off 15 s with NO holds; all three reached the 0.75 m circle.
  Per-drone lift-off boost (bridge `LiftoffBoost`, hardware `drones.Dn.liftoff_boost_counts/_s/_fade_s`, default 0): +counts from
  the first throttle > 1300 after arming, held 3 s, faded 3 s. **All 0 since 2026-12-01 14h** (was 40 on markers 2/0; its fade
  caused sinks 6–8 s after lift-off).
- Planner `formation.recovery_hold_height: true`: in RECOVERY braked drones steer back to the planned height and the
  re-plan hold is at hover z (was: a sag became the new height). PLANNER_RECOVERY events log `trigger`
  (tracking error vs 0.24 m pause; yielding pairs with distance/closing).
- z gains 2026-12-01 14h: pos_kp z **0.80** (was 0.65), vel_kp z **1.2** (was 1.0), vel_ki z **0.50** (was 0.75); max_accel_z up 1.0 /
  down 1.6. **Sink catch** `pid.sink_catch_kv: 0.8` (core.py): > 3 cm below target and falling > 0.05 m/s (not LAND) →
  +0.8 × (fall speed − 0.05) m/s². 0.25 m low at −0.3 m/s: +60 counts (was +35). Not flown yet. (vel_kp z 1.9 swung in WAVE 2026-11.)
- Failsafe: `batt_land_v 3.50`, `batt_warn_v 3.60` (too low — see open issues).
- Camera: D455 at 2.80 m, ~90° HFOV, mount (0.24, −0.05). Visible y at 1.0 m ≈ −1.06…+0.96, at 1.3 m ≈ −0.89…+0.79,
  at 2.0 m ≈ −0.50…+0.40 (half-width ≈ 0.56 × (2.80 − z), centre y −0.05); at 0.70 m ≈ −1.23…+1.13, x wider than the fence.
  For the 0.70 m hover: **start drones within x ±1.2 (preflight limit), y ±0.8** (≥ 0.15 m inside the view even at a 1.0 m
  overshoot), near their formation slots. (The old x ±1.0 / y ±0.6 was for the 1.0–1.3 m hovers.)

- Link send schedule (2026-12-01, **OFF by default**): `link.schedule: free` (each drone's link thread on its own 50 Hz
  timer, as before) or `williams` (rounds split into n slots, order rotated by a balanced Latin square;
  `hardware/link_schedule.py`). Try it with launch arg `link_schedule:=williams`; a late send is never held back, gap
  per drone < 2 rc periods. Bridge status `/swarm/plant_status` → `link_schedule`, `links.Dn.slot_late/send_gap_p50_ms/
  send_gap_max_ms`. Not flown yet.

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
0. **LAPTOP-NJC9LBKJ camera too slow to fly** (dry_20261201_174118): tracker processed_fps median 6 (0-20), position reaches ROS ~4 Hz, ~half of frames 'lost' (marker 3 hand-held), DEPTH_UNSYNC drops. Suspect usbipd (not proven); try --headless / --fps 30 / tracker on Windows.
1. **Touchdown not detected** after landing: drones sit armed at ~hover throttle, hopping (speed noise > 0.05 m/s test;
   baro unreliable). Workaround: `./operator.sh land` again or `./kill.sh`. Fix proposed, not applied.
2. **Low batteries cause falls**: at 3.70–3.83 V (reported) a hovering drone suddenly sinks, controller hits the +75 cap, floor
   GEOFENCE → SWARM_LAND (2026-12-01: 031626, 032032, 032130). Charge to ≥4.1 V. Proposed (not applied): preflight min V ~3.85,
   `failsafe.min_flying: 1`, `batt_land_v` ~3.75, `max_accel_z` 1.4.
3. **Marker 3**: flew one pack all day 2026-12-01 without recharge (4.10 V 02:45 → 3.79 V 04:58). Below ~3.9 V its pack sags
   steeply (needs ~410 counts/V vs line 240): 1720 at 3.90 V, > hover+75 cap at 3.80 V → stuck hopping at 0–0.3 m. Fine at 4.10 V
   (z 0.98 ± 6 cm). Charge it; no preflight battery minimum exists. Wobble/lean still higher than D1.
4. **Wi-Fi RC link drops** right after arming on low packs (`RC_LINK_LOSS_PERSISTS` → swarm land).
   171918/171958 (m2+m1 circle, 3.77–3.78 V): BOTH drones lost acks at the same instant 4–9 s after lift-off (RTT frozen
   ~1.5 s) → shared cause likely (router/2.4 GHz ch 11/laptop Wi-Fi) or brown-out on both low packs.
   192212 (m2/m3/m0, FULL packs 4.0 V): all THREE links glitched at once, RTT 20 → 190–234 ms → LINK_LATENCY_HIGH →
   TOO_MANY_RESUMES → land → not brown-out; shared Wi-Fi/router/laptop cause most likely.
5. Take-off leaps (ground effect + lift-off push + late, soft brake): marker 1 0.87–1.19 m then dip 0.29–0.41 m
   (064139…071306); after climb 0.20/0.12 + mild ground effect + slow SETTLE windup: smoother climb, still 1.05–1.50 m
   (0722–0732). Cause: lift-off base 10–50 counts too high (post-arm battery jump +0.02…0.12 V, pack spread ±15,
   ground effect). F1+F2 applied 07:38: UNTESTED in flight.
   Overspeed brake was tried earlier and reverted on request.
6. Planner camera-bounds check ignores the camera mount offset (0.24, −0.05) (5 cm conservative for the y-line). Not fixed.
8. **Downstream wobble (position, not drone/PID)**: in every multi-drone flight today (13) the drone on the +y side of another
   drone wobbles (tilt sd 1.5–2.8°, stick sd 20–38, ±3–5 cm at a 2.3–3 s period); the most −y drone and every solo flight
   (even at y +0.76) are calm (0.3–0.7°). Follows the position after swapping m2/m0 (091817/091955). Camera quality, link,
   timing, heading identical. Likely air moving −y → +y carrying the upstream drone's wake. The fixed LINE (along y) is the
   worst layout. Proposed (not applied): find the air source; line along x; more spacing; per-drone gains NOT needed.
   09:31–09:42 (m1/m3): solo calm on both sides (m3 0.28–0.31°); pair m1 +y wobbled (1.69°), m3 −y calm (0.45°); all four
   drones now seen wobbling only on the +y side of another drone. Room closed, no fans (user).
   10:10/10:12 m1+m3 both layouts: +y drone wobbles (1.65° / 1.94°, m1 dipped to 0.19 m), −y drone calm (0.41–0.77°):
   CONFIRMED for all four drones. Pair along x (102745/102919, m1+m0, 1.2–1.3 m apart): both moderately disturbed
   (tilt 0.8–1.35°, stick 14–21) — between upstream (0.4–0.8°, 7–14) and downstream (1.5–2.0°, 22–30); solo 0.26–0.39°.
   Take-off order is NOT the cause (37 drone-flights: reached height first 1.10° mean, later 1.20°; most +y 1.61° vs
   0.77°). In x pairs the +x drone was the worse one 3/3 (1.35/1.16/1.41° vs 0.78/1.12/0.41°) → air may move diagonally.
   3-drone study (~/swarm_hw_logs/analysis_3drone_20261201.md): tilt sd solo 0.18–0.83°, pair 0.36–1.48°, trio 0.84–2.76°;
   ρ(tilt, nearest distance) −0.47; at 1.2–1.6 m pairs 0.40° vs trios 1.30° (third drone adds airflow); in trios ALL drones wobble.
   Vision, tracker fps, compute, clock, link unchanged with 3 drones. Test: trio on a ≥ 1.8 m triangle vs ~1.2 m.
9. **Group take-off sinks** (124158, 122259, 123253): (a) the bridge boost (m2, m0) is invisible to the controller → when it
   fades (6–8 s after lift-off) the drone sinks, solo too (123113 m2 0.90 → 0.40); (b) with more drones TAKEOFF lasts 5–20 s
   (all within ±0.10 together), −20 offset + ground effect stay on → a sunk drone is stuck at 0.06–0.16 m; (c) low packs
   (≤ 3.92 V) + wake → floor. Re-lift push + looser time limits applied (untested); boost into the controller and an
   'each drone reached once' TAKEOFF end proposed, not applied.
   125406 (first flight with them, packs 3.80/3.95/3.95 V): m1 at 3.80 V never got above 0.32 m for 22 s (+20…+32 over line,
   at the take-off ceiling) → push never armed (needs > 0.40 m first) → broke free, overshot at y +0.9–1.0 out of the camera
   view → PERCEPTION_LOST → swarm land. m3 held 0.70 ± 0.03 at 3.9 V; m0 sank to 0.34 after its boost faded, then 1.2 m.
   130913 circle m2/m3/m0 at 4.1–4.2 V: never left SETTLE (gate: ALL within 0.13 m of home at 0.70 m and < 0.14 m/s for 0.5 s)
   → SETTLE_TIMEOUT. m3 inside 99 % of the time; m2 29 % (boost-fade dip 0.34 → re-lift push → 0.97), m0 18 % (bobbing
   0.34–1.10 m at +10…+40 over line). No other failsafe, safety never modified a command, no fence/separation (pairs ≥ 1.17 m).
   WHY (all flights since 07:00): in STEADY hover every drone needs only −28…+19 counts vs its line at 3.75–4.25 V, so lines
   and the +75 cap are fine at steady state. Sinks are dynamic: a trigger (boost fade −40, post-overshoot throttle cut, wake,
   weak pack) + soft z loop (0.25 m low at −0.3 m/s → only ~+35 counts) → catches late; integrator then overshoots.
   APPLIED 14h: boost off + m2/m0 line refit, firmer z gains, sink catch. Charge packs ≥ 4.1 V (user). First flights: solo m3
   141115 z 0.71 ± 0.026, solo m2 141320 (no boost) lifted at once, peak 0.74, z 0.70 ± 0.015 (best of the day), no oscillation;
   pair m2(+y)/m3 141545: no sinks, m2 wobbled on +y (1.91°); camera lost m2 0.8 s (tracker up 31 min) → SWARM_LAND.
10. **2-drone circle too tight** (132555, m1+m3): radius = spacing/(2 sin(π/n)) + 0.03 = 0.405 m → slots only 0.81 m apart;
   planner hard separation ≈ 0.50 + sigma + closing×reaction ≈ 0.55–0.61 m, emergency 0.646. Closing at 0.3 m/s → RECOVERY ×2;
   both drifted ~0.08 m inside the radius → 0.59–0.65 m → ACTUAL_SEPARATION_EMERGENCY → RESUME_FAILED → land. Never waved.
   FIX applied: min circle radius 0.55 m → 142445 m2+m3 circle WAVED 32 s (first success; m2 then fell 0.70 → 0.05 at 3.82 V
   despite +86 counts → land). 133623: planned 0.55 OK, but m1 (3.83 V) sank 0.76 → 0.09 m in 3 s at +34…+65
   over line + re-lift push 40 → `D1 outside operating area` → land; m3 (3.85 V) then also settled to the floor. Circle not tested.
11. **xy drift** (14h flights): mostly at LIFT-OFF (0.08–0.16 m in the first 4 s, m2 worst) while trims are off (m2 pitch
   ~−22 beyond trim → trim −7 applied 14:4x, m3 roll ~−40 beyond trim) and the xy integrator (vel_ki 0.3) still learning; after 10 s solo
   95 % within 3–7 cm, no mean offset; pairs: +y drone 12 cm + 2–4 cm shake (airflow). Proposed: trims, level floor. Not applied.
12. **Marker 2 slow lift-off on full packs** (165329, 4.15 V → 4.23 V after arming): stuck at 0.11–0.28 m for ~10 s; the
   line at 4.2 V is only ~+8 over the need (1610 + 256 equals the old line there) − ground effect − F2 offset; re-lift push
   never arms (needs > 0.40 m first) → 3-drone TAKEOFF lasted 27 s. 151741 (3.70 V) never lifted → IDENTITY_MISMATCH.
   Same for **marker 3 on full packs** (19:2x, 4.0–4.1 V): 192120 stuck at 0.00–0.17 m for 13 s → IDENTITY_MISMATCH → land;
   192212 stuck at 0.05–0.23 m for 17 s, then overshot to 1.14 m. Throttle sat −10…−89 below its line while on the floor;
   take-off was paused 1–3× per run by short tier-2 separation holds (drones ≥ 1.0 m apart, cause not found) — likely the
   paused climb ref + −20 offset + ground effect (−30) keep it down; the re-lift push can't arm below 0.40 m.
   CAUSE of the holds found: controller floor row (single-drone tier-2, z 0.02/−0.07 m at −0.79/−0.48 m/s needed +1.72/+1.18
   m/s² > cap 1.0). Fixes a/b/c applied 19:30 (see Take-off), untested.
13. **3-drone LINE blocked by its own separation rule** (165954, m2/m1/m0): drones reached their slots 0.73–0.75 m apart, but
   planner hard = 0.50 + 3·√(σa²+σb²) + closing·reaction rose to 0.816 m because m1/m0 position sigma was 0.05–0.084 (estimator
   PREDICTED, camera age 0.13–0.15 s; tracker ~55 min old) vs m2 ≤ 0.036 → hold/resume ×3 → RESUME_FAILED → land. Line spacing
   0.75 leaves no margin once σ ≥ ~0.06. Proposed (not applied): restart the tracker before line runs; line spacing ~0.90.
   170335 CIRCLE m2/m1/m0 failed the same way: started in a LINE along y 0.70–0.74 apart (fine for LINE, bad for CIRCLE);
   middle drone m1 boxed in, drifting ±0.10 m (σ 0.03–0.06) → hard 0.62–0.72 m crossed 5× → RESUME_FAILED. For circles start
   drones ON the circle (3 drones: (0,+0.50), (−0.48,−0.33), (+0.48,−0.33)), never one in the centre.
14. **Wave never starts after the formation is reached** (193336 circle r 0.75): planner ACQUIRE → WAVE gate (planner/models.py
   defaults, not in the yaml) needs ALL drones within `settle_tol_m` 0.09 m (3D) of their slot AND < `settle_speed_m_s` 0.10 m/s
   for `settle_dwell_s` 0.5 s at once. Real hover: m2 (+y slot) median error 0.089 m / speed 0.13 m/s, m0 0.093 / 0.14 → all
   three inside together only 4 % of the time, longest 0.4 s → 23 s in ACQUIRE, no wave. Proposed (not applied): looser gate
   for hardware, e.g. 0.15 m / 0.20 m/s, or start anyway after N s within 0.15 m.
7. 0.45 m spacing would need planner separation changes (formula floor, sigma factor); user chose to keep separation
   (2026-12-01). Offline sim `mission/executive.py` now takes `image_size` and `floor_tags` for the real D455 setup.
