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
  (New machine: `colcon build --symlink-install --base-paths src` once.)
- **Portable paths (2026-12-03):** no user-specific absolute paths in code/configs. `calibration_file: d455_rgb_1280x720.yaml`
  is relative (config.py resolves it next to the hardware yaml). Keep it that way: never commit `/home/<user>/...` paths.
- **New PC:** copy this repo + the tracker by USB (never online), then `bash setup_new_pc.sh` (Ubuntu 24.04: apt ROS Jazzy +
  RealSense 2.59 from librealsense.realsenseai.com (intel.com host is gone), udev, tracker venv + build, colcon build, checks paths; `--no-apt`, `--tests`).
- Camera tracker is a SEPARATE repo, kept INSIDE this one at `<repo>/d455f_aruco/d455f_aruco_ros2` (git-ignored; only
  `d455f_aruco/COLCON_IGNORE` is committed so the main colcon build skips it). `run_d455_tracker.sh`/`setup_new_pc.sh` look there
  first, then the old `~/d455f_aruco/d455f_aruco_ros2`; `D455_TRACKER_DIR` / `TRACKER_DIR` override. After moving it: rebuild its
  venv + install (`bash setup_new_pc.sh --no-apt`), they hold absolute paths. `./run_d455_tracker.sh` starts it (no `install_jazzy` here → falls back to `run_tracker.sh` → runs the COPY in
  `ros2/install/.../lib/d455f_aruco_tracker/d455f_aruco_swarm.py`: edit it AND the top-level file). **FPS (2026-12-03, tag viewhz):** the camera gives only ~27–28.5 FPS through WSL
  (frames lost on USB, even colour-only); the window was redrawn every loop on the thread that publishes to ROS → 10–17 FPS
  → now `--view-hz 10` (default; 0 = old) → 25 FPS with the window (= headless; live 020403: median 25, tracker skips
  only 2.7 % of received frames, the rest is lost on the usbipd USB link, camera at 5000M). OpenCV threads stay 4 (8 was undone; processing
  is idle ~65 %). GPU no help (ArUco CPU-only, pip OpenCV no CUDA). It stops publishing to ROS after ~23–30 min (file log keeps running) → restart it before each mission if > 20 min old.
- **Camera hang (2026-12-03):** if `run_d455_tracker.sh` freezes at 'tape calibration step 1' and Ctrl+C does nothing, the usbipd link dropped
  (Windows `usbipd list` says Shared, WSL still lists the camera, python in state D). Fix: `wsl -u root` → write the vhci port with sta 6 to
  `/sys/devices/platform/vhci_hcd.0/detach` (process exits), then `usbipd attach --wsl --busid 6-1`. Wired camera link, not code.
  'WORLD INVALID' in the tracker's 2 s status line = no camera frame for > 0.25 s at that instant (USB gap), NOT a lost floor.
  Link drops seen in dmesg (`vhci_hcd: connection closed`, urb -104) with a WSL network error → Windows USB selective suspend
  turned OFF 2026-12-03 (powercfg AC+DC, was ON). Keep `usbipd attach --wsl --busid 6-1 --auto-attach` open in a Windows terminal.
  **Tape cal never set the origin since the tracker moved into the repo** (waited in <repo>/logs, tracker logs in its own logs/);
  fixed 2026-12-03 tag tapelogdir (TRACKER_LOG_DIR in run_d455_tracker.sh) → expect `=== TAPE ORIGIN SET ===` again.
  **Silent stall (144436):** ~50 s after start 0 FPS forever, health still 'LIVE', NO 'capture interrupted' in the log; dmesg burst of 143
  urb -104 at that moment. Capture loop only forwards framesets with BOTH depth and colour and has no no-frame watchdog → if one
  stream dies the tracker never reconnects. Link load 1280x720 RGB + 1280x720 depth @30 ≈ 110 MB/s over usbip. Proposed (not applied):
  watchdog (no complete frameset 2 s → reconnect) + depth 848x480 in the long-range profile. Workaround: restart the tracker.
- Laptop LAPTOP-NJC9LBKJ (WSL): tracker installed 2026-12-01 from `d455_pipeline.zip`; Windows needs `usbipd attach --wsl --busid <id of 8086:0b5c>` after every replug/reboot; scripts need `chmod +x`.
- Tracker dual-copy & D435 floor cal (tag `anyheight_220046`): patch both `<tracker>/...` and `ros2/install_jazzy/.../swarm_world.py` (or rebuild); works with D435; `--floor-height-hint` (launcher passes `2.94`) retries 0.3–6 m if no plane is found at the hint.
- **Dashboard branch (2026-12-03):** `v2_dashboard` = main b32e119 + dashboard, checked out in worktree `~/pluto-dash` (merge
  staged, NOT committed). Use WSL git (Windows git has autocrlf=true). Editing a .sh from Windows (\wsl.localhost) drops its +x → `chmod +x` after. `ros2 run swarm_v4 dashboard_node --ros-args -p mode:=hardware` → :8085.
  Self-contained since 2026-12-03 20h: its tracker copy has its own `.venv` + `ros2/install` (built with the tracker's `bash setup.sh jazzy
  --skip-system`; code + installed script identical to the main copy) → plain `./run_d455_tracker.sh` from `~/pluto-dash`.
  The merge staged `d455f_aruco/d455f_aruco_ros2/*` as added: unstage before any commit.
- Git: origin = PRIVATE GitHub repo `pluto-swarm-sim-main`, branch `main`, `core.filemode false`. Git-ignored:
  `logs/` (tracker logs ~1 GB), `log/`, `.venv/`, `*.bak_*`, `d455f_aruco/*` (tracker), `Drone_Battery_Modelling/` (regenerate with
  `tools/export_battery_dataset.py`). NOT in the repo: flight logs `~/swarm_hw_logs/` and the tracker — a new
  machine has neither unless copied. Commit/push only when the user asks.
- Tests: `ROS_DOMAIN_ID=77 python3 -m pytest -q -p no:cacheprovider tests/hardware tests/mission tests/controller tests/supervisor tests/planner`
  All pass (the old `test_page_config_time_and_status` failure was a stale test, fixed 2026-12-02: `/config` has `device_label`).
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
./battery.sh              # battery of all drones, parallel, ~0.2 s (only when no mission runs; --scan = old subnet scan)
ros2 run swarm_v4 dashboard_node --ros-args -p mode:=hardware   # T4 live 3-D web dashboard, http://<host>:8085/
ros2 run swarm_v4 dashboard_node --ros-args -p mode:=hardware -p control:=true   # T4 + LAUNCH/LAND/KILL, http://localhost:8085/
```
- **Pitfall:** if only the first line of the launch command runs (lost `\` continuation), the defaults are used:
  `task:=circle`, wave 10 s, `config/hardware.yaml`, and `drone_params_hardware.yaml` (0.85 m hover, OLD soft z gains,
  no take-off fixes) → leap to ~1.1 m and dip to ~0.4 m (live_20261201_122623). Give users one-line commands.
- **Downwash tests (2026-12-01):** `params_file:=$PWD/src/swarm_v4/config/drone_params_linex_1m.yaml` = same as d1_1m but
  hover 1.00 m and LINE along world x (centre (0, −0.05), spacing 0.75; edit `spacing_m` there), **arena x 4.0 m → fence x ±2.0,
  preflight start area x ±1.70** (y unchanged ±1.5 / ±1.20). Camera sees x only ≈ −1.56…+2.04 at 1.0 m. Separation unchanged.
  **Wave (linex + circle files, 2026-12-03 04:0x tag wave20): amplitude 0.20 m (planned 0.80–1.20), period 6 s, `wave.z_lead_s: 0`**
  (8 s + lead 0.25 (tag wavelead) gave no gain; the lead code stays, `PlannerConfig.wave_z_lead_s`, default 0). Camera check passes
  (line; circle r 0.85 has ~8 cm margin at 1.20 m). `wave_seconds:=18` = 3 cycles. **Flown 041437 (line, measured vs the recorded
  reference): m2 96 %, m3 88 %, m1 86 % of 0.20 (17–19 cm real), lag −0.1…+0.2 s (no real lag); m4 59 %, error up to 26 cm.**
  For a CIRCLE use `drone_params_circle_1m.yaml` (loosened wave start gate); the linex file sat 26 s in ACQUIRE (042132).
  **052000 = best LINE + WAVE so far** (packs 3.95–4.0 V, no faults): follow 65–79 %, wave 74–97 %, z RMS 3–5 cm, 96–100 % of the time
  within 10 cm (3D), lag ≈ 0. **051649 first full 4-drone CIRCLE + WAVE** (full packs, no faults): wave only 40–73 %, z RMS 9–11 cm,
  drones 0.10–0.34 s (2–8 cm) behind on the rotation, m1 6.5 cm inside the radius → circle tracking is the weaker task.
- **Circle test bench (2026-12-02):** `params_file:=$PWD/src/swarm_v4/config/drone_params_circle_1m.yaml task:=circle` = copy of the linex
  file (same failsafes, fence x ±2.0 / y ±1.5, hover 1.00, wave 0.15) with radius **0.85 m** (06:3x, was 0.75) at centre (0, 0);
  start drones ON the circle at (±0.85, 0), (0, ±0.85). **Start placement matters (06:3x, 7 circle runs):** the planner turns the circle to fit the
  starts, so any orientation is fine, but the drone starting farthest from its slot (wrong radius, e.g. 1.04 or 1.25 m, or uneven 90° spacing) was
  the worst wave drone in 5 of 6 runs; corr(start→slot distance, wave z/xy error) 0.49/0.57. Aim ≤ 0.10 m: radius 0.85, 90° apart. Wave error by
  circle side: +y worst (|z| 7.8 cm), −y best (5.4) = the known −y→+y airflow (issue 8). Marker only ~0.08 m inside the camera y edge at the wave top.
  **Wave start gate loosened here only** (06:4x, tag gate): `formation.settle_tol_m 0.15`, `settle_speed_m_s 0.20` (new params keys;
  default 0.09 / 0.10, dwell 0.5 s). 063443 never started the circle with the default (all 4 inside together 0 %; 0.15/0.20 → 45 %).
- Dashboard (`nodes/dashboard_node.py`, page + vendored three r147 in `src/swarm_v4/dashboard/`): `mode:=hardware`
  (default) is read-only, publishes nothing, POST /api/sim/* → 403. `mode:=sim` (judge sandbox) launches/kills one
  headless `v4_mission.launch.py` in its own process group; refuses ROS_DOMAIN_ID=42 and refuses to start while
  pluto_bridge/hardware_mission runs. Hardware params default `drone_params_d1_1m.yaml` (`-p params_file:=` to match the
  flight, e.g. `drone_params_linex_1m.yaml` / `drone_params_circle_1m.yaml`); `-p overlay_url:=http://localhost:8080/overlay.jpg` shows the browser-webcam overlay. Tests: `tests/viz/test_dashboard.py`.
  Sim task: circle | line only ('both' removed 2026-12-02). Cards hide the nominal CLOSED_LOOP pill; show CAM ms (camera-fix
  age, VISION STALE > 200 / LOST > 500 ms). Top bar: TASK chip, 'In formation k/N' (error ≤ 8 cm).
  Sim circle radius (`formation.circle_radius_m`, `v4_mission.launch.py circle_radius:=`, dashboard SIM drawer AUTO | CUSTOM,
  2026-12-02): simulation-only (`use_sim_time:=false` & hardware drawer/launch untouched); `params.check_circle_radius` validates
  N>=2 chord clearance, inset arena, sim camera FOV at wave top, and `nominal_wave_peaks` speed/accel limits before launch.
- Dashboard control (2026-12-02, `-p control:=true`, hardware only, binds 127.0.0.1): LAUNCH 1–4 drones = D1..Dn of the
  chosen hardware*.yaml (all files list 4; order decides), circle|line|**hover** (wave slider = hover time), **PARAMS FILE per launch**
  (2026-12-03 tag dashparams: AUTO = circle→circle_1m, line→linex_1m, hover→d1_1m, or pick any drone_params_*.yaml; `-p params_file`
  now only sets the page's arena/camera view), LIVE/DRY; **CHECK BATTERY** (tag dashbatt, POST /api/hw/battery: every drone of the chosen
  config via tools/battery_check.py, OK ≥ 3.75 / LOW / CHARGE; refused while a mission runs — in flight the cards show live V); needs confirm tick, tracker running, no
  mission running, domain 42 (dry run: any). Mission survives dashboard exit (log `~/swarm_hw_logs/dashboard_launch_*.log`).
  LAND ALL / KILL (= operator.sh land / kill.sh) fixed bottom right; STOP PROCESS refused while armed. RGB-D/RGB = display
  only. CAMERA FEED (key C) shows `/tmp/d455_preview.jpg`, written by the tracker (patched, env D455_PREVIEW_JPEG, set by
  run_d455_tracker.sh; DASH_PREVIEW=0 off; not in --headless). KILL shows emergency_disarm's verdict in the panel.
  E2E-tested with fakes (41/41, 2026-12-02); NOT flown yet; ./kill.sh stays the primary kill.
- `drones:=` must be consecutive from D1 → to fly a subset, use a config that puts those drones in D1..Dn:
  **Files named `m0` now fly marker 4** (tag 0 replaced by 4 on the same drone, 2026-12-02; names kept).
  solo: `hardware_m0_alone` (marker 4), `hardware_d2_alone` (marker 1), `hardware_d3_alone` (marker 3);
  pairs: `hardware_m2_m3` (D1=m2, D2=m3), `hardware_m2_m0` (D1=m2, D2=m0), `hardware_m1_m0` (D1=m1, D2=m0), `hardware_m1_m3`, `hardware_m0_m3` (D1=m0, D2=m3); trios `hardware_3drone_m0` (m2,m1,m0), `hardware_m1_m0_m3` (D1=m1, D2=m0, D3=m3); all four `hardware.yaml`.
- Preflight: drones ≥ 0.55 m apart on the floor (refuses < 0.50), inside the start area; ACC calibration runs at
  every launch — don't touch drones until `ACC_CAL DONE`; `ACC_CALIBRATION_FAILED ... armed` = drone was still armed.
  (Was paused 04:55–05:54 on 2026-12-01 in the m2_m3 / m2_m3_m0 / m2_m0 files; re-enabled — now ON in every file.)

## Drones (identify by MARKER / MAC — IPs and slot names change; `./update_ips.sh` rewrites IPs by MAC)
Network since 2026-12-02: Wi-Fi 10.10.60.0/24 (laptop wlo1 10.10.60.14, router .1); drones .5–.8 (was 192.168.0.10x).
`hover throttle = hover_throttle + hover_counts_per_volt × (4.13 − V)`; V = smoothed per-cell reading; 4.13 is just
the pivot. Lines should sit ~+20…+25 above the steady-hover need (marker 3 holds −19…−33): that margin gives
a clean lift-off against the −20 take-off offset and ground-effect reduction; the controller removes it in hover. Controller adds −120…+75 counts around it; clamp 1100–1940 (1880 in the `*_alone` m0/d3 files).

| hardware.yaml | Marker | IP | MAC | Line | Trims r/p | Yaw off | Notes |
|---|---|---|---|---|---|---|---|
| D1 | 2 | 10.10.60.5 | 2c:f4:32:11:f7:50 | **1625 + 256** (2026-12-03 05:4x ctune, was 1617: fit need 1617 + 237 → 0 margin) / 1617 + 256 (05:1x, was 1610: fit of 12 flights 1595 + 263 → old line only ~+15 over need; 050045 hopped on a full pack) | **+4 / −3** (ctune, was 0 / −7: +9/+9 extra every flight) | 0 | best drone; tuned 14:4x like marker 3: line ~+22 above the steady-hover need at every V (need 1621 at 4.00 V, fit of 8 flights 141320..143649 weighted to 4.0 V); an exact-need line (1588) lifts slower; was 1608 + 224, pitch trim +10; offsets shifted ~13–14h; boost OFF; not flown yet |
| D2 | 1 | 10.10.60.6 | 2c:f4:32:51:af:29 | **1625 + 250** (2026-12-03 05:4x ctune, fit need 1598 + 283; half-way) / 1631 + 221 (05:3x, fit of 10 LINE flights only; was 1645 + 246, +13…+22 over need → overshoots to 1.35 m in 051431) | +5 / +12 | 180 | comp cap 230; 09:30–09:42 lost thrust (sank to the floor 093430, could not lift 094240); after the user's hardware check 10:06 fine again (−18, ±0.03 m); 14:5x margin check: line ~+15 above need at 4.0 V but only +4 at 3.9 (needs ~358/V) — proposed 1640 + 340 (not applied); **16:55 sudden drop again** at 4.00 V: 0.70 → 0.33 m in 1 s at 1697–1749 (~+40…+95 over need), link fine → check props/motors before tuning; **2026-12-03 042435: free-fall 1.0 m → floor in 0.4 s at 3.87 V, throttle at the +75 cap, link + camera fine, neighbours ≥ 1 m (dip 1.07 → 0.64 at 52 s before) = intermittent motor/prop/connector** |
| D3 | 3 | 10.10.60.7 (answers as MAC ..ae:82) | 2c:f4:32:51:af:b7 (board answers as ..ae:82! → `./update_ips.sh` can't find it) | **1649 + 290** (2026-12-03 05:4x ctune slope 240 → 290, fit need 1635 + 385; half-way) / 1649 + 240 (05:1x, was 1640: fit 1630 + 287 → +22 at 4.20 V; earlier 1618 → 1640 22:5x); **low-pack offset**: resting V < 3.85 before arming → +45 + 170/V × (3.85 − V) all flight (04:32) | **−10 / −15** (03:10; was +25/−8 → lift-off drift to its right; −12 → −15 after 030823) | 0 | weakest: wobbles (tilt sd 5× D1), varying lean; suspect props/motors; most falls |
| D4 | **4** (was 0, tag replaced 2026-12-02) | 10.10.60.8 | 2c:f4:32:51:a9:69 | **1632 + 220** (06:5x: fit +20 margin; 065326 hopped at 1612 → IDENTITY_MISMATCH) / 1612 + 220 (05:5x after ONE motor replaced: base fit of 2 new-motor solo hovers 054331/054451, sd 7; old 1650 ran +33…+43 over need → bobbing, ALTITUDE_DEFICIT 053222; 054146 hand-pushed, never fit it) | **+3 / 0** (ctune, was +10: −12…−15 extra roll every flight) | −90 | **2026-12-03 diag (24 runs): sudden THRUST LOSS + tilt 11–19° while throttle +80…+90 over line, link fine → fall (041732 3.79 V, 052522 3.88 V; same as 031252/170915) + link silent 1.3 s at motor spin-up (060303) = power/motor/connector fault; link glitch rate, cap use and steady hover NOT worse than others** → check motors (esp. the replaced one), props, battery lead/connector before tuning; **14:5x like marker 3**: ~+22 above the steady-hover need at 4.0 V (need ~1637; old 1605 + 267 was +3, −9 at 4.1); slope from 3 flights only; boost OFF since 14h (was 40); 15° flip + fall at 1 m (031252) and AGAIN 170915 (−16° in 0.4 s, 0.6 m → floor, sticks opposing, 3.85 V; tilt sd 4.6° in ACQUIRE vs m2 1.3°): check props/motors; 193336 (3.92 V): line +42…+46 over need (fit 1594 + 177, 6 flights) → leapt to 1.06 m in 1.7 s, hung 0.9–1.0 m for 10 s, bobs most (sd 7.8 cm); proposed ~1616 + 177 (not applied) |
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
- Separation: planner `min_separation_m` **0.40** (2026-12-02 04:2x on request, was 0.50; clearance 0.52, was 0.62; d1_1m + linex files); controller repulsion starts
  ~0.45 m, stronger ~0.40 m (`controller_comfort/hard_base_m 0.36`); supervisor breach HOLD < 0.35 m xy (`params.layer_separations`).
- Take-off: climb 0.20 m/s, accel 0.12 (2026-12-01; ramp to 0.70 m ≈ 5.2 s; 0.25/0.20 leapt to 1.19 m), `stagger_s: 2.00` (22:5x, was 1.00); `command_smoothing_s: 0.20`. Identity check (hardware node
  `v4_executive_node.py` → `IdentityMonitor` args): judged at 15 cm lift (rise/spurious 0.15 m held 0.3 s, ground = median
  of 10 samples), tolerance 0.4 × stagger = 0.80 s (cap 0.80 in the executive node, was 0.40), no-rise 15 s (was 4 → 10 → 15, 2026-12-01); TAKEOFF_TIMEOUT = ramp + n×stagger + 12 + 6×n s (3 drones ≈ 38 s; was +12,
  +8 before); SETTLE_TIMEOUT needs > 25 s since take-off AND > 15 + 3×n s since ALTITUDE_REACHED (was 25 s only). TAKEOFF
  ends only when ALL drones are within **±0.15 m** (was ±0.10 until 2026-12-02 23:56, tag altband) of hover height at the same instant (slow with 3 drones). Was 5/7 cm instant, 0.25 s → false `IDENTITY_MISMATCH`. (z-command low-pass in TAKEOFF/SETTLE only).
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
  **Low-pack offset** (2026-12-02, bridge `LowPackOffset`, hardware `drones.Dn.low_pack_below_v/_counts/_counts_per_volt`, default off;
  ON for marker 3 only: 3.85 / 45 / 170): resting per-cell reading just before arming below the threshold → constant extra throttle for
  the whole flight (latched at arming, no fade, reset on disarm); telemetry `low_pack_counts`, included in `hover_throttle_eff`. Untested in flight.
  **Full-pack offset** (bridge, `full_pack_counts`): **default 0 since 2026-12-02 23:3x (tag liftfix)** — it gave +20 all flight only
  to packs ≥ 4.10 V, so 3.95–4.06 V packs lifted with −20 less (m3/m4 stuck at 0.1–0.3 m, 231252/232151) and full packs leapt.
  **Floor assist** (tag liftfix, controller `floor_assist_rc`, params `takeoff.floor_assist_rc: 20` in d1_1m/linex/circle): +20 per drone
  while it has never been above 0.20 m (TAKEOFF/SETTLE/HOLD), ramped out over 0.5 s once above (latched; LAND re-arms) and NOT
  moved into the integrator → every pack 3.8–4.15 V gets the old full-pack lift-off, the climb keeps base_offset −20 (overshoot guard:
  23:09 full packs leapt to 1.18–1.25 m at 0.4–0.5 m/s with +20 all the way). Status `/swarm/control_status` → `floor_assist_rc`. Untested in flight.
  **Identity check** (tag liftfix): hardware executive uses `IdentityMonitor(late_alone_ok=True)`: a lone LATE riser (no early riser,
  no rise before its command) is logged as `SLOW_LIFTOFF`, not IDENTITY_MISMATCH; swaps (one early + one late), spurious rises and
  no-rise 15 s still land. Simulator unchanged. Replay: 232151 old = MISMATCH D3 at 9.4 s, new = no mismatch; 230940 unchanged.
- **Planner pause** `formation.tracking_pause_m: 0.30` (2026-12-02 05:3x, d1_1m/linex/circle files; params.py key new; simulator default
  0.24): ACQUIRE → RECOVERY when any drone is > 0.30 m from its reference (051431 paused 7× at 0.241–0.248). Abort 0.52 unchanged.
- Planner `formation.recovery_hold_height: true`: in RECOVERY braked drones steer back to the planned height and the
  re-plan hold is at hover z (was: a sag became the new height). PLANNER_RECOVERY events log `trigger`
  (tracking error vs 0.24 m pause; yielding pairs with distance/closing).
- z gains 2026-12-01 14h: pos_kp z **0.80** (was 0.65), vel_kp z **1.2** (was 1.0), vel_ki z **0.50** (was 0.75); max_accel_z up 1.0 /
  down 1.6. **Sink catch** `pid.sink_catch_kv: 0.8` (core.py): > 3 cm below target and falling > 0.05 m/s (not LAND) →
  +0.8 × (fall speed − 0.05) m/s². 0.25 m low at −0.3 m/s: +60 counts (was +35). Not flown yet. (vel_kp z 1.9 swung in WAVE 2026-11.)
- Failsafe: `batt_land_v 3.50`, `batt_warn_v 3.60` (too low — see open issues).
- Camera: D455 at **2.94 m** (moved 2026-12-02, was 2.80; calibrate_d455.py 22:33: floor fit 2.922 m, axis 5.53° from vertical,
  `mount_tilt_deg [-1.76, -5.25]` (was [9.72, 7.03]); **re-aimed 23:07 by the user: tracker floor fit 2.24° (was 5.66°), floor 2.925 m →
  configs' tilt now STALE until calibrate_d455.py is rerun**; mount x/y/yaw set 2026-12-03 by `tools/show_centres.py --write` to −0.086 / −0.067 / +1.63° so flight (0,0) = tape-square centre, +x along the tape; **since 2026-12-03 `run_d455_tracker.sh` redoes this on EVERY start** (measures the tape corners before the tracker opens the camera, then places them in the tracker's own saved floor frame and rewrites the 3 values in all hardware*.yaml if > 0.5 cm / 0.2° off); wait for `=== TAPE ORIGIN SET ===` before launching; `TAPE_CAL=0` skips, `TAPE_CAL_STRICT=1` refuses to start without the tape), ~90° HFOV. Markers
  **58 mm** (all four, was 55), ids 2, 1, 3, **4**. `run_d455_tracker.sh` passes `--ids` from hardware.yaml, size 0.058, height hint
  2.94; `CORNER_SUBPIX=1` turns on sub-pixel corners (default off: offline xy scatter worse, size bias −1.5 %).
  Tags on the floor are only 11–12 px (2 px/cell) → decode 28–98 % (00:12, floor 2.934 m); with tiny-cells 100 % (00:15). `TINY_CELLS=1` (default) passes
  `--tiny-cells` (8 px/cell, 30 % cell margins; synthetic 11/12/14 px: 56/77/43 % → 82/94/74 %, no wrong ids, +1.6 ms/frame).
  Visible y half-width ≈ 0.56 × (2.94 − z), centre y −0.05: at 1.0 m ≈ −1.14…+1.04, at 0.70 m ≈ −1.30…+1.20 (old 2.80 m values
  were 0.08 m narrower); x wider than y.
  **Resting tags stay undecoded** (tracker log 022910): on the floor tags are 10.4–12.7 px; a still drone gives the same
  image every frame, so a failing tag fails for 11–60 s and decodes after a 0.1–8 cm nudge (sub-pixel grid phase). Already
  1280×720, DICT_4X4_50, tiny-cells. Workaround: nudge until all ids show before launch. Real fix: larger tags (not applied).
- **First 4-drone LINE + WAVE completed** (live_20261202_005201, linex file, tiny-cells tracker): gaps 0.749/0.735/0.793 m,
  y spread 9 cm, z 1.01–1.03; markers decoded 94–100 % in flight, perception lost-rejects 0.3 %; two short RECOVERY pauses.
  For the 0.70 m hover: **start drones within x ±1.2 (preflight limit), y ±0.8** (≥ 0.15 m inside the view even at a 1.0 m
  overshoot), near their formation slots. (The old x ±1.0 / y ±0.6 was for the 1.0–1.3 m hovers.)
  **2nd 4-drone LINE + WAVE** 041536 (full packs 4.12–4.18 V, fresh tracker, m3 trims −10/−15): WAVE 15 s done, z 1.00–1.03 ±7–9 cm;
  decode 100 % for all four in air (tags ~18 px) and on the floor; ended with an m3 RC link loss in LAND.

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
- `/swarm/desired_trajectory` (controller reference p/v/a per drone, 5 Hz) is recorded since 2026-12-03 (tag wave20).
- Pitfalls: recorder keeps ~4–5 msgs/s per topic; detections are one marker per message, so counts per marker are a
  sampling artifact. The reference was NOT recorded before 2026-12-03 04h. The Pluto battery reading jumps UP 0.03–0.13 V within
  2–4 s of arming. Tracker raw logs: since the tracker moved into the repo
  `d455f_aruco/d455f_aruco_ros2/logs/aruco_swarm_raw_*.log` (before: repo `logs/`; rotating `.1`, `.2`).

## Open issues (update as they change)
0. **LAPTOP-NJC9LBKJ camera too slow to fly** (dry_20261201_174118): tracker processed_fps median 6 (0-20), position reaches ROS ~4 Hz, ~half of frames 'lost' (marker 3 hand-held), DEPTH_UNSYNC drops. Suspect usbipd (not proven); try --headless / --fps 30 / tracker on Windows.
1. **Touchdown not detected** after landing: drones sit armed at ~hover throttle, hopping (speed noise > 0.05 m/s test;
   baro unreliable). Workaround: `./operator.sh land` again or `./kill.sh`. Fix proposed, not applied.
2. **Low batteries cause falls**: at 3.70–3.83 V (reported) a hovering drone suddenly sinks, controller hits the +75 cap, floor
   GEOFENCE → SWARM_LAND (2026-12-01: 031626, 032032, 032130). Charge to ≥4.1 V. Proposed (not applied): preflight min V ~3.85,
   `failsafe.min_flying: 1`, `batt_land_v` ~3.75, `max_accel_z` 1.4.
   224622 (first 4-drone x-line hover 1.0 m, gaps 0.8–1.0 m, 58 s): all four z 1.00 ± 4–8 cm, xy 4–6 cm, tilt 0.9–1.4°. m2 took off
   at 3.78 V, BATTERY_LOW 3.60 at 72 s, then fell 1.0 m → floor in 0.7 s with throttle at its line (+10…+75) and the FIRMWARE
   disarmed it at ~3.58 V (reported) → SWARM_LAND. The pack collapsed; `batt_land_v 3.50` never got a chance.
   **024427 (2026-12-03, 4-drone linex, back-to-back after 023834):** m2 at 3.84 V sank 1.04 → 0.05 m in 3 s right after WAVE start
   with throttle up to 1780 (+86 over its line) → floor tier-2 HOLD → `RESUME_FAILED D1 outside operating area` → land. Same collapse.
3. **Marker 3**: flew one pack all day 2026-12-01 without recharge (4.10 V 02:45 → 3.79 V 04:58). Below ~3.9 V its pack sags
   steeply (needs ~410 counts/V vs line 240): 1720 at 3.90 V, > hover+75 cap at 3.80 V → stuck hopping at 0–0.3 m. Fine at 4.10 V
   (z 0.98 ± 6 cm). Charge it; no preflight battery minimum exists. Wobble/lean still higher than D1.
4. **Wi-Fi RC link drops** right after arming on low packs (`RC_LINK_LOSS_PERSISTS` → swarm land).
   171918/171958 (m2+m1 circle, 3.77–3.78 V): BOTH drones lost acks at the same instant 4–9 s after lift-off (RTT frozen
   ~1.5 s) → shared cause likely (router/2.4 GHz ch 11/laptop Wi-Fi) or brown-out on both low packs.
   192212 (m2/m3/m0, FULL packs 4.0 V): all THREE links glitched at once, RTT 20 → 190–234 ms → LINK_LATENCY_HIGH →
   TOO_MANY_RESUMES → land → not brown-out; shared Wi-Fi/router/laptop cause most likely.
   **Stats 2026-12-01/02** (115 runs, 73 min flown, report faults): 19 drop events (0.26/min), 53 % hit ≥ 2 drones at once; 102 runs
   clean. 12-01: drops 0.3–1.8 s (4 forced a land); 12-02: 40–100 ms (one 0.34 s), none forced a land. (Durations exclude the 0.25 s detect time.)
   **2026-12-03 single-drone drops at motor spin-up:** 060303 (circle, 3.99 V, first ctune circle) marker 4 stopped replying 1.3 s, 0.2 s after
   its lift-off throttle (no TCP reconnect, other 3 links fine) → RC_LINK_LOSS_PERSISTS → SWARM_LAND at 7.9 s; 060015 marker 1 0.6 s at lift-off
   + 0.4 s at 36 s → HOLD → RESUME_FAILED 'Initial separation violated'. → suspect that drone's power/connector/Wi-Fi module, not the router.
   **PERIODIC (found 06:2x): 32 of 34 glitch onsets (12-02 22h … 12-03 06h) sit in a 1.3 s window of ONE global 15.358 s cycle (coherence 0.90;
   = 150 Wi-Fi beacon intervals of 102.4 ms), often several drones at the same instant, phase kept across launches → laptop/router periodic
   event, not the drones. Laptop: iwlwifi, NetworkManager `wifi.powersave = 3` (ON, /etc/NetworkManager/conf.d/default-wifi-powersave-on.conf).
   **Laptop is WIRED to the router since 2026-12-03 05:07 (eno1 10.10.60.11; wlo1 on another network)** and the cycle persists (8/8 onsets after
   05:07 on it; 070003 m1 at −1.1 s) → laptop Wi-Fi power save is NOT the cause; router-side periodic event (or drone Wi-Fi sleep on beacons) remains.
   062011 circle: m3 + m4 silent together at 6.90 s (on the cycle) → m4 down 1.00 s → SWARM_LAND.
   070003 circle: ended NOT by the link but by m2 (3.85 V) sinking 1.07 → 0.41 m in 1.2 s (roll +9°, throttle up to +75 over line, no occlusion)
   → camera lost it at 0.5–0.6 m → PERCEPTION_LOST → SWARM_LAND = issue 2 low-pack collapse.
5. Take-off leaps (ground effect + lift-off push + late, soft brake): marker 1 0.87–1.19 m then dip 0.29–0.41 m
   (064139…071306); after climb 0.20/0.12 + mild ground effect + slow SETTLE windup: smoother climb, still 1.05–1.50 m
   (0722–0732). Cause: lift-off base 10–50 counts too high (post-arm battery jump +0.02…0.12 V, pack spread ±15,
   ground effect). F1+F2 applied 07:38: UNTESTED in flight.
   Overspeed brake was tried earlier and reverted on request.
6. Planner camera-bounds check ignores the camera mount offset (0.24, −0.05) (5 cm conservative for the y-line; for a circle centred
   at (0,0) it is 5 cm OPTIMISTIC on +y). Not fixed. **Measured view (122k tracker detections, 2026-12-02):** world y
   −1.09…+1.06 at 1.00 m, −1.00…+0.97 at 1.15 m, −1.25…+1.23 at 0.70 m; real view centre y ≈ −0.01 (not −0.05: camera tilt).
   Circle at 1.0 m hover + 0.15 wave: safe radius ≈ 0.80 m (0.83 at 0.10 m flight margin, 0.78 at 0.15); centre (0,0) is fine;
   1.0 m needs the wave top ≤ ~0.85 m. Planner itself accepts ≤ 0.94 m.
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
   **Marker 3 (2026-12-02 02:46–03:04, 6 flights):** shoots sideways at lift-off 0.2–0.56 m/s, always ~85° to the RIGHT of its
   own heading (whatever the heading) → body-fixed roll bias: roll trim +25 is sent while the controller then needs −55…−96 at
   lift-off and −6…−17 rc (≈ −35 beyond trim) in steady hover. APPLIED 03:06 (tag m3trim_030608): roll_trim −10, pitch −12.
   030823 (3.82→3.76 V, 37 s hover): lift-off drift ≤ 8 cm (was up to 1.6 m); hover mean xy = home ±2 mm, sd 1–4 cm, max 8.5 cm;
   controller extra median roll +0.5, pitch −3 → pitch trim −15 (03:10, tag m3pitch_031034). 031143 (−15, 3.74 V): hover xy
   mean −0.5/−0.7 cm, sd 0.9/1.3, max 5.4 cm; extra roll +1, pitch +5 → best pitch ≈ −13 (flight-to-flight noise ±4). 031247/031325
   (3.70 V) never lifted (z ≤ 0.13) and skidded 0.9–1.4 m to the drone's RIGHT while tilted left: floor skid on an empty pack, not trim.
   Why 0.1 V matters: hover need at 3.7 V ≈ 1763 (031143) but take-off sent only 1676/1702 median (line 1729 − offset − ground
   effect) → 60–90 counts short → stuck; at 3.82–3.9 V the same shortfall was still enough. Marker 3 is on the edge below ~3.75 V.
12. **Marker 2 slow lift-off on full packs** (165329, 4.15 V → 4.23 V after arming): stuck at 0.11–0.28 m for ~10 s; the
   line at 4.2 V is only ~+8 over the need (1610 + 256 equals the old line there) − ground effect − F2 offset; re-lift push
   never arms (needs > 0.40 m first) → 3-drone TAKEOFF lasted 27 s. 151741 (3.70 V) never lifted → IDENTITY_MISMATCH.
   Same for **marker 3 on full packs** (19:2x, 4.0–4.1 V): 192120 stuck at 0.00–0.17 m for 13 s → IDENTITY_MISMATCH → land;
   192212 stuck at 0.05–0.23 m for 17 s, then overshot to 1.14 m. Throttle sat −10…−89 below its line while on the floor;
   take-off was paused 1–3× per run by short tier-2 separation holds (drones ≥ 1.0 m apart, cause not found) — likely the
   paused climb ref + −20 offset + ground effect (−30) keep it down; the re-lift push can't arm below 0.40 m.
   CAUSE of the holds found: controller floor row (single-drone tier-2, z 0.02/−0.07 m at −0.79/−0.48 m/s needed +1.72/+1.18
   m/s² > cap 1.0). Fixes a/b/c applied 19:30 (see Take-off), untested.
   223703 (4 drones, x-line 1.0 m, 4.15→4.22 V): m3 hopped 0.05–0.28 m at 1569–1635 (line ≈ 1601 at 4.2 V) while the others
   rose in 0.8–0.9 s → its rise came seconds late → IDENTITY_MISMATCH ['D3'] (false: right drone, just slow) → land.
   233947 (main, 4.08–4.12 V): now **marker 0** the same way: throttle 1548–1624, hopped 0–0.2 m, > 0.15 m only after 2.41 s
   (others 0.88–1.02) → IDENTITY_MISMATCH ['D4'] even with the 0.80 s tolerance. Camera tracked it fine (age 0.06–0.11 s), links fine.
   234441 (m0 at 1650 lifted in 0.78 s): marker 3 (1640, 4.07 V) again only 0.24 m max, skidded 0.75 m (+x) at 0.1 m under marker 1,
   which overshot to 1.33–1.55 m → m1 sat 4–6 cm from the camera→m3 line of sight → m3 OCCLUDED → PERCEPTION_LOST → land.
   m3 also topped out at 0.63 m in 233947 → suspect m3 props/motors (weakest drone) before raising its line again.
   042805 (4-drone line, ALL packs 3.84–3.87 V, sep 0.40): m3 hopped 0.01–0.35 m for 6 s at 1657–1732 (line 1688–1696, need ~1735
   at 3.85 V) → IDENTITY_MISMATCH ['D3'] (false: slow riser) → LAND_REQUEST; m2/m1/m4 reached 1.0–1.1 m. Fly m3 only ≥ 4.0 V.
   050045 (first circle bench, FULL packs 4.12–4.19 V, drones still placed in a LINE): now m2 hopped 0.06–0.20 m for ~4 s (raw V
   4.19–4.28 → line 1573–1582, sent 1540–1584) then leapt to 1.13 m → IDENTITY_MISMATCH ['D1'] (false) → land; m3 also hopped
   0.04–0.19 m (line 1629, sent 1592–1600). Same full-pack lift-off weakness; low-pack offset correctly 0.
   024652 (4 drones, line, 4.07 V): camera lost marker 3 ~0.6 s after lift-off (z < 0.1 m, drifting +y) and never regained it in
   flight → coasting estimate (fake max 1.89 m) → fallback descent → tipped 35° → firmware disarm. Real height stayed low.
   **Lift-off timing study 2026-12-03 (28 runs, arm → 0.5 m; planned ramp ≈ 3.3 s):** m3 slow (> 3.5 s) in 14 of 23 complete runs (median 5.2 s,
   up to 37 s, 32 cm behind the ramp, throttle −10 vs line) but FAST (1.2–1.6 s) whenever its resting pack was < 3.85 V = low-pack offset +45 active →
   m3 lacks ~+30…+45 only at lift-off on ≥ 3.85 V packs. m2 slow 2.2–6.3 s before ctune, 1.5–2.7 s after (+8 base helped). m1 always 1.1–2.9 s =
   AHEAD of the ramp (leaps → overshoot 1.3–1.5 m). m4 1.1–2.8 s since 04h. Proposed (not applied): m3 lift-off-only extra (e.g. low_pack_below_v 4.30
   with ~+30 counts, or a per-drone floor assist), m1 base −10.
   **045520 (2026-12-03, circle, full packs 4.13–4.17 V): same again** — m3 TRACKING until 0.3 s after its arm (z ≈ 0.05), then
   PREDICTED → LOST in 0.9 s (other markers fine, 1557/1560 frames decoded) → PERCEPTION_LOST → SWARM_LAND 6 s into take-off, m3 tipped
   (roll 22°) + disarmed; m4 never armed (stagger). 2× for marker 3 only, at the moment its motors spin up → check its tag is flat/stuck.
13. **3-drone LINE blocked by its own separation rule** (165954, m2/m1/m0): drones reached their slots 0.73–0.75 m apart, but
   planner hard = 0.50 + 3·√(σa²+σb²) + closing·reaction rose to 0.816 m because m1/m0 position sigma was 0.05–0.084 (estimator
   PREDICTED, camera age 0.13–0.15 s; tracker ~55 min old) vs m2 ≤ 0.036 → hold/resume ×3 → RESUME_FAILED → land. Line spacing
   0.75 leaves no margin once σ ≥ ~0.06. Proposed (not applied): restart the tracker before line runs; line spacing ~0.90.
   170335 CIRCLE m2/m1/m0 failed the same way: started in a LINE along y 0.70–0.74 apart (fine for LINE, bad for CIRCLE);
   middle drone m1 boxed in, drifting ±0.10 m (σ 0.03–0.06) → hard 0.62–0.72 m crossed 5× → RESUME_FAILED. For circles start
   drones ON the circle (3 drones: (0,+0.50), (−0.48,−0.33), (+0.48,−0.33)), never one in the centre.
   041925 (4-drone linex LINE, 4.0 V, σ 0.017–0.022 so NOT sigma): drones reached the slots (x −1.09/−0.38/+0.38/+1.11) but
   neighbours wobbling to 0.65–0.72 m with closing +0.02…+0.11 m/s re-triggered RECOVERY 13× (D1/D4, D2/D3) → never 0.5 s all within
   0.09 m → NO_PROGRESS livelock land after 45 s. Started scattered (y −0.60…+0.86) vs 041536 (all near the line, ACQUIRE 6 s, waved).
14. **Wave never starts after the formation is reached** (circle bench: gate loosened 2026-12-02, see Commands) (193336 circle r 0.75): planner ACQUIRE → WAVE gate (planner/models.py
   defaults, not in the yaml) needs ALL drones within `settle_tol_m` 0.09 m (3D) of their slot AND < `settle_speed_m_s` 0.10 m/s
   for `settle_dwell_s` 0.5 s at once. Real hover: m2 (+y slot) median error 0.089 m / speed 0.13 m/s, m0 0.093 / 0.14 → all
   three inside together only 4 % of the time, longest 0.4 s → 23 s in ACQUIRE, no wave. Proposed (not applied): looser gate
   for hardware, e.g. 0.15 m / 0.20 m/s, or start anyway after N s within 0.15 m.
15. **First 4-drone circle bench** 051431 (r 0.75, hover 1.0, packs 4.06–4.10 V → full-pack offset NOT active, all < 4.10 resting): take-off
   11 s OK, all four ON their slots (r 0.73–0.77, xy sd 4–5 cm, neighbours 1.06 m, min 0.87), tilt sd 0.8° (m4 1.5°) → NOT downwash/
   separation. RECOVERY ×7 all by `tracking 0.241–0.248 > pause 0.24` with NO pairs = height bobbing (m4 z 0.39–1.32, dropped 1.00 → 0.42
   in 1 s at 55 s with throttle +24…+50 over line; m1 overshoots to 1.35 at −37 under line) → NO_PROGRESS livelock land at 78 s, never waved.
   Per pause: m1 ×3 (too HIGH), m4 ×3, m3 ×1; neighbours ≥ 0.86 m, errors vertical → not downwash. APPLIED 05:3x: m1 line refit
   (line runs only) + tracking pause 0.30. Still proposed: m4 line refit, wave gate, check m4 props/motors.
16. **Wave too small, marker 4 worst** (sine fit of z in steady WAVE, 6 s period, 2026-12-03): timing between drones is right
   (90° ± 7° steps), shape clean (residual 1.5–3 cm), but amplitude only 53–94 % of 0.15 m (023834: m2 94, m3 81, m1 73, m4 53 %;
   030927: m3 92, m1 85, m2 82, m4 36 % + hung at 1.13–1.18 m for 5 s with throttle −25…−49 under its line → m4 line too high).
   Drones move as commanded (~65–79 counts per m/s², config 75); the controller sends only 6–13 counts of swing (pure feed-forward
   needs 12) → loop under-commands. Reference is NOT recorded → can't split ff vs feedback. Proposed, not applied: record
   /swarm/desired_trajectory, refit m4 line (`./fit_throttle.sh --marker 4`). APPLIED 03:3x (tag wavelead): period 6 → 8 s +
   height lead 0.25 s in linex/circle files (camera 40 ms + link < 0.1 s of the lag; rest = motors + soft loop).
   **First flight 035003 (full packs 4.1 V, 24 s wave): NO improvement** — amplitude m2 87 / m1 79 / m3 66 / m4 57 % (mean 72 %, same as
   the 6 s flights 66–75 %), residual 2.7–4.2 cm. At 8 s the controller's wave accel is only ~0.09 m/s² (≈ 7 counts) and its swing
   is 61–92 % of nominal; z lags the commanded accel by 15–75° (m3/m4 worst) → small-signal thrust response, not loop delay.
   062205 (circle, ctune, 3.92–4.07 V, 8 s of WAVE): m4 best (wave 78 %, z RMS 7 cm), m2 2nd (53 %, best xy/tilt), m3 30 %, **m1 worst: wave 2 %,
   xy 23 cm behind on the circle, z flat at ~0.95 while the ref went 0.80→1.20 → ALTITUDE_DEFICIT 0.18 m → SWARM_LAND** (throttle stayed AT/below its line:
   commanded az −0.2…−0.56 m/s² at the crest = wound-down integrator after its 1.34 m overshoot, not a thrust limit).
17. **Circle + 0.20 m wave over the planner speed limit** (060528) and again 062052 (m1 v 0.352 at 27.5 s → hold → RECOVERY, run stopped by the user): rotation 24 s at r 0.85 = 0.22 m/s + wave peak vz 0.21 m/s (A 0.20, 6 s)
   = 0.31 m/s nominal; the phase catch-up pushed D3 to 0.351 > `flight.max_speed_mps 0.35` → PLANNER_FAULT_HOLD in WAVE → resume → m3 (3.88 V)
   ALTITUDE_DEFICIT → land. Came with wave20 (A 0.15 gave 0.27). Proposed, not applied: circle file `max_speed_mps` 0.40 or `rotation.period_s` 28.
7. 0.45 m spacing would need planner separation changes (formula floor, sigma factor); planner separation lowered to 0.40
   on 2026-12-02 (spacing still 0.75). Offline sim `mission/executive.py` now takes `image_size` and `floor_tags` for the real D455 setup.
