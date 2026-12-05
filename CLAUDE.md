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
- `build/swarm_v4/swarm_v4` is a symlink to `src/` → code/config edits apply on the next launch, no rebuild. **NOT on the PC `kridega`
  (checked 2026-12-03): install/ is a COPY there → rebuild after every code edit, else launches run old code** (`ls -l install/swarm_v4/lib/python3.12/site-packages`).
  (New machine: `colcon build --symlink-install --base-paths src` once.)
- **Portable paths (2026-12-03):** no user-specific absolute paths in code/configs. `calibration_file: d455_rgb_1280x720.yaml`
  is relative (config.py resolves it next to the hardware yaml). Keep it that way: never commit `/home/<user>/...` paths.
- **New PC:** copy this repo + the tracker by USB (never online), then `bash setup_new_pc.sh` (Ubuntu 24.04: apt ROS Jazzy +
  RealSense 2.59 from librealsense.realsenseai.com (intel.com host is gone), udev, tracker venv + build, colcon build, checks paths; `--no-apt`, `--tests`).
- Camera tracker is a SEPARATE repo, kept INSIDE this one at `<repo>/d455f_aruco/d455f_aruco_ros2` (its SOURCE is tracked in git here, checked
  2026-12-05; only its venv / ros2 build+install+log / logs are git-ignored; `d455f_aruco/COLCON_IGNORE` keeps the main colcon build out). `run_d455_tracker.sh`/`setup_new_pc.sh` look there
  first, then the old `~/d455f_aruco/d455f_aruco_ros2`; `D455_TRACKER_DIR` / `TRACKER_DIR` override. After moving it: rebuild its
  venv + install (`bash setup_new_pc.sh --no-apt`), they hold absolute paths. `./run_d455_tracker.sh` starts it. It stops publishing to ROS after ~23–30 min (file log keeps running) → restart it before each mission if > 20 min old. Tracker window START SPOTS (tag guide, LINE violet / CIRCLE blue) are NO LONGER DRAWN since 2026-12-05 19:31 (tag noguide, on request: the `guide.draw` call in d455f_aruco_swarm.py commented out; PlacementGuide + `--mission-config` still load; flight axes etc. unchanged). Since 2026-12-04 (tag flightaxes) the tracker WINDOW shows the FLIGHT frame: yellow X/Y arrows at flight (0,0) and per-drone `FLIGHT XYZ` / V / RPY yaw, the FRONT heading text (all window modes), from hardware.yaml camera.mount_x/y/yaw (`--flight-frame-config`, re-read when the tape calibration rewrites it); published points stay in the tracker frame (the bridge rotates them). Since 2026-12-04 (tag uptime) its 2 s console line and the window's top line show `up mm:ss`, plus `RESTART TRACKER` from 20 min (tracker runs from ros2/install_jazzy → rebuild the tracker package after editing its .py files).
- **Network camera = 2nd, separate camera pipeline for Docker (2026-12-05, tag netcam, on request; default unchanged = `./run_d455_tracker.sh`, USB):**
  host `tools/d455_stream_server.py --push 127.0.0.1:8093` (Windows: `tools/run_d455_stream.ps1`; needs only pyrealsense2 + numpy, opencv optional; page :8094)
  streams colour bgr8 + lossless z16 depth + intrinsics/extrinsics/depth scale → tracker `--camera-source listen:PORT | http://HOST:8094` (new
  `network_source.py`, rebuilds real rs frames in a librealsense software device → detection/localization code unchanged; default `usb`).
  Docker: service `netcam` (`docker/netcam_tracker.sh` = run_d455_tracker.sh args from hardware.yaml, NO tape calibration, --headless; tracker
  venv /opt/tracker-venv, source copy /opt/d455_tracker), missions IN that container: `docker compose exec netcam swarm-fly drones:=m2,m1 task:=line`.
  Verified on this PC with synthetic frames only: 30 fps, 4 tags exact to 3 mm, ~21–27 ms; /drone_N/pose on ROS ok; tests `tests/netcam` (9). REAL D455 (21:5x, 35 s, drones on the floor): 28–30 fps,
  93 MB/s raw+zlib, 4 markers tracked, age median 54 ms, floor calibrated. Image `pluto-swarm:latest` BUILT 2026-12-05 22:1x (6.2 GB, in-image tracker check OK); container `netcam` tested with synthetic frames:
  port 8093 published, 29.8 fps, /drone_2/pose (−0.501, 0.402, 1.001) inside the container, swarm-fly present. REAL D455 into the container 22:2x: TRACKING 29 fps, 83 MB/s, delay 2 ms, all 4 /drone_N/pose at 28.9 Hz.
  NOT yet: dry run from the container, Windows/Docker Desktop, a flight. Browser depth probe page `/probe`
  (`--probe-only`; untested in a browser). This PC has `docker-compose` (hyphen), not `docker compose`.
  Undo: `./tools/revert_backup.sh netcam_212737 --apply` + `cp` back the 2 tracker files `d455f_aruco/.../{d455f_aruco_swarm.py,ros2/d455f_aruco_tracker/CMakeLists.txt}.bak_netcam_212737`, rebuild the tracker, delete tools/d455_stream_server.py, tools/d455_browser_probe.html,
  tools/run_d455_stream.ps1, docker/netcam_tracker.sh, docker/fly.sh, tests/netcam, d455f_aruco/d455f_aruco_ros2/network_source.py.
- Git: origin = PRIVATE GitHub repo `pluto-swarm-sim-main`, branch `main`, `core.filemode false`. Git-ignored:
  `logs/` (tracker logs ~1 GB), `log/`, `.venv/`, `*.bak_*`, the tracker's venv/build/install/logs, `Drone_Battery_Modelling/` (regenerate with
  `tools/export_battery_dataset.py`). NOT in the repo: flight logs `~/swarm_hw_logs/` and the tracker — a new
  machine has neither unless copied. Commit/push only when the user asks.
- Tests: `ROS_DOMAIN_ID=77 python3 -m pytest -q -p no:cacheprovider tests/hardware tests/mission tests/controller tests/supervisor tests/planner`
  All pass (the old `test_page_config_time_and_status` failure was a stale test, fixed 2026-12-02: `/config` has `device_label`).
  mission/supervisor/planner take ~13 min; controller+hardware ~35 s.
- **Cleanup baseline** (branch `submission-cleanup`): `python3 tools/dump_effective_params.py <params.yaml> line|circle` prints the effective
  planner/controller/supervisor values; compare with `tools/baseline/linex.json` / `circle.json` after every cleanup step (`diff`, must be empty).
- **Simulation realism (2026-12-05, tag simreal, ON by default in `v4_mission.launch.py` / `run_v4_mission.sh`; `realism:=false` = old ideal plant,
  identical numbers):** `simulation/realism.py` + `config/sim_realism.yaml` (one `enabled` per effect, sources in comments). Physics (SDF 54 g,
  thrust/weight 1.48, throttle lag 0.10 s + backlash 8, vertical damping 0.4/s, attitude lag 0.12 s), ground effect (+8 % at the floor, gone by
  0.4 m), per-drone need vs line (D1..D4 = m2, m1, m3 repaired, m4 with rare thrust loss), battery drain/knee 3.85/collapse 3.62/fw disarm 3.55,
  post-arm voltage jump + bridge F1, wake shake + downwash, room air −y→+y (downstream ×1.8), Wi-Fi 15.358 s cycle stalls + rare shared drops
  (≤ 0.6 s), camera floor-tag flickers + spin-up tag loss (stalls optional). Check a run: `python3 tools/sim_realism_check.py sim_logs/<run>`
  (REAL ranges built in). Tuned 4-drone line/circle: all metrics inside the real ranges; scattered starts can still livelock in ACQUIRE
  (RECOVERY on close pairs, like 041925) — start near the slots. Only `RigidBodyQuad` hooks (neutral defaults) changed; unit tests
  `tests/simulation/test_realism.py`. Never run `run_v4_mission.sh` during a live launch (it `pkill -9`s node names).
- **Sim ends by itself (2026-12-06, tag autoexit, on request)**: ~3 s after MISSION_END (report written) the sim executive exits
  (node param `exit_after_done_s`, default -1 = never → hardware launch unchanged) and the sim launch's OnProcessExit → Shutdown stops every
  node (logger writes summary.txt / index.txt, plant closes Gazebo); `./run_v4_mission.sh` then returns. `exit_on_end:=false` = stay open
  until Ctrl-C (old). An executive crash also ends the sim. Undo: `./tools/revert_backup.sh autoexit_035653 --apply` + `chmod +x run_v4_mission.sh`.
- **Gazebo physics = SIM DEFAULT since 2026-12-06 (tag gzdefault, on request)**: `./run_v4_mission.sh` uses it with no argument (launch arg
  `physics` default `gazebo`; 1-4 drones auto-use `sim_mission_gazebo.yaml`); `physics:=plant` = our own 6-DoF plant (old default). If gz.sim8 does not
  import (Gazebo Harmonic not installed: setup_new_pc.sh / docker don't install it) the launch prints a WARNING and falls back to plant.
  5-10 drones + gazebo used to FAIL at launch ('more than 3 levels of base files': generated file → sim_mission_gazebo → sim_mission →
  mission) → `params.MAX_BASE_LEVELS` 3 → 4 (2026-12-06, in tag tapecal).
  Undo: `./tools/revert_backup.sh gzdefault_032426 --apply` then `chmod +x run_v4_mission.sh`.
- **Gazebo physics (2026-12-05, tag gzphys)**. `simulation/gz_physics.py`:
  gz-sim 8 server IN the plant process (TestFixture), DART 2 ms, gravity, free Pluto models (models/pluto_1_2), floor friction + drone-drone
  collisions, stepped in lockstep (5 steps per 10 ms tick). GzBody = RigidBodyQuad interface (link, faults, realism hooks unchanged); Pluto FC
  emulator (pluto_dynamics.fc_step) -> motor lag -> rotor thrust/torque + rotor drag (3e-6) as one add_world_wrench per drone. With gui the
  window is `gz sim -g` on that world (no path trails). ~1.1x real time alone. Line s3: same as plant (z 1.9-2.5 cm, 94-97 %); circle s3: xy
  2.6-2.7 cm (plant 0.5-0.7: rotor drag). Not supported: tilt_kick, mass/inertia_scale. Tests tests/simulation/test_gz_physics.py.
- **Sim camera 87 x 58 deg (2026-12-06, tag fov87, on request)**: 87 deg along world y (the line axis), 58 deg along x; image 720 x 1232 px
  (width = world x; launch args `hfov_deg` 58 = x, `fov_y_deg` 87, `image_width` 720; params SIM_CAMERA_FOV_X/Y_DEG, sim_camera_image()). Height:
  **1-4 drones fixed 3.05 m** (user: keep 10 ft) → sees x ±1.03 / y ±1.76 at the wave top (x fence NOT fully in view, like the real rig);
  5-10 auto (whole fence in view): 5-6 → 5.55 m, 7-8 → 6.90, 9-10 → 8.25 (were 3.90 / 4.75 / 5.60 with 100 deg 4:3). Floor tags keep their old IMAGE
  positions per axis (`v4_common.sim_floor_tags`). Offline tools (mission/executive.py, integrated_flight, v4_standalone, rgb/synth) still 100 deg 4:3.
  Undo: `./tools/revert_backup.sh fov87_031317 --apply`.
- **Sim camera calibrated on the floor TAPE SQUARE, no tiles (2026-12-06, tag tapecal, on request)**: the sim floor now shows only a white
  tape square (5 cm, centred on the arena edge: ±1.5 m for 1-4 drones, the scaled arena edge for 5-10; `rgbd_perception.tape_square_scene`);
  the 8 ArUco floor tiles are gone from every frame. Extrinsics = `calibrate_extrinsics_tape`: tape mask → outer + inner ring → 4 fitted
  sides each (undistorted) → 8 corners → solvePnP; 90° symmetry resolved by the nominal nadir mount. Lens (intrinsics) still from the
  rendered chessboard; depth bias on the tape floor. Launch args `calibration_target` tape|tiles (tiles = old way), `tape_width_m` 0.05.
  Offline check vs true pose (est. lens): 3.05 m tape 4.6 mm / 0.14° (tiles 9.9 mm / 0.12°); 5.55 m 12.5 mm / 0.05° (tiles 13.0 / 0.06);
  **8.25 m (9-10 drones) both ~9-11 cm off: the chessboard LENS calibration is poor there (tape with the true lens 4 mm)** — not fixed.
  Undo: `./tools/revert_backup.sh tapecal_033837 --apply`, delete tests/simulation/test_tape_calibration.py.
- **Scaled sim + drawn geofence (2026-12-05, tag scale)**: arenas n 1-4 3x3 m, 5-6 `sim_scaling_n6.yaml` 4.5 m, 7-8 `sim_scaling_n8.yaml` 6.0,
  9-10 `sim_scaling.yaml` 7.5 (was 8.0); camera heights: see fov87 above; scaled files fly to slots at 0.30 m/s (0.18 -> 10-line planned 49 s > 45 s NO_PROGRESS).
  Windows (Gazebo, PyBullet, Gazebo physics) draw arena, geofence box (posts +
  ceiling), camera + frustum + its view at the wave top (static, scene_from_params). Sim executive plans in a child PROCESS
  (param planner_process, sim launch only; hardware default off): 10-line CBS ~16 s in a thread starved the reference stream ->
  REFERENCE_EXECUTION_TIME_MISMATCH -> SWARM_LAND. Verified: n 4/6/8/10 line+circle COMPLETED, 99-100 % within 10 cm.
- **Sim speed + Gazebo tuning (2026-12-05, tag simfast)**: renderer caches the static floor layer + pooled noise (opt-in in the render
  workers; pixel-identical, 59 -> 23 ms/frame), sim launch sets FASTRTPS_DEFAULT_PROFILES_FILE=config/fastdds_sim_shm.xml (32 MB SHM; 8.6 MB
  frames 22 -> 13 ms; a user-set profile wins), Gazebo-physics window on the GPU (same backend choice as GazeboViewer). Speed: plant 0.52 -> 0.68x,
  gazebo 0.46 -> 0.60x real time; rest = inter-process hand-offs (timers/polling), would need a pipeline rework. physics:=gazebo auto-uses
  `config/sim_mission_gazebo.yaml` (x/y pos 2.5 / vel 1.6 / ki 1.0 vs rotor drag): circle xy 2.7 -> 0.7 cm. Bench: tools/sim_tune_bench.py --physics gazebo --task circle.
  NOTE: another agent (Gemini 'agy', scratch run_batch.py) ran 35+35 sim batches in this repo on domains 110/111 on 2026-12-05.
- **DEFAULT sim = near-perfect (2026-12-05 21:xx, tag simperfect, user: "as perfect as possible, keep downwash")**: `sim_realism.yaml`
  now = real airframe numbers + ground effect + DOWNWASH (push under a drone + small wake shake 0.25, no solo shake); lags/backlash/damping 0,
  drones/battery/jump/link/camera/room_air OFF. Full realistic set kept as `config/sim_realism_full.yaml` (`realism_file:=$PWD/src/swarm_v4/config/sim_realism_full.yaml`).
  sim_mission.yaml z gains now 1.0 / 1.6 / 0.65 (halfway; 1.3/2.0/0.8 suit the full set). Line/circle seeds 3/5/7: all COMPLETED, peaks 0.90-1.01 m,
  wave z RMS 1.7-2.7 cm, 90-98 %, xy 0.4-0.7 cm, 100 % within 10 cm, no pauses. Remaining: z ~0.12 s ahead of the reference (also in the old ideal
  sim; wave.z_lead_s cannot be negative).
- **Simulator params = `config/sim_mission.yaml` (2026-12-05, tag simtune; user decision: sim-only, real drones keep mission.yaml)**:
  `base: mission.yaml` + overrides tuned on the realism plant (realism file unchanged): pid z pos 1.0 / vel 1.6 / ki 0.65 (now; 1.3/2.0/0.8 at simtune, lowered by simperfect), x/y vel_kd 0.5;
  formation.safety_early_margin_m 0.04 (0.10: planned 0.55 m crossings + realistic closing jitter -> endless RECOVERY);
  preflight.start_inset_y_m 0.30 (random starts at the fence -> tier-2 HOLD loop). `params.SIM_MISSION_FILE`; sim_scaling.yaml builds on it.
  Bench: `tools/sim_tune_bench.py` (controller core + realism plant, ~4 s/run). ROS: 7/7 line/circle runs seeds 3/5/7 COMPLETED, 0 pauses,
  wave z 2.6-6 cm, 88-104 %, lag ~0. NOT flown on hardware (real vel_kp z 1.9 swung in 2026-11); mission.yaml has start_inset_y 0.0 too.
- **Web dashboard (`dashboard/`, on request; Step 1 tag dashboard1, Step 2 tag dashboard2_104354, 2026-12-05):** React + TS + Vite + R3F.
  Live Demo = deterministic SAMPLE mission (seed 42). **Simulation tab** = Start/Stop `v4_mission.launch.py` via the adapter
  `python3 dashboard/adapter/run_adapter.py` (stdlib only; own process group, never run_v4_mission.sh; sim on **ROS_DOMAIN_ID 88**, 42 refused,
  localhost discovery; runs in `sim_logs/dash_*`), streams gt / est / desired_trajectory / health / telemetry / mission / supervisor / plant /
  metrics over WebSocket. `--test-feed` = synthetic, no ROS (labelled so). Frontend `cd dashboard && npm run dev` → http://127.0.0.1:5173/#/simulation
  (or `npm run build` and open :8765). Tests `tests/dashboard` (plain Python). **Not yet run against real ROS** (built on Windows without ROS):
  first real nominal + occlusion run, topic schemas live, SIGINT stop are open. Undo: `./tools/revert_backup.sh dashboard2_104354 --apply`,
  delete `dashboard/adapter`, `dashboard/src/sim`, `dashboard/src/telemetry`, `tests/dashboard`.
  **RUN ON HARDWARE FROM THE DASHBOARD (tag hwrun_205326, 2026-12-05, on request 'run button that starts everything'):** `./dashboard.sh`
  = hardware adapter with `--control` + sim adapter + Vite (Ctrl+C stops all; `--read-only` = old view). Live Demo left panel: pick markers
  (click order = take-off order), task, wave, Dry run (default) / REAL FLIGHT (3 ticks + type FLY), LAND (operator land message), KILL
  (2 clicks → ./kill.sh), Stop (refused while armed in a real flight unless forced). Refuses: other launch, no tracker; real flight also
  sim running / tracker > 20 min. Code: `pluto_dashboard_adapter/hw_control.py` (separate from the 6 read-only modules, which test_hw_readonly
  still checks), `src/hw/HwRunPanel.tsx`, tests `tests/dashboard/test_hw_control.py`. Verified: unit tests + dashboard.sh start + GET /hw/api/run
  live; **no launch has been started from the panel yet** (first use: a dry run). Undo: `./tools/revert_backup.sh hwrun_205326 --apply`, delete
  `dashboard.sh`, `hw_control.py`, `HwRunPanel.tsx`, `test_hw_control.py`.
  **Live Demo camera panel removed (tag nocam_210025, on request: camera shown on a separate screen)**: HardwareLive.tsx no longer renders
  CameraPanel (file kept). Undo: `./tools/revert_backup.sh nocam_210025 --apply`.
  **Sim camera in the Simulation tab (tag simcam_201142, 2026-12-05, on request):** adapter `GET /api/camera.jpg` = newest `/camera/rgbd/overlay`
  frame as JPEG (≤ 720 px, `pluto_dashboard_adapter/camera.py`), subscribed ONLY while the page polls (~5 fps; dropped 3 s after); shown in the camera inset.
  **REVERTED 2026-12-05 20:18 (`revert_backup.sh simcam_201142 --apply`, not by Claude)**: camera.py / useSimCamera.ts / test_sim_camera.py are
  left unused (2 tests in test_sim_camera.py fail until it is re-applied or they are deleted). Pre-existing: `RosBridge.close()` does not
  join its thread → core dump at adapter exit. Undo: `./tools/revert_backup.sh simcam_201142 --apply`, delete `camera.py`, `src/sim/useSimCamera.ts`, `tests/dashboard/test_sim_camera.py`.
  **Steps 3+4 (tag dashboard3_111346, 2026-12-05):** separate READ-ONLY hardware adapter `python3 dashboard/adapter/run_hw_adapter.py
  [--launch-args "drones:=m3,m2 ..."] [--log-dir ~/swarm_hw_logs]` (port 8766, `/hw`, subscribe-only on $ROS_DOMAIN_ID/42, GET only, writes nothing;
  `--fixture` = labelled test data, `--no-ros`) → tabs Mission Setup (effective YAML + browser-only take-off order preview), Live Demo hardware, Previous
  Flights (replay of `record.jsonl`). Tracker: opt-in RGB-D preview `./run_d455_tracker.sh --preview-port 8092` (d455f_aruco_ros2/preview_stream.py, own
  thread, encodes only while watched; off = unchanged; tracker rebuild needed). New runs get `<run>/manifest.json` (`swarm_v4/run_manifest.py`, written by
  hw_recorder_node; colcon rebuild on kridega). **Not yet run against real ROS / camera.** Undo: `./tools/revert_backup.sh dashboard3_111346 --apply`, plus
  `cp` the two `d455f_aruco/...bak_dashboard3_111346` files back, delete the new files (list in HISTORY.md).
  **Step 5 (tag dashboard5_150200, 2026-12-05):** OFFLINE calibration preview in Mission Setup (`fit_hover_throttle.py` fit per PHYSICAL drone via its marker,
  converted to the profile's hover_ref_v_per_cell, hardware.yaml diff downloaded for MANUAL review, never written) + Fleet Health under Previous Flights (hover
  effort / battery drop / take-off vs the drone's own history; link + tracking apart; Typical / Watch / Insufficient data; evidence links open the replay).
  `fit_hover_throttle.py` refactored (select_flights, fit_marker, patch_entry_text, flight_windows(detail)); CLI output byte-identical. Its `MARKERS` table is
  stale (lists marker 0, not marker 4) — not changed. Not yet run on the real `~/swarm_hw_logs`. Undo: `./tools/revert_backup.sh dashboard5_150200 --apply`,
  delete `dashboard/src/fleet`, `pluto_dashboard_adapter/{fleet,cal_fixture}.py`, `tests/dashboard/test_fleet.py`.

## Commands (give these to the user)
```bash
cd <repo> && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=42
./run_d455_tracker.sh                          # T1 camera (first; wait for "=== TAPE ORIGIN SET ===")
./kill.sh                                      # T2 emergency disarm (motors stop, drone falls)
ros2 launch swarm_v4 hardware_mission.launch.py drones:=4 dry_run:=false                          # T3 line + 18 s wave
ros2 launch swarm_v4 hardware_mission.launch.py drones:=4 task:=circle wave_seconds:=30 dry_run:=false
ros2 launch swarm_v4 hardware_mission.launch.py drones:=m3 task:=hover wave_seconds:=40 dry_run:=false   # one drone
./operator.sh land        # gentle land of all drones (needs ROS_DOMAIN_ID=42 exported)
./battery.sh              # battery of all drones, parallel, ~0.2 s (only when no mission runs; --scan = old subnet scan)
```
- **Launch defaults (2026-12-04, tag launchdef):** no arguments = `vision:=d455 d455_port:=0` (tracker on this PC, estimator legacy), `task:=line`,
  wave 18 s, `config/mission.yaml`, `config/hardware.yaml`, link schedule free, **dry_run true**. Put `dry_run:=false` LAST. Prints START-UP SUMMARY and
  EFFECTIVE VALUES; refuses > 4 drones, tasks other than line / circle / hover / line,circle / circle,line, and a hardware.yaml arena differing > 1 cm from
  the params file. `vision:=browser` = webcam page :8080 (rgb estimator); `vision:=d455 d455_port:=8091` = tracker on another host. On PC `kridega` the
  launch uses the INSTALLED copy → rebuild after editing (`colcon build --packages-select swarm_v4 --base-paths src`).
  **Router stalls (2026-12-04, tag backlog, on request):** `link.max_backlog_bytes: 300` (pluto_link.py): a 20 ms RC frame is SKIPPED while the TCP socket
  still holds > 300 unsent/unacked bytes (Linux TIOCOUTQ; RC frame 22 B, ~10 frames ≈ 0.2 s), so after a stall the drone gets the newest sticks, not a burst
  of old ones; one-shot commands stay queued; connection kept; counter `backlog_skips` in plant_status. mission.yaml `failsafe.link_loss_land_s` 1.0 → **1.5**
  (D3's 1.02 s drop landed the swarm twice). AP background scanning (the real cause) still on: admin access needed. Untested in flight.
  Link timing now in hardware.yaml (tag cleanup34): `link.command_delay_s` 0.06, `link.max_round_trip_s` 0.15 (launch args `command_delay_s` /
  `max_link_round_trip_s` default '' = YAML). Simulator defaults match hardware: `./run_v4_mission.sh` / v4_mission.launch.py → task line, wave 18 s.
  `ros2 launch swarm_v4 controller.launch.py drones:=N [params_file:=...]` = controller node alone (controller.yaml + mission.yaml).
- **Choosing drones:** ONE file `hardware.yaml`; `drones:=4` (D1..D4), `drones:=D1,D2`, or by marker `drones:=m2,m3` (renumbered D1, D2). Single drone →
  `task:=hover` (line / circle plan formations). Old per-subset files `hardware_m*_*.yaml` / `drone_params*.yaml` were deleted 2026-12-03 (tag rmvariants).
- **WORLD AXES TURNED 90° (2026-12-04 18:2x, tag axisturn, on request):** world **+y = the camera's long image side** (87° FOV; was x). hardware.yaml
  `camera.mount_yaw_deg` 1.768 → 91.768, mount x/y (−0.066, −0.087) → (0.087, −0.066), new `camera.world_axis_turn_deg: 90` (show_centres.py / tape calibration
  add it, so a tracker restart keeps the turn). Launch gives the planner the long side as y (yaw 45–135° rule): camera area x ±0.93 / y ±1.68 at the wave top.
  mission.yaml: geofence **x ±1.5 / y ±1.5** (3 × 3 since 2026-12-04 22:3x, tag fence15; before ±2.0 / ±2.0): supervisor lands beyond ±1.60, disarms beyond ±2.30; in y it now acts inside the camera view (~±1.65–1.85 m), in x the camera (~±1.0 m) still loses a drone first. **Start area x ±1.5 / y ±1.5 since 2026-12-05 (tag arena3, on request: insets 0 / 0)**; the camera sees only x ≈ ±1.05 at hover → place drones within x ±0.85 yourself (D1/D3 lost at x ±1.1, 012915/013133/013640), **line along y**, centre (0.05, 0). Same physical area;
  old notes below use the OLD axes (old +x = new +y, old +y = new −x). x fence never acts in normal flight (≥ 0.5 m away; the controller's fence rows bind
  only when the 0.8 s prediction crosses it). Not flown yet: check drone positions/headings in a dry run with the tracker first.
- **Formation files:** `mission.yaml` holds line AND circle: `formation.line` (along y since axisturn; was along x, centre (0, −0.05), spacing 0.75, start gate 0.09 m / 0.10 m/s) and
  `formation.circle` (radius 0.85 at (0, 0), start gate 0.15 / 0.20). Wave 0.20 m / 6 s (10 s flown once 2026-12-04 23:5x, tag wave10, reverted on request); circle rotation 28 s; max speed 0.40 (2026-12-04). For a circle,
  start the drones ON it: (±0.85, 0), (0, ±0.85) — the drone starting farthest from its slot is usually the worst wave drone. Simulation: 1–4 drones
  mission.yaml, 5–10 `sim_scaling.yaml` (`base: mission.yaml`, 8 × 8 m).
- Preflight: drones ≥ 0.55 m apart on the floor (refuses < 0.50), inside the start area; ACC calibration runs at every launch — don't touch drones
  until `ACC_CAL DONE`; `ACC_CALIBRATION_FAILED ... armed` = drone was still armed.
- Bench history (downwash x-line, circle bench, wave tuning results 041437 / 052000 / 051649, old subset files): HISTORY.md "Archived Commands notes".

## Drones (identify by MARKER / MAC — IPs and slot names change; `./update_ips.sh` rewrites IPs by MAC)
Network since 2026-12-02: Wi-Fi 10.10.60.0/24 (laptop wlo1 10.10.60.14, router .1); drones .5–.8 (was 192.168.0.10x).
`hover throttle = hover_throttle + hover_counts_per_volt × (4.13 − V)`; V = smoothed per-cell reading; 4.13 is just
the pivot. Lines should sit ~+20…+25 above the steady-hover need (marker 3 holds −19…−33): that margin gives
a clean lift-off against the −20 take-off offset and ground-effect reduction; the controller removes it in hover. Controller adds −120…+75 counts around it; clamp 1100–1940 (per-drone `throttle_max` possible in hardware.yaml, none set).

| hardware.yaml | Marker | IP | MAC | Line | Trims r/p | Yaw off | Notes |
|---|---|---|---|---|---|---|---|
| D1 | 2 | 10.10.60.5 | 2c:f4:32:11:f7:50 | **1625 + 256** (2026-12-03 05:4x ctune, was 1617: fit need 1617 + 237 → 0 margin) / 1617 + 256 (05:1x, was 1610: fit of 12 flights 1595 + 263 → old line only ~+15 over need; 050045 hopped on a full pack) | **+4 / −3** (ctune, was 0 / −7: +9/+9 extra every flight) | 0 | best drone; tuned 14:4x like marker 3: line ~+22 above the steady-hover need at every V (need 1621 at 4.00 V, fit of 8 flights 141320..143649 weighted to 4.0 V); an exact-need line (1588) lifts slower; was 1608 + 224, pitch trim +10; offsets shifted ~13–14h; boost OFF; not flown yet |
| D2 | 1 | 10.10.60.6 | 2c:f4:32:51:af:29 | **1625 + 250** (2026-12-03 05:4x ctune, fit need 1598 + 283; half-way) / 1631 + 221 (05:3x, fit of 10 LINE flights only; was 1645 + 246, +13…+22 over need → overshoots to 1.35 m in 051431) | +5 / +12 | 180 | comp cap 230; 09:30–09:42 lost thrust (sank to the floor 093430, could not lift 094240); after the user's hardware check 10:06 fine again (−18, ±0.03 m); 14:5x margin check: line ~+15 above need at 4.0 V but only +4 at 3.9 (needs ~358/V) — proposed 1640 + 340 (not applied); **16:55 sudden drop again** at 4.00 V: 0.70 → 0.33 m in 1 s at 1697–1749 (~+40…+95 over need), link fine → check props/motors before tuning; **2026-12-03 042435: free-fall 1.0 m → floor in 0.4 s at 3.87 V, throttle at the +75 cap, link + camera fine, neighbours ≥ 1 m (dip 1.07 → 0.64 at 52 s before) = intermittent motor/prop/connector** |
| D3 | 3 | 10.10.60.7 (answers as MAC ..ae:82) | 2c:f4:32:51:af:b7 (board answers as ..ae:82! → `./update_ips.sh` can't find it) | **1660 + 360** (2026-12-04 20:4x: 1630 REVERTED on request after 203609 slow full-pack lift-off) / 1630 + 360 tried 19:5x (new motor fit 1613 + 360) (2026-12-03 21:56 m3line, was 1649 + 290; D3 is weak, see issue 20 → **go back if its motors are fixed**; adds +8 at 4.18 V, +23 at 3.96, +33 at 3.82; NEVER with a pack < 3.85 V at rest: the low-pack offset adds up → runaway climb) / 1649 + 290 (05:4x ctune slope 240 → 290, fit need 1635 + 385; half-way) / 1649 + 240 (05:1x, was 1640: fit 1630 + 287 → +22 at 4.20 V; earlier 1618 → 1640 22:5x); **low-pack offset**: resting V < 3.85 before arming → +45 + 170/V × (3.85 − V) all flight (04:32) | **−10 / −15** (03:10; was +25/−8 → lift-off drift to its right; −12 → −15 after 030823) | 0 | weakest: wobbles (tilt sd 5× D1), varying lean; suspect props/motors; most falls |
| D4 | **4** (was 0, tag replaced 2026-12-02) | 10.10.60.8 | 2c:f4:32:51:a9:69 | **1632 + 220** (06:5x: fit +20 margin; 065326 hopped at 1612 → IDENTITY_MISMATCH) / 1612 + 220 (05:5x after ONE motor replaced: base fit of 2 new-motor solo hovers 054331/054451, sd 7; old 1650 ran +33…+43 over need → bobbing, ALTITUDE_DEFICIT 053222; 054146 hand-pushed, never fit it) | **+3 / 0** (ctune, was +10: −12…−15 extra roll every flight) | −90 | **2026-12-03 diag (24 runs): sudden THRUST LOSS + tilt 11–19° while throttle +80…+90 over line, link fine → fall (041732 3.79 V, 052522 3.88 V; same as 031252/170915) + link silent 1.3 s at motor spin-up (060303) = power/motor/connector fault; link glitch rate, cap use and steady hover NOT worse than others** → check motors (esp. the replaced one), props, battery lead/connector before tuning; **14:5x like marker 3**: ~+22 above the steady-hover need at 4.0 V (need ~1637; old 1605 + 267 was +3, −9 at 4.1); slope from 3 flights only; boost OFF since 14h (was 40); 15° flip + fall at 1 m (031252) and AGAIN 170915 (−16° in 0.4 s, 0.6 m → floor, sticks opposing, 3.85 V; tilt sd 4.6° in ACQUIRE vs m2 1.3°): check props/motors; 193336 (3.92 V): line +42…+46 over need (fit 1594 + 177, 6 flights) → leapt to 1.06 m in 1.7 s, hung 0.9–1.0 m for 10 s, bobs most (sd 7.8 cm); proposed ~1616 + 177 (not applied) |
All drone values live in `hardware.yaml` only. Refit with `./fit_throttle.sh --marker N --last 6`
(add `--write`; it backs up and edits hardware.yaml).

## Key settings (`src/swarm_v4/config/mission.yaml`; history notes below mention the old file names)
- **Tunables in YAML (2026-12-04, tag mvyaml, branch temp):** executive gates/time limits = mission.yaml `mission_timing` (takeoff_identity,
  takeoff_timeout, takeoff_altitude_band_m, settle, settle_timeout, transition, camera_view_buffer_frac); controller input ages = `controller_timing`;
  preflight max_sigma / ground_tol / timeout / controller_max_sigma = `preflight`; hardware.yaml `link.heading_max_age_s`,
  `rc.per_rad`, `rc.per_mps2_thrust`, `rc.throttle.fallback_below_hover_counts`. Camera ages: hardware.yaml `camera.max_age_s_d455` 0.35 /
  `max_age_s_browser` 0.18 / `ready_max_age_s` 0.35 (reverted, then re-applied on request 2026-12-04, tag camagain; local only, not pushed). Defaults = the old literals (node parameters
  verified identical). Launch args preflight_* / controller_max_sigma_m / rc_per_* default '' = YAML. Executive + supervisor log `effective ...` lines at
  start-up; launch prints EFFECTIVE VALUES. The simulation executive (mission/executive.py) reads only the identical keys (settle gate, settle_timeout.min_since_takeoff_s,
  takeoff_timeout.base_s, camera_view_buffer_frac); its own band 0.10 / identity defaults / simpler timeouts stay. `pytest tests` collects 0 (viz importorskip) → list the folders.
- **Phase sync ON** (mission.yaml `wave.phase_sync: true`, key added 2026-12-04, tag phasesyncoff). Flown OFF 23:31–23:39 (4 circles): user saw a
  much uglier, random wave → back ON 2026-12-04 (tag phasesyncon). With it on, a lagging drone holds the others back only ~45 ms (≈ 1 cm).
- Arena 3×3 m (4×4 tried 2026-12-05 01:4x, back on request, tag arena3). **Fixed fence: x/y ±1.50 m** (controller, supervisor area, planner `inside()`; `params.ARENA_FENCE_XY_INSET_M
  = 0`), never shrunk by sigma (core.py no longer subtracts 3σ). z unchanged: 0.42…2.00 controller/planner, −0.10…2.02
  supervisor (`max_height_m: 2.22`). Supervisor lands a drone > 0.10 m outside (±1.60), disarms > 0.80 m (±2.30);
  controller drops it > 0.15 m outside (±1.65). Preflight start area = arena edge − `preflight.start_inset_x_m / _y_m`
  (`params.start_area`, 0…0.60, default 0.30 → ±1.20 here; linex + circle files x 0.0 / y 0.30 → ±1.50 / ±1.20; the limits are in the PREFLIGHT_GROUND_GEOFENCE reason).
  Optional `geofence.half_x_m / half_y_m` (0.5…5.0, needs `arena`) sets the x/y flight limits of planner/controller/supervisor; absent = arena edge. z always from `arena`. Formation slots stay inset (0.32 m).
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
  **Hover-line voltage smoothing in YAML (2026-12-05, tag slowalpha):** hardware.yaml `telemetry.line_v_slow_alpha` 0.017 (per 20 Hz bridge tick ≈ 3 s; was the constant
  `LineVoltage.SLOW_ALPHA`), plus `liftoff_v_jump_per_cell` 0.05 / `post_arm_fast_s` 6 / `post_arm_tau_s` 0.5 now written in the file. Values unchanged.
  **Low-pack offset** (2026-12-02, bridge `LowPackOffset`, hardware `drones.Dn.low_pack_below_v/_counts/_counts_per_volt`, default off;
  ON for marker 3 only: 3.85 / 45 / 170): resting per-cell reading just before arming below the threshold → constant extra throttle for
  the whole flight (latched at arming, no fade, reset on disarm); telemetry `low_pack_counts`, included in `hover_throttle_eff`. Untested in flight.
  **Full-pack offset** (bridge, `full_pack_counts`): **default 0 since 2026-12-02 23:3x (tag liftfix)** — it gave +20 all flight only
  to packs ≥ 4.10 V, so 3.95–4.06 V packs lifted with −20 less (m3/m4 stuck at 0.1–0.3 m, 231252/232151) and full packs leapt.
  **Floor assist** (tag liftfix, controller `floor_assist_rc`, params `takeoff.floor_assist_rc: 20` in d1_1m/linex/circle): +20 per drone
  while it has never been above 0.20 m (TAKEOFF/SETTLE/HOLD), ramped out over 0.5 s once above (latched; LAND re-arms) and NOT
  moved into the integrator → every pack 3.8–4.15 V gets the old full-pack lift-off, the climb keeps base_offset −20 (overshoot guard:
  23:09 full packs leapt to 1.18–1.25 m at 0.4–0.5 m/s with +20 all the way). Status `/swarm/control_status` → `floor_assist_rc`. Untested in flight.
  **lift4 (2026-12-03 23:4x, on request, mission.yaml `takeoff:`; Config defaults off; UNTESTED in flight):**
  (1) `floor_push_max_rc 80` / `floor_push_rate_rc_s 40`: drone < 0.15 m with its ramp ≥ 0.15 m above it for 0.5 s (TAKEOFF/SETTLE) gets +40/s up to +80,
  faded in 0.5 s once ≥ 0.15 m, not in the integrator, re-lift push counted against it (max 80 together); a normal lift-off never gets it. Status `floor_push_rc`.
  (2) `floor_assist_rearm_below_m 0.10`: floor assist back on after a fall-back below 0.10 m. (3) `ground_effect_fold: true`: climbing out of the zone moves the
  table change (−30 → 0) out of POSITIVE height trim (never below 0; given back on sinking back). (4) `full_down_windup_above_m 0.05`: > 5 cm above target
  AND climbing → integrator winds down at full rate (else ¼ as before). Toy 1-D model: D3-like floor +50/air 0 → lift 4.3 → 3.4 s, peak 1.44 → 1.09 m;
  floor +50/air −20: 1.76 → 1.35 m; normal drone unchanged (0.9 s, 1.12 m); steady +25: 1.03 → 1.10 m. Undo: `./tools/revert_backup.sh lift4_234510 --apply` + rebuild.
  **Flown 2026-12-04 00:00–00:17 (8 runs):** every drone left the floor in 0.53–0.86 s in every run (D3 5/5, was stuck 4–5 s in 5/8); take-off/SETTLE peaks 0.90–1.23 m
  (was up to 1.27–2.0 m). None of the 6 failures was a take-off problem: 000004 D3 solo lost thrust at 0.98 m (tilt −11/−9° → −33/−26°, firmware disarm, 3.99 V);
  000550 D4 (3.87 V) sank to the floor 3× (27, 41, 46.9 s) at +70…+106 over its line with ±13° tilt → GEOFENCE; 000955 D3 (3.82 V) lagged the wave ~half a cycle →
  ALTITUDE_DEFICIT 0.22 m; 001516 marker 2 tag lost on the floor at arming (DEGRADED already before) → PERCEPTION_LOST; 001643 (full packs, circle) RC link drops at
  16.4 / 31.8 / 47.1 / 62.5 s = the 15.36 s AP cycle, 3rd one D3 down 1.02 s → RC_LINK_LOSS_PERSISTS; 000258 marker 4 never connected; 000856 D3 armed during ACC cal.
  **Per-drone floor assist (2026-12-05 02:1x, tag d3assist, on request; untested in flight):** hardware.yaml `drones.Dn.floor_assist_rc` / `floor_assist_until_m`
  (None = global +20 until 0.20 m; ranges 0–80 / 0.10–0.60). **D3 (marker 3): +40 until 0.40 m** (solo 020200/021056 hopped to 0.21 m, fell back to 0.10–0.17 m).
  Launch → controller param `floor_assist_per_drone_json` (follows the marker through `drones:=` renumbering; logged `per-drone floor assist: ...`). D3 line kept
  1660 + 360 (fit of 9 flights 1641 + 353 → line = need +20 = intended margin). Undo: `./tools/revert_backup.sh d3assist_021427 --apply` + rebuild.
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
- **Flights 2026-12-04 21:0x–21:1x (pushA + fence2, axes turned):** 210025 line COMPLETED (D3 5.6 / D4 6.5 / D1 7.7 / D2 7.8 cm, take-off 16.7 s); 211151 line
  (full packs) D3 ALTITUDE_DEFICIT at 53 s: D3 raw V jumped +0.157 V in one step mid-air (3.94 → 4.09) while it lost thrust (sank 1.01 → 0.67 m at +30 over line)
  → suspect D3's new motor/ESC/connector; line then dropped 33 counts (proposed: ignore in-flight voltage rises > 0.05 V). 211400 CIRCLE COMPLETED, 35.6 s wave:
  D1 8.0 / D4 8.8 / D3 10.2 / D2 11.4 cm 3D RMS, wave 71–82 %, 3.4–5.2 cm behind (0.19–0.29 s), radius within 1.4 cm. **Landing weakness (firmware style):**
  D4 got the ramp-start kick (−120 counts at LAND start), fell 1.07 → floor in ~1.5 s while its target paused at 0.49 m (landing column wait) →
  TRACKING_DIVERGES + camera ESTIMATE_JUMP on the floor → open-loop disarm after 7 s. Proposed (not applied): no accel kick at ramp start, keep the
  target within 0.12 m of the drone during column pauses.
- **Take-off floor push through the ground-effect band (2026-12-04 20:5x, tag pushA, on request):** mission.yaml `takeoff.floor_push_below_m` 0.15 → **0.45**,
  `floor_push_delay_s` 0.5 → **0.3** (new params keys; code defaults unchanged). Logs 192548/204349: lift-off fine (0.7–1.1 s) but slow drones hung at 0.15–0.5 m
  for 5–8 s (base −20 + ground effect −5…−15, floor assist gone after 0.20 m, push only < 0.15 m). Push still only for a drone ≥ 0.15 m behind its climb, ≤ +80
  incl. re-lift, fades 0.5 s, not in the integrator. Toy model: 0.5 m reached 0.5–1.8 s sooner, 0.85 m only sometimes faster, peaks unchanged. Untested in flight.
- **Landing = Pluto firmware LAND logic on the camera (2026-12-04, tag fwland, ALL landings: mission end, supervisor fault lands, operator land):**
  mission.yaml `landing.style: firmware`: constant descent **0.50 m/s** (firmware 0.75) ramped in at 1.5 m/s², no slow-down near the floor; from 2 s
  into LAND → disarm at once when camera vz > −0.08 m/s AND camera z < 0.15 m (firmware has no height check); 30 s in LAND → disarm. Firmware MSP LAND
  is NOT sent (baro unreliable; `deadman.use_land_command` stays false). Old height profile = `style: profile`; **`firmware` is also the CODE default since 2026-12-04 (tag fwdefault)**, so the simulator lands this way too.
  `kill.sh` / operator kill untouched. Source of the firmware logic: DronaAviation/Magis command.cpp land(), altitudehold.cpp.
  **Flown live_20261204_192548 (first line along y after axisturn, packs 4.03–4.09 V): COMPLETED; all four disarmed by the firmware rule 3.1–5.2 s after LAND
  (vz −0.06…0.00 at touchdown), no hopping.** Wave 3D RMS: D3 4.5 cm (100 % < 10 cm) / D4 7.5 / D1 8.9 / D2 21.3 (marker 1 at y +1.1 sank to 0.68 m vs ref 1.15
  at 48–51 s with throttle +31…+69 over its line = its known thrust dips; wave 35 %).
  **193119 (line) + 193323 (circle), packs 3.90–4.02 V, never reached WAVE:** 193119: D3 (m3, new motor) ran −46…−66 under its line, climbed to 1.66 m
  (refs re-based up with it) and drifted −y into D1 (0.485 m → ACTUAL_SEPARATION_EMERGENCY), then out of view → PERCEPTION_LOST. 193323: D1 (m2) fell
  1.03 → 0.29 m in 1 s at 32.5 s with 12–15° tilt and throttle +69/+80 (link fine, 3.90 V) → floor GEOFENCE → land: cause not visible in the logs (motor/
  prop/connector/pack). Read-only fits (3 flights): m3 needs 1613 + 360 (−46 vs line, sd 9) → retune; m1 1630 + 270 (+8, sd 18, scatter = thrust dips);
  m2 +4, m4 −7 → fine.
- Failsafe: `batt_land_v 3.50`, `batt_warn_v 3.60` (too low — see open issues).
- **ALTITUDE_DEFICIT (supervisor.py, tag altdef 2026-12-04):** > 0.15 m below its reference for 1.5 s → LAND, but now only counted while the drone is short of thrust
  (commanded az ≥ 0.80 m/s² or vz < 0.05 m/s; without a controller command: always); timer drains 1× (was 0.5×, leaky) and clears within 0.08 m. 003100 (D3 lagging
  a wave crest while climbing, az −0.1…−0.6) would not have landed. Untested in flight. Undo: `./tools/revert_backup.sh altdef_003755 --apply` + rebuild.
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
  2–4 s of arming. Tracker raw logs: `logs/aruco_swarm_raw_*.log` (rotating `.1`, `.2`).

## Open issues (update as they change)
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
   05:07 on it; 070003 m1 at −1.1 s) → laptop Wi-Fi power save is NOT the cause; it is on the AP's wireless side.
   **20:0x ping test (2nd machine, WIRED enp2s0 .15, 50 Hz, 9 min, only m4 connected, idle):** router .1 and AP .11 (MAC e4:d1:24:f3:0e:ff) 0 lost, max 0.9 / 3.8 ms;
   m4 0 lost but 52–105 ms stall in 33 of 37 cycles of 15.36 s (85 of 86 replies > 20 ms on the cycle). Campus Wi-Fi (other Arista AP, NO drones) shows the
   same period, 132–163 ms → not Linux, cable or drones; most likely AP **off-channel background scanning** (CV-CUE Device Settings). Not confirmed until it is turned
   off and retested. **Phone test (same evening, phone .12 on the drone network, 5 min; m2/m3/m4 also powered, so not drone-free):** phone stalls 142–239 ms in 20 of 20
   cycles, m4 52–74 ms in 16 of 20, at the SAME instants; AP .11 wired max 4.4 ms → non-drone clients are hit too. Stalls only delay packets ~60 ms idle; the 0.3–1.3 s in-flight drops are longer and not yet explained by this alone.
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
22. **SETTLE gate too tight for 4 drones** (live_20261204_010101, circle, packs 4.04–4.10 V): SETTLE → PLAN needs ALL drones within 0.13 m (3-D) of home at
   hover and < 0.14 m/s for 0.5 s together (executive node, hard-coded). D1/D4/D3 bobbed ±0.1–0.25 m in z (D1 xy up to 0.19, tilt sd 1.8°) → all four inside together
   7 % of the time, longest 0.4 s → SETTLE_TIMEOUT after 27 s (no fault, no drone problem). Earlier runs passed SETTLE in 1.8–6.3 s. Proposed, not applied: gate
   0.20 m / 0.20 m/s (like the circle wave gate) or go to PLAN after ~8 s if all are within 0.25 m.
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
21. **Synchronous resume freezes the executive → false 'state stale' → TOO_MANY_RESUMES** (live_20261204_005429, circle, full packs 4.15–4.19 V): after a
   speed-limit hold (issue 17) `resume()` runs `planner.resume_after_hold` synchronously; the replan blocked the executive 1.28 s / 2.70 s (mission_status
   silent), and its first tick afterwards fed 1.0 / 2.4 s old states → planner `D1 state stale/future: 1.019s / 2.441s` (D1 = first id checked, not its fault)
   → hold → resume → land. Proposed, not applied: re-read fresh states / skip a planner step until states are < 0.15 s old after a resume (or plan the resume
   in the worker thread like the other plans); plus issue 17 (circle max_speed 0.40 or rotation 28 s) to remove the trigger.
23. **First COMPLETED 4-drone circle + 30 s wave with mission.yaml (live_20261204_012756, branch temp, rotation 28 s, packs 4.15–4.20 V):** no holds, no faults.
   WAVE accuracy vs the recorded reference: 3D RMS D3 7.1 / D4 8.4 / D2 9.2 / D1 11.0 cm (max 13–27 cm), within 10 cm 61–88 %; z RMS 5.6–8.0 cm, wave amplitude
   67–82 % of 0.20 m (most of the z error); xy RMS 4.1–7.6 cm = 2–5 cm BEHIND on the rotation (0.11–0.26 s) + 2.5–5 cm wobble; radius within 2 cm. (051649 circle: wave 40–73 %, z RMS 9–11.)
24. **live_20261204_033525 (4-drone circle, packs 3.90–3.96 V): D3 flew away upward → PERCEPTION_LOST → SWARM_LAND.** D3 ran 60–110 counts UNDER its line (1660 + 360
   = 1766 at 3.83 V) and still sat 0.15–0.20 m above its reference, climbing at 0.2 m/s → its line is now far too high at low V (repaired D3 needs ~1700 there);
   lost by the camera at ~1.5 m, blind fallback kept climbing (est. 2.14 m). Read-only refit (6 flights): 1693 + 50, sd 36 (erratic). Proposed, not applied: go back to
   1649 + 290 or flatter. Also: speed-limit holds (D2 0.352) STILL happen with rotation 28 s, both exactly 4.4 s after WAVE start (ramp transient, not steady
   speed) → **APPLIED 03:4x (tag vmax40, local only): flight.max_speed_mps 0.35 → 0.40** (planner velocity_max + controller max_vel; untested in flight). Wave accuracy: D1 7.8 / D4 8.5 / D3 11.0 / D2 13.0 cm 3D RMS.
   **User: D3's motor was replaced just before 033525** → that flight is the FIRST on the new motor; more thrust per count explains the line being too high.
   Refit D3 only from flights after the swap (solo hover first), not from older ones.
17. **[FIXED 2026-12-04 tag rot28: mission.yaml `rotation.period_s` 24 → 28 s, nominal peak 0.306 → 0.283 m/s vs limit 0.35; untested in flight] Circle + 0.20 m wave over the planner speed limit** (060528) and again 062052 (m1 v 0.352 at 27.5 s → hold → RECOVERY, run stopped by the user): rotation 24 s at r 0.85 = 0.22 m/s + wave peak vz 0.21 m/s (A 0.20, 6 s)
   = 0.31 m/s nominal; the phase catch-up pushed D3 to 0.351 > `flight.max_speed_mps 0.35` → PLANNER_FAULT_HOLD in WAVE → resume → m3 (3.88 V)
   ALTITUDE_DEFICIT → land. Came with wave20 (A 0.15 gave 0.27). Proposed, not applied: circle file `max_speed_mps` 0.40 or `rotation.period_s` 28.
19. **212359 (2026-12-03, PC kridega, linex file with arena/geofence split, full packs 4.15–4.19 V): 4-drone LINE + WAVE 18 s COMPLETED**, marker 4 included; 4 min later
   its I2C errors were 12 and steady → the 210236 refusal was cleared by a power cycle (cause unknown, recheck the count if it refuses again).
   **Give launch commands with `dry_run:=false` LAST** (a pasted command that gets split then stays a dry run) and hardware_config via `SWARM_HARDWARE_CONFIG`.
18. **Marker 4 refused to arm** (live_20261203_210236, 4-drone linex, 3.84 V): `ARM_REJECTED_BY_FIRMWARE` 2 s after the ARM request → never rose →
   IDENTITY_MISMATCH ['D4'] 21.1 s → LAND of all (m2/m1/m3 had taken off). Its roll/pitch were frozen at exactly +0.30/0.00 from connect to 23.9 s (ACC_CAL
   'DONE' is judged on that frozen value → false pass), MSP replies 26/s vs 61–65 (RTT 62 vs 23 ms). Read-only MSP_STATUS afterwards: **I2C errors 36563 vs 10–25
   on the others** → sensor bus/IMU fault on that board (wiring, crash damage, board); fix/inspect or fly without it. Proposed, not applied: preflight check on
   I2C error count and on a frozen attitude; land/abort at once on ARM_REJECTED instead of after 15 s.
20. **Marker 3 gets weaker from flight to flight** (3 LINE + WAVE flights, 2026-12-03 evening): steady throttle vs its line (1649 + 290) −7 (210633, 3.82 V) → +21 (212359, 4.09 V)
   → +51 (213417, 3.97 V); 00:03 the same day −28. The others stayed within −26…+6 in WAVE. 213417: az mean +0.72 of the 1.0 cap, 23 % of WAVE (40 % of SETTLE) near it, wave lag
   +0.20 s (others −0.07…+0.01), 0.9 m only after 24 s (others 3–7 s) → TAKEOFF 25 s. Amplitude still 88 %. Fit residual sd 24 (others 8–12) → not a line error: D3's
   props/motors or its pack (the last two flights probably used one pack). Yaw stick + in 3/3 and at the +70 limit 35 / 50 / 100 % of WAVE (others vary in sign).
   **215221, after the user swapped D3's props and battery (packs 3.86–3.91 V at rest): no better, +48 in WAVE** at 3.82 V (same voltage as 210633, when it needed −6), 19 % near the cap,
   > 0.15 m only after 4.8 s, 72 % amplitude, trough 0.77 m; mission COMPLETED. Yaw stick no longer at the limit (100 % → 0 %). → motors / wiring / weight now more likely than
   props or pack. Marker 1 also up to +22 (was −11…−2): unknown whether it got D3's old pack.
   Proposed, not applied: swap packs / new props and repeat first; only then refit (the tool's 1693 + 168 is a mix of states); line raised on request to 1660 + 360 (tag m3line).
   **223418 (full packs 4.15–4.18 V, cleaned-up configs, `drones:=4`, mission.yaml): 4-drone LINE + WAVE COMPLETED in 51 s, no in-flight faults; D3 no longer weak:** −12 counts vs the new line in WAVE
   (= +4 vs the OLD line at 4.04 V → it needed much less than in 213417 / 215221), 0 % near the cap, lag +0.04 s, amplitude 84 % (best of the four), z RMS 3.4 cm. But it overshot
   to 1.27 m (ACQUIRE z error +14 cm, throttle up to −33 under the line) and sagged most again (0.12 V). One full-pack flight only: recheck at 3.9 V before changing the line.
   **224318 first real CIRCLE with mission.yaml (4 drones, packs 4.04–4.07 V, starts on the circle r 0.88–0.92): WAVE 6.5 s, then D3 ALTITUDE_DEFICIT 0.33 m → SWARM_LAND.** Not a thrust limit
   (throttle max +50, cap +75), camera, link or speed limit: D3 bobbed 0.72 → 1.43 → 0.93 → 1.31 → 0.69 m at constant battery. Needed throttle vs its line: mean −3 (line right) but sd 16
   (others 6–8; D3 in the line flight 223418: −8 ± 10) → its thrust varies by itself: motor/ESC/prop mount/connector. Do not retune the line for this.
   **225003 after the user fixed D3 (what was changed is not known): solo hover 40 s at 1.0 m COMPLETED, z 0.91–1.13, needed throttle +15 ± 7 vs the 1660 + 360 line (others ± 6–8) → steady now.**
   It still needs more throttle than the others at equal voltage (3.96 V): 1697–1749 in 7 flights (solo 1732), others 1643–1688; battery drain about the same as the others → less thrust per count
   (motors / ESCs / prop type) more likely than weight. Keep the 1660 + 360 line. Yaw-stick hint is weak: in 224318 D3's yaw stick had the opposite sign.
   **225517 circle (D3 on a fresh 4.15 V pack, others 3.95): D3 fell back to the floor at lift-off (15.5 s), hung at 0.35–0.45 m for 6 s at +16…+43 over its line, then kept climbing
   at 0.35 m/s to ~2.0 m WITH throttle 37–52 under its line → out of the camera view → PERCEPTION_LOST → SWARM_LAND before the wave.** Needed throttle +14 ± 23 (others ± 7–11).
   Thrust per count jumps ~90 counts within 10 s at constant battery = erratic motor/ESC/power, not tuning. Recommended: D3 grounded (fly drones:=m2,m1,m4) until repaired.
   **Why stuck then overshoot (8 flights 2026-12-03 21:06–22:55):** D3 sat on the floor 3.8–5.4 s in 5 of 8 flights (others ~1.1 s; m1/m2 3 times in 29). Level and not sliding
   (tilt ≤ 3.9°, ≤ 5 cm on the stuck flights) → not a late motor or skid: plain thrust shortfall. Take-off feed on the floor = line −20 (base_offset) −30 (ground effect) +20
   (floor assist) ≈ line −30; the rest must come from the height integrator, which winds up only ~7 counts/s → 4–5 s for a drone that needs line +5…+50 at that moment. Floor
   assist is latched off after the first 0.20 m (a hop that falls back loses it). Once free, the wound integrator (+40…60) unwinds only at ¼ rate in TAKEOFF / first 6 s of SETTLE →
   overshoot when D3 happens to need less in the air (223418 1.27 m, 225517 2.03 m); no overshoot when it stayed weak (212359/213417/215221). **APPLIED 23:4x (tag lift4): see Key settings "lift4".**
   **Flaw pattern (all 33 logs on PC kridega, 10 marker-3 flights, steady air):** vs the other three markers D3 (1) drifts in heading −0.8°/s in 8/10 flights although its yaw
   stick is +52 median and at the +70 limit 38 % of the time (others: drift ~0, yaw stick −37…+13, at the limit 0–8 %); (2) holds a lean of −1.2° roll / −1.2° pitch in hover (others
   within ±0.15, m4 roll −0.7) plus roll/pitch stick −10/−6 beyond its trims −10/−15 → one corner; (3) needs ~40 counts more throttle (1702 at 3.96 V vs 1659–1667); (4) wobbles more (0.82° vs
   0.56–0.64°). Response direction is right (rotation −2°), so heading / marker offset are fine; lift-off slide not distinctive. With equal motors this fits thrust that is not straight:
   a bent / twisted motor mount or arm, a motor not seated square, or a mismatched / wrong-way prop. Constant full yaw also costs motor headroom. 224318: yaw signs reversed (+0.84°/s, stick −37).
   **PID terms rebuilt from the log (z, mission.yaml gains, 223418 + 225517):** battery flat 4.12–4.20 V → not sag. While stuck, P is small (TAKEOFF caps the velocity target at
   ramp + 0.15 m/s → +0.2…0.45 m/s²) and the I term builds to +0.5…0.78 m/s² (clamp 0.8 = 60 counts; az never at its +1.0 cap, so anti-windup never fired) → I is what lifts it.
   It had to cancel the take-off feed-forward too (−20 base, −30 ground effect, floor assist latched off). Climbing out of the 0.1–0.4 m zone removes the −30 ground-effect term
   (NOT moved into the integrator, unlike base_offset) while I unwinds at ¼ rate (TAKEOFF + 6 s SETTLE) → az stayed +0.2…+0.57 with D3 6–28 cm ABOVE target → overshoot.
   D term (kd 0.4 on measured accel) was ±0.1–0.2 m/s² and acted as designed; it is not the brake here. 225517 27 s+: climbing 0.35 m/s at az −0.37 = thrust jump of the plant on top.
   → fixed by tag lift4 (see Key settings, untested in flight).
25. **Flights 2026-12-05 18:50–19:04 (4 drones, none completed):** 185025 line: WAVE 22 s, then D3 (3.78 V) battery reading jumped +0.13 V mid-air
   (3.777 → 3.908) → hover line fell 38 counts in ~3 s while its integrator was still at −50 → sank 0.25 m → ALTITUDE_DEFICIT (same as 211151 → in-flight
   V-rise filter still proposed); D4 landing fell 0.98 → floor in 1.5 s while its target waited at 0.39 m (landing column) → TRACKING_DIVERGES. 190100 circle:
   D3 overshot to 1.2–1.4 m (−50…−67 under its line) at x −0.85…−0.98 → out of the camera's x view → PERCEPTION_LOST in TAKEOFF (circle r 0.85 along x sits at
   the x view edge). 190210 circle: RC link holds at t 14.0 / 29.4 / 44.7 / 60.1 s (= the 15.36 s AP cycle, 0.3–1.0 s each, 1–2 drones) + D3 sank 0.45 m below
   ref at 58.5 s with throttle +43…+74 (thrust dip) → REPLAN_REQUIRED → TOO_MANY_RESUMES → land; D4 ran +30…+75 over its line (line ~40 low at 4.0 V).
7. 0.45 m spacing would need planner separation changes (formula floor, sigma factor); planner separation lowered to 0.40
   on 2026-12-02 (spacing still 0.75). Offline sim `mission/executive.py` now takes `image_size` and `floor_tags` for the real D455 setup.
