# Inter IIT swarm — integrated ROS 2 simulation workspace

**SIMULATION-ONLY. NO REAL DRONE COMMAND BRIDGE OR ARMING.**

## Ubuntu 22.04 / ROS 2 Humble setup

Install ROS 2 Humble first using the official ROS instructions. Then, from this workspace root:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep python3-numpy python3-scipy python3-opencv python3-pip ros-humble-rviz2 ros-humble-rqt-image-view
sudo rosdep init 2>/dev/null || true
rosdep update
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install --user pybullet
colcon build --symlink-install
source install/setup.bash
```

Each new terminal must source ROS and this workspace before using `ros2 launch`:

```bash
cd /home/luffy/ros2_integrated
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## Recommended 10-drone realism run

The default realism profile now includes 40±15 ms link delay, 0.5% packet loss, 3% mass mismatch, 10 RC hover bias,
10% slower motors, 0.06 m reported barometer uncertainty, 0.28/-0.24 m/s steady wind, and 0.04 m/s OU gusts.
These values are simulation assumptions, not measured Pluto parameters. The explicit command below makes the run
reproducible even if defaults change later. Keep every trailing `\` as the final character on its line.

```bash
ROS_DOMAIN_ID=92 ros2 launch swarm_integration v4_mission.launch.py \
  drones:=10 task:=circle seed:=101 gui:=true physics_engine:=pybullet \
  controller_profile:=baseline_pid dob_mode:=full filter_type:=hybrid-warmup \
  transition_planner:=cbs wave_seconds:=20.0 wave_period_s:=4.0 \
  wave_amplitude_m:=0.2 circle_radius_m:=1.0 orbit_period_s:=9.666438934 \
  real_time_factor:=1.0 camera_latency_s:=0.055 vision_pacing:=true \
  show_paths:=true trail_len:=300 compute_deadline_s:=0.08 \
  log_dir:=/home/luffy/swarm_sim_logs/merged_run rviz:=true path_markers:=true \
  link_delay_s:=0.04 link_jitter_s:=0.015 link_loss_prob:=0.005 \
  mass_scale:=1.03 motor_tau_scale:=1.10 hover_rc_bias:=10.0 \
  baro_report_sigma_m:=0.06 wind_x:=0.28 wind_y:=-0.24 gust_sd_mps:=0.04
```

Check the values received by the running plant:

```bash
ROS_DOMAIN_ID=92 ros2 param get /simulation/plant wind_x
ROS_DOMAIN_ID=92 ros2 param get /simulation/plant wind_y
ROS_DOMAIN_ID=92 ros2 param get /simulation/plant gust_sd_mps
```

## NEW: v4 full mission pipeline (from `InterIIT_Swarm_Standalone_Python_Corrected_v4`)

Ground start → simulated overhead RGB-D camera → ArUco + depth perception with an *estimated* (self-calibrated)
camera → GCS fusion → mission executive (preflight, staggered takeoff with identity check, Hungarian/A* planning,
travelling wave, formation transitions, landing) → independent FaultSupervisor → cascaded PID with tiered safety
gate → delayed RC link → 6-DoF plant. Details: [docs/V4_INTEGRATION.md](docs/V4_INTEGRATION.md).

```bash
cd ~/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated
./run_v4_mission.sh                         # 4 drones, circle, seed 3, PyBullet 3-D window
./run_v4_mission.sh 6 both 10 1 true rviz:=true image_view:=true   # 6 drones circle->line + RViz + camera overlay
./run_v4_mission.sh 4 circle 6 3 false hide_camera:=true           # anti-leak test: must be PREFLIGHT_REJECTED
# pure-Python v4 (no ROS nodes), identical to the zip's run.py:
ros2 run swarm_integration v4_standalone --mode mission --drones 4 --task circle --seed 3 --seconds 60
```

The legacy pipeline below (`run_simulation.sh`, `simulation.launch.py`) is still available and now uses the v4
planner and controller libraries.

This workspace combines the user's three uploaded algorithms:

- **GCS Z Estimation Standalone V3**: unchanged `swarm_state_layer` filter/SwarmFusion, wrapped in `estimator_node`.
- **Swarm Planner V2.1 Corrected**: unchanged `swarm_planner` reference generator, wrapped in `planner_node`.
- **InterIIT Cascaded PID ROS2 V2.1 Reviewed**: original `swarm_cascaded_controller` package, unchanged. It publishes **RC candidates only**.

The new `swarm_integration` package supplies a synthetic camera/barometer/heading and toy RC-inversion point-mass plant, plus metrics/RViz markers. There is no Gazebo model or calibrated Pluto dynamics in this ZIP.

## Recommended platform
Ubuntu 24.04 + **ROS 2 Jazzy**; Python3, NumPy, SciPy, colcon. ROS installation: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html . Avoid mixing a pip virtualenv with apt-managed ROS Python unless you know the ABI constraints.

## Fast launch (ROS 2 already installed)

```bash
cd InterIIT_Swarm_ROS2_Integrated
source /opt/ros/jazzy/setup.bash
sudo apt install -y python3-numpy python3-scipy python3-pytest python3-colcon-common-extensions
colcon build --symlink-install
source install/setup.bash
ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle
```

Next terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/PATH_TO/InterIIT_Swarm_ROS2_Integrated/install/setup.bash
ros2 topic echo /swarm/metrics
ros2 topic echo /swarm/control_status
ros2 topic hz /swarm/desired_trajectory
```

Change `drones:=7` or `drones:=10` and `task:=line` to test others. `wave_seconds:=8.0` requests a smooth wave stop after eight seconds in WAVE. `wave_seconds:=0.0` runs continuously.

RViz: `rviz2`; set **Fixed Frame** = `map`, Add -> By topic -> `/swarm/markers` (**MarkerArray**). Solid spheres = actual synthetic drone positions; smaller translucent spheres = requested planner targets.

After `COMPLETE` request another mission:

```bash
ros2 service call /swarm/request_line std_srvs/srv/Trigger "{}"
ros2 service call /swarm/request_circle std_srvs/srv/Trigger "{}"
```

A wave can be stopped immediately with `ros2 service call /swarm/stop_wave std_srvs/srv/Trigger "{}"`.

Camera dropout fault injection:

```bash
ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle dropout_start:=10.0
```

Dropout occurs 10 seconds after plant startup and lasts 2 seconds; reference generation should block on stale localization and the PID stop publishing new RC candidates. **The synthetic plant's command timeout results in an ideal hover; real drones would require their own independently verified failsafe.**

## Before installing ROS 2: pure Python full-loop check

Run from the workspace root (Linux):

```bash
export PYTHONPATH="$PWD/src/swarm_integration:$PWD/src/swarm_cascaded_controller"
python3 -m swarm_integration.offline_bench --drones 4 --task circle --seconds 9
python3 -m swarm_integration.offline_bench --drones 10 --task line --seconds 23
python3 -m pytest -q src/swarm_integration/tests
```

The offline harness uses **all three actual algorithms** and simulates RC preview quantization + first-order acceleration response. The offline harness and the ROS nodes are separate harnesses; only the Python harness was executable in the packaging environment.

## Documentation

- [TEAMMATE_HANDOFF.md](docs/TEAMMATE_HANDOFF.md) — exact steps to give the ROS teammate, what to learn, launch checks, Gazebo replacement plan.
- [TOPICS_AND_FRAMES.md](docs/TOPICS_AND_FRAMES.md) — precise ROS message contracts, frames, timestamps, field semantics, frequencies.
- [INTEGRATION_AUDIT.md](docs/INTEGRATION_AUDIT.md) — assumptions, risks, limits, what is not done.
- [VERIFICATION.md](docs/VERIFICATION.md) — tests actually executed and their results.
- `upstream_tests/` — the three original packages' unit tests retained for reference.

## Safety note

The use of the word `flight_ready` in the synthetic estimator health is **only a controller input quality gate** (sensor freshness, covariance and warm-up); it is NOT hardware authorization. The **actual actuator bridge is not supplied**. Never route `/swarm/rc_candidates` into a real Pluto without independently verified mapping, watchdogs, authority limits, operator kill, timing and hardware commissioning.

## Audited PyBullet contact backend and baseline controller profiles

The merged v4 pipeline supports ROS 2 Humble and Jazzy. PyBullet is the default contact physics backend. The integrated motor mixer, motor lag, RC transport, RGB-D calibration, mission executive and independent safety supervisor remain in the pipeline. The analytic backend is selectable with `physics_engine:=rigid_body` for regression comparison.

The former PyBullet simulator's PID/DOB and Kalman/hybrid choices are available as sensor-only profiles. The imported filter clock, delayed altitude replay, zero-height ground convention and jittered publication timing are corrected. The viewer uses a separate PyBullet client from the physical world.

```bash
cd /home/luffy/ros2_integrated
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch swarm_integration v4_mission.launch.py \
  drones:=6 task:=circle seed:=101 gui:=true physics_engine:=pybullet \
  controller_profile:=baseline_pid dob_mode:=full filter_type:=hybrid-warmup \
  wave_seconds:=20.0 wave_period_s:=2.0 wave_amplitude_m:=0.2 circle_radius_m:=0.6 \
  orbit_period_s:=9.666438934 real_time_factor:=0.25 compute_deadline_s:=0.08
```

The integrated `circle` task includes rotation. The command above requests 0.65 rad/s orbital motion. It retains the integrated 0.9 m hover height and calibrated camera model. `gui:=false` runs headless.

### RGB-D clock pacing and live paths

The integrated plant now keeps `real_time_factor` as the only speed control and treats it as an upper bound. With `vision_pacing:=true` (default), `/clock` pauses briefly if an RGB-D frame approaches `camera_latency_s + vision_max_lag_s`. This prevents a slow host from turning image-processing wall time into false simulated sensor staleness. Pacing changes time advancement only; camera measurements and ground truth are not fed into the dynamics or controller. `/swarm/plant_status` reports `achieved_real_time_factor`, `paced_steps_blocked`, pending/processed frames and stale-frame drops.

The PyBullet viewer draws bright actual trails, darker desired trails and current target markers by default. Use `show_paths:=false` to hide them or `trail_len:=300` to retain a longer history. With `rviz:=true`, `/swarm/viz/paths` is enabled automatically; it can also be requested without RViz using `path_markers:=true`.

```bash
ros2 launch swarm_integration v4_mission.launch.py \
  drones:=4 task:=circle gui:=true real_time_factor:=1.0 \
  vision_pacing:=true show_paths:=true trail_len:=300
```

To reproduce the five-profile comparison, run `python3 tools/run_top5_baseline_profiles.py --workers 2 --out /home/luffy/new_merged_top5` after sourcing the workspace. Then run `python3 tools/verify_merged_campaign.py /home/luffy/new_merged_top5`. Each run records its command, full mission outcome, time-aligned wave RMS metrics, minimum separation and logs. Failed or partial missions are excluded from the completed-run ranking.

The audit, limitations, original startup failures and campaign results are in `/home/luffy/simulation_audit_20261111/COMPARISON.md`. Physical parameters remain provisional. The simulated accelerometer is world-frame, attitude-compensated linear acceleration with 0.10 m/s² noise. The current comparison exercises one seed and supplies evidence for that scenario.

## Grouped ROS node structure

The v4 launch places actual nodes in functional ROS namespaces:

```text
/rgbd          camera, perception
/gcs           estimator, mission
/controller    supervisor, cascaded_pid
/simulation    plant
/monitoring    metrics, logger
```

Restart the simulation after rebuilding and sourcing the workspace. In `rqt_graph`, select **Nodes only**, set **Namespaces** to **1**, then refresh. This displays each namespace as a large box containing its nodes. **Nodes/Topics (active)** adds topic details when needed.

For example, inspect the controller using `ros2 node info /controller/cascaded_pid`. The launch publishes and subscribes through the absolute sensor and control topics such as `/camera/rgbd/color/image_raw`, `/swarm/perception/detections`, and `/swarm/rc_candidates`.

## Automatic mission shutdown

After the mission reaches `DONE` (completion, completed fault landing, or preflight rejection), the executive saves its report and publishes the final status. It then exits, which shuts down the launch, simulation viewer, ROS nodes and camera workers. The logger writes `summary.txt` and `timeseries.csv` before exiting. `Ctrl+C` also follows the node cleanup paths.

## Flight dashboard

Every logged run writes a self-contained `dashboard.html` in its log folder when the logger shuts down. Open it in a web browser; it works offline and needs no dashboard server. It includes rotatable 3D planned/actual trajectories, tracking and fused estimation errors, axis errors, height and minimum swarm separation. Drone and phase selections apply to every panel, and selected samples can be exported as CSV. The default selection is the rotating-wave phase when available.

To generate a dashboard for an existing log folder, source the workspace and run:

```bash
ros2 run swarm_integration flight_dashboard /absolute/path/to/run_folder
xdg-open /absolute/path/to/run_folder/dashboard.html
```

The top mission WAVE scores come from `aligned_metrics.json` when available. Interactive plots and table values use the logger's approximately 10 Hz latest-value CSV samples, so those diagnostic RMS values can differ from the time-aligned mission scores. Fused estimation error includes the enabled sensors; it is not camera-only reprojection error. Missing samples are displayed as gaps. The dashboard only reads logs and does not alter the simulation or controller.

## Optional CBS formation transitions

Add `transition_planner:=cbs` to the v4 launch command to use conflict-based search for initial acquisition, recovery replanning and formation transitions. `transition_planner:=existing` retains the previous planner and remains the default. Wave choreography, estimation, controller and safety supervisor remain separate.

CBS searches for a minimum makespan on a finite 0.60 m planar roadmap with a bounded time horizon and bounded search nodes. It branches on conflicting time-indexed moves, including simultaneous crossing and downwash conflicts. After CBS, a bounded retiming and shortcut search tries earlier safe continuous motion; touching segments can be blended with nonzero waypoint speed. Each candidate is checked against motion limits and the existing trajectory-separation validator. If a shortcut or blend is unsafe, the validated discrete schedule is retained. The roadmap currently models the rectangular operating area and inter-drone separation; it does not model environmental obstacles. The search may reject a feasible continuous-space mission when its graph, horizon, conservative validator or node budget is insufficient. Retiming is a finite heuristic and does not guarantee the globally fastest continuous trajectory, or eliminate every stop. The discrete-graph cost does not guarantee globally optimal flight time, tracking safety, or real-hardware behaviour.

CBS conflict branching uses the same velocity/acceleration sampling margin as the final continuous validator. Borderline edges are therefore treated as CBS conflicts and replanned instead of being accepted by the discrete search and rejected only after planning.

When CBS finds a discrete candidate that fails continuous validation, the candidate is never executed. With RViz enabled it is drawn on `/swarm/viz/cbs_rejected`: conflicting drone routes are thick red lines and the other candidate routes are orange. The swarm holds for `cbs_debug_hold_s:=8.0` seconds before controlled landing, and the exact timed segments are saved as `cbs_rejected_candidate.json` in the run folder.

Example using the existing launch configuration:

```bash
ros2 launch swarm_integration v4_mission.launch.py \
  drones:=6 task:=circle seed:=101 gui:=true physics_engine:=pybullet \
  controller_profile:=baseline_pid dob_mode:=full filter_type:=hybrid-warmup \
  transition_planner:=cbs wave_seconds:=20.0 wave_period_s:=3.0 \
  wave_amplitude_m:=0.2 circle_radius_m:=0.6 orbit_period_s:=9.666438934 \
  real_time_factor:=1.0 compute_deadline_s:=0.08
```

Validation on 11 November 2026 is limited to seed 101 in headless simulation at requested real-time factor 1.0. A 20-second wave mission completed without reported hard landings; a subsequent short-wave mission completed but reported hard landings for D1, D2, D4, D5 and D6. The mission status alone therefore does not establish safe landing. The cause of the landing variation has not been isolated, and this planner is experimental.

After adding retiming and waypoint blending, a seed-101 six-drone circle run with a 3-second wave period, 20-second requested wave and `real_time_factor:=1.0` completed without reported hard landings in headless simulation. Planned acquisition was 15.77 s; the previous fixed-slot CBS run planned 23.27 s for the same nominal layout. This is one seed, not a reliability or global-optimality guarantee. Logs are in `/home/luffy/cbs_validation_20261111/retimed`.
