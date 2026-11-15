# RGB-only (monocular camera) X-Y-Z estimation

Status: implemented, tested in simulation and on a synthetic sensor bench. **Not flown, not run on a real Logitech C920.**
Every number below comes from the simulator renderer or from the pixel-level synthetic bench in this repository; both use the
same camera model as the code under test, so they validate the geometry and the filter, not a real lens (see section 9).

## 1. What was added, and what was left alone

Two camera pipelines now exist side by side and publish identical interfaces:

| | `rgbd` (default, unchanged) | `rgb` (new) |
|---|---|---|
| camera | depth camera | RGB-only: Logitech C920, any webcam |
| perception node | `v4_perception_node` (ArUco + depth image) | `v4_rgb_perception_node` (ArUco corners only, depth image never read) |
| estimator node | `estimator_node` (`v4_mode`) | `rgb_estimator_node` |
| code | `state_layer/`, unchanged | `swarm_v4/rgb/` (new package, imports nothing from `state_layer/`'s filter) |
| select | default / `--camera-mode rgbd` | `--camera-mode rgb`, `CAMERA_MODE=rgb`, `camera_mode:=rgb` |

Both publish `/swarm/perception/detections`, `/swarm/<id>/estimated_state` (Odometry, x y z vx vy vz + 6x6 covariance) and
`/swarm/<id>/estimator_health`. The planner, executive, supervisor, controller, clock sync and plant are the same nodes in both
modes. Switching needs no rebuild and no second Docker image.

Files: `swarm_v4/rgb/{estimator,perception,synth,bench,scenarios}.py`, `nodes/{rgb_estimator_node,v4_rgb_perception_node}.py`,
`tools/{rgb_estimator_bench,estimator_probe,rgb_replay}.py`, `tests/rgb/`.

Edits to existing files (all parameter-gated; with defaults the RGB-D behaviour is byte-for-byte the previous one,
proved by `tests/rgb/test_camera_mode.py` and the RGB-D mission numbers in section 7):

* `launch/v4_mission.launch.py`: `camera_mode` argument chooses which two nodes are started; in `rgb` mode it also passes
  four parameters (below). `rgbd` passes exactly the previous parameters.
* `launch/hardware_mission.launch.py`, `nodes/hw_vision_node.py`: `estimator:=rgb|legacy` (default `rgb`), `rgb_rays`.
* `nodes/v4_executive_node.py`: optional `planner_sigma_axes` (`xyz` default).
* `controller/ros_node.py`: optional `sigma_axes` (`xyz` default).
* `run_v4_mission.sh`: `--camera-mode`, `CAMERA_MODE`; `setup.py`: two entry points.

## 2. What was wrong for a monocular camera (review of the existing estimator)

The existing estimator is built around a camera that returns a 3-D point:

1. **Camera Z is the absolute reference.** The barometer's bias is calibrated against it, and a persistent camera/baro
   disagreement *lowers the barometer's weight* and can re-zero its bias from the camera. With a depth camera that is right.
   With one RGB camera the height comes from the marker's apparent size, which is the weak axis, so a noisy camera height
   corrupts a barometer that is the better short-term height sensor.
2. **X and Y inherit the range error.** The back-projected point is `C + rho*d`; a range error `d_rho` moves x/y by
   `slope * d_rho` (slope = off-axis distance / range). The filter then treats x, y, z as independent, so a better z (from the
   barometer) cannot tighten x and y, and z error is invisible in the x/y covariance.
3. **Packet-age gates sized for a fast camera.** `cam1` is dropped after 0.18 s and `TRACKING` needs data younger than
   0.12 s. A webcam delivers 0.1-0.3 s old frames: measured, the existing estimator is `TRACKING` only 24-34 % of the time at
   0.12 s +- 0.04 s latency.
4. **Overconfident height sigma.** On the same monocular detections its z error is 3-4x the claimed sigma (NEES 4-27, section 7).

Two further effects, found by measuring the running simulator and not obvious from the code, are why the new estimator
looks the way it does:

5. **Free-tilt PnP biases the range short.** For a 20-40 px marker the tilt is poorly determined, noise makes it look tilted,
   and the fitted range comes out too short: **-3.6 cm mean** at 0.3 px corner noise on a 21 px marker at 4 m, growing with noise.
6. **The marker-size error is constant in pixels, not in metres, and is time-correlated.** Detected corners sit about
   0.3 px outward (blur / threshold / sub-pixel refinement), so a marker looks about 0.6 px too large: range error
   `-rho^2 * 0.6px / (f * side)` = **-11 cm at 4 m, -17 cm at 5 m**. On top of it the error oscillates by +-7 cm over about a
   second as the marker size slowly crosses pixel boundaries during the vertical wave. A constant range offset is therefore the
   wrong model, and averaging the 20 Hz samples helps much less than white noise would.

## 3. Estimator design

**Principle: do not turn the camera data into a 3-D point before fusing.** A monocular detection is a direction (precise) plus a
distance along it (poor). They are fused separately, in one filter, so x/y/z are coupled through the covariance.

State per drone: `[x y z vx vy vz | b_baro b_inv]` - constant-velocity motion with adaptive process noise, a barometer bias
(random walk) and a camera pixel-size bias (essentially constant).

| measurement | model | notes |
|---|---|---|
| **ray** (2 scalars) | `e_i . (marker - camera) = 0`, `e_i` perpendicular to the measured pixel ray | noise = angular sigma * range, so it grows with distance, not with the poor range error. Linear in (x, y, z). |
| **range** (1 scalar) | `1/rho_meas = 1/|marker - camera| + b_inv` | measured as *inverse* range because the noise is ~Gaussian in apparent size, and `b_inv` is a constant pixel-size offset (item 6). Used at <= 10 Hz and with 4x variance (item 6: its errors are correlated). Not used while the drone is disarmed (a marker at rest has a fixed sub-pixel phase error that averaging cannot remove). |
| **barometer** | `z + b_baro = z_baro` | the primary height source. Persistent same-sign rejections (firmware re-zero, jump) are moved into `b_baro`, only while the camera is fresh enough to say the baro is the odd one out. |
| **ground anchor** | `z = 0` | drone disarmed and low (from telemetry `armed`): makes `b_baro` observable at start-up. |

Because the ray and the range constrain different directions of (x, y, z), a better height tightens x/y automatically, a bad range
sample can no longer move x/y, and the reported covariance has the x-y-z cross terms. Camera measurements are applied at their
capture time with fixed-lag replay (late or out-of-order frames are handled exactly; verified by a test). Gating uses chi-square
tests on the innovations; persistent rejection widens the covariance so the filter can re-acquire.

Perception (`rgb/perception.py`) reuses the existing ArUco detector and rejection rules and replaces the pose step: instead of
IPPE's free 3-D pose it fits the marker centre and its rotation about the vertical to the four corners with the plane assumed level
(drones fly within a few degrees of level; 3 degrees are budgeted into the range sigma, more if IPPE sees more tilt). This removes
the item-5 bias (0.3 cm residual) and gives the ray/range covariance from the fit Jacobian. It falls back to a closed-form seed
when IPPE degenerates (a marker exactly on the optical axis).

**Reported uncertainty.** x/y sigma is about 1.1-1.3 cm, z sigma 4-5 cm (honest or mildly conservative: NEES 0.1-0.4 on the
simulator). While a drone is disarmed on the floor the reported z sigma includes the height-calibration uncertainty, so the executive's
pre-flight sigma check cannot pass before the biases have been learnt.

## 4. Mode-specific settings in `rgb` mode (and why)

| setting | `rgbd` | `rgb` | reason |
|---|---|---|---|
| executive `preflight_max_sigma_m` | 0.025 | 0.04 | honest monocular height sigma |
| executive `planner_sigma_axes` | `xyz` | `xy` | the planner widens pair-separation margins by 3 x sigma; separation is a horizontal quantity, and the 4-5 cm height sigma otherwise forced acquisition into endless RECOVERY |
| controller `max_sigma_m` | 0.03 | 0.05 | same |
| controller `sigma_axes` | `xyz` | `xy` | same, for the controller's separation constraints |

Height sigma is still gated: the estimator status goes DEGRADED/LOST on z sigma > 0.30 m, and the supervisor's own limit
(0.12 m) uses all three axes.

## 5. How to run

```bash
./run_v4_mission.sh -n 4                          # RGB-D (default, unchanged)
./run_v4_mission.sh -n 4 --camera-mode rgb        # RGB-only camera (same flags otherwise)
CAMERA_MODE=rgb ./run_scenario.sh sensor_baro_jump_one
ros2 launch swarm_v4 v4_mission.launch.py camera_mode:=rgb
ros2 launch swarm_v4 hardware_mission.launch.py                     # real webcam, RGB estimator (default)
ros2 launch swarm_v4 hardware_mission.launch.py estimator:=legacy   # previous behaviour
CAMERA_MODE=rgb docker compose run --rm headless                    # Docker: one image, mode chosen at run time
python3 tools/rgb_estimator_bench.py --out docs/RGB_BENCH           # paired synthetic benchmark (2-3 min)
python3 tools/estimator_probe.py --label rgb --out probe.json       # per-axis error of a RUNNING simulation (evaluation only)
python3 tools/rgb_replay.py rec.jsonl --set q_z=1.5                 # re-run the estimator on a recorded stream
```

Tunables (`rgb_estimator_node` parameters / `RgbConfig`): `q_xy`, `q_z`, `baro_bias_rw`, `inv_range_bias_rw`, `range_min_dt_s`,
`range_var_scale`, `sigma_ext_m`, `marker_lift_m`, and the age gates `max_measurement_age_s`, `xy_tracking_s`, `xy_degraded_s`,
`xy_lost_s`, `z_lost_s` (set for a 0.1-0.3 s old webcam frame, unlike the RGB-D estimator's 0.18 s).

## 6. Evaluation method

* **Synthetic bench** (`rgb/synth.py`, `rgb/bench.py`, `tools/rgb_estimator_bench.py`). A truth mission (staged takeoff, formation, rotating
  circle with a vertical travelling wave, landing) is projected as marker corners through a TRUE camera, noised, and run through the
  SAME perception code that processes real frames (IPPE seed + level fit) with a deliberately MIS-calibrated camera model. Barometer: lagged
  height, random-walk bias, drift, scale error, noise, spikes, jumps, dropouts. Camera: latency and jitter, frame loss, marker loss, corner
  outliers, outward corner growth (+0.28 px), a fixed sub-pixel error for markers at rest, and a slowly cycling size error (0.35 px).
  The estimators see identical streams. Truth is only used to score, and to synthesise the depth-camera reference line.
* **Estimators compared:** `rgb` (new); `legacy` = the existing estimator fed the existing monocular detections (what the hardware path
  ran before); `legacy+loose` = the same with its packet-age gates widened to webcam latency; `rgbd` = the existing estimator fed a
  depth-camera-style measurement through the same mis-calibrated camera (a REFERENCE line showing what depth hardware gives).
* **Live ROS simulation** (`tools/estimator_probe.py`): a read-only node that scores `/swarm/<id>/estimated_state` against
  `/swarm/<id>/ground_truth`, per axis, for either mode.
* Errors are scored from 2 s after a drone's first estimate, while airborne (truth z > 5 cm). NEES = mean (error/sigma)^2 per axis
  (1 = honest, > 1 over-confident, < 1 conservative).

## 7. Results

### 7.1 Synthetic bench (full tables: `docs/RGB_BENCH.md`, raw: `docs/RGB_BENCH.json`; 2 seeds, 70 s each)

Nominal sensors (calibrated camera), 4 drones; errors in cm (rms / max), NEES in brackets:

| profile | estimator | X | Y | Z |
|---|---|---|---|---|
| simulator camera (5 m, 0.16 m marker, 21 px) | **RGB (new)** | **0.41 / 2.9** (0.08) | **0.50 / 4.2** (0.10) | **3.14 / 13.1** (0.56) |
| | existing, mono input | 1.59 / 11.7 (0.54) | 1.76 / 14.6 (0.57) | 12.28 / 28.4 (**17.5**) |
| | depth camera reference | 0.21 / 2.3 | 0.22 / 2.2 | 2.13 / 8.0 |
| C920 (2.74 m, 6 cm marker, 1080p) | **RGB (new)** | **0.33 / 2.5** (0.08) | **0.31 / 2.7** (0.07) | **1.57 / 5.9** (0.18) |
| | existing, mono input | 0.48 / 2.9 (0.13) | 0.47 / 2.6 (0.13) | 2.91 / 8.3 (**4.9**) |
| | depth camera reference | 0.10 / 2.2 | 0.10 / 2.3 | 0.92 / 4.4 |

Same table at 10 drones (simulator camera): RGB 0.67 / 0.70 / 2.92 cm rms against the existing estimator's 2.16 / 2.26 / 9.92.

What the stress scenarios show (RGB vs the existing estimator on the same streams, simulator camera, 4 drones, Z rms):

| scenario | RGB (new) | existing | note |
|---|---|---|---|
| firmware baro jump +-0.25 m and a 4 s baro dropout | 3.29 (max 18.0) | 12.35 | jump caught in 4 samples, moved into the bias |
| camera noise 0.8 px, 2 % corner outliers, 20 % frame loss, 120 +- 40 ms latency | 4.00 | 20.97 | existing estimator `TRACKING` 24 % of the time, RGB 99 % |
| aggressive wave (A = 0.35 m, T = 4 s, the speed limit) | 4.52 | 12.03 | on the C920 profile the existing estimator is better here (3.11 vs 4.38) |
| everything at once (mis-calibration, baro drift/scale/jumps/dropout, loss, latency) | 5.47 | 18.60 | X/Y limited by the calibration error (below) |

* **Camera calibration error is not removed by any estimator.** A 1.5 % focal, 3 px principal point, 0.4 degree tilt and 2 cm mount
  error leaves a ~6 cm systematic Y offset for the RGB estimator, the existing one and the depth reference alike (NEES 6-20: the
  claimed sigma does not include it). Calibrate the mount from floor tags (`camera.floor_tags*`).
* Height sigma is conservative on purpose (NEES 0.2-0.6): the barometer is told 4 cm (simulator) / 10 cm (hardware.yaml) while it is
  better than that.
* Velocity error (z): 7 cm/s rms on the simulator profile (same as the depth reference), 3.7 cm/s on the C920 profile.

### 7.2 Live ROS 2 simulation (4 drones, `00_nominal`, scored against simulator truth)

| | RGB-D (default) | RGB (new) |
|---|---|---|
| X rms / p95 / max (cm) | 0.22 / - / 0.9 | 0.40 / 0.81 / 2.8 |
| Y rms / p95 / max (cm) | 0.25 / - / 0.8 | 0.36 / 0.71 / 1.6 |
| Z rms / p95 / max (cm) | 1.07 / - / 4.7 | 2.17 / 4.29 / 8.8 |
| reported sigma x, y, z (cm) | 1.1, 1.1, 1.3 | 1.2, 1.1, 4.0 |
| NEES x, y, z | 0.04, 0.06, 0.61 | 0.10, 0.10, 0.30 |
| estimator cost per estimate (ms, in the node) | 0.9 | 0.9 |
| perception cost per frame, 4 drones (ms) | 6-7 | 12-15 |
| mission | COMPLETED, 57.3 s, tracking rmse 2.7-2.8 cm, min separation 0.71 m | COMPLETED, 69 s (acquisition 17-23 s instead of ~14 s), tracking rmse 3.3-3.5 cm, min separation 0.66-0.69 m |

RGB-D numbers are from the same unchanged pipeline (also reproduced inside Docker: 57.3 s, gcs rmse 1.1 cm, before and after a
switch to RGB mode and back). The fault scenarios below were run before the last tuning edits (`q_z` 1.5 -> 1.2, tighter barometer
gate), which were validated on the bench and by the final nominal run above.

Fault scenarios in RGB mode: `sensor_baro_jump_one` COMPLETED (Z max 19.5 cm during the 15 cm jump); `vision_occlusion_short_one`
COMPLETED; `vision_identity_swap_at_takeoff` FAULT_LANDING with the same event sequence as RGB-D (SIGMA_HIGH -> PERCEPTION_LOST ->
SWARM_LAND); `six_drones_line_rc_blackout` FAULT_LANDING with exactly the events documented for RGB-D in `FAILSAFE_SUPERVISOR.md`.

### 7.3 Hardware launch path, mock drones + synthetic 1080p frames (`hw_bench`)

Both estimators start cleanly on the real hardware launch. With `estimator:=legacy` the mission never arms: the existing estimator drops
every camera packet older than 0.18 s (`cam1` age 17 s, 93 `old` rejections) because this webcam path is 0.13-0.24 s late.
With `estimator:=rgb` it arms, takes off, plans and flies about 10 s of wave; on a heavily loaded machine the planner then held on
`state stale 0.219 s` (its `localization_timeout_s` is 0.20 s) - a timing margin shared by both estimators, not an estimator error.

## 8. Remaining limitations

1. **Not validated on a real C920 or real drones.** Marker-size error, corner bias and barometer behaviour are measured on the simulator
   renderer and modelled in the bench; a real lens, rolling shutter, auto-exposure and JPEG blur will differ. Run `hw_preflight` and
   check `capture_to_detection_ms`, detection rate and the per-drone height error with `estimator_probe`-style logging before flying.
2. **Height is baro-anchored: about 2 cm rms (simulator), 1.6 cm (C920 model), against 1 cm / 0.9 cm with a depth camera.** The floor is
   the barometer's bias drift tracked against a camera range that is itself biased and time-correlated. A bigger marker, a higher-
   resolution camera, or a vertical-accel input (MSP_RAW_IMU, not forwarded by the bridge today) would improve it.
3. **10 drones in the ROS simulation do not complete in RGB mode** (4 and 6 do). The acquisition safety layer enters repeated RECOVERY
   (`PLANNER_RECOVERY`) until the 45 s `NO_PROGRESS` limit lands the swarm; RGB-D completes the same 10-drone mission in 47 s. On
   the estimator side the bench is clean at 10 drones (X/Y 0.7 cm, Z 2.9 cm), and an offline replay of the recorded 10-drone stream
   through the planner's own risk function shows the safety warnings are driven by the physical approach of the drones as much as by
   estimation noise (truth-based states already warn on 1.4 % of samples against 2.4 % for the estimates). Cause not fully isolated;
   it is the main open item.
4. Slower and less tight than RGB-D: acquisition takes longer and tracking error is about 20 % higher.
5. Monocular height needs the ground phase: the first seconds on the floor (disarmed, with telemetry) calibrate the barometer. Without
   `armed` telemetry the filter still works, but absolute height rests on the weak range and its prior.
6. Camera calibration error passes straight into X/Y (see 7.1). Use floor tags.
7. A blackout of 1.5-2 s dead-reckons with a constant-velocity model (12-14 cm drift on the rotating circle, same as the existing
   estimator); the supervisor's HOLD/coast logic handles it as before.
8. Not used: floor-tag range, other drones' markers as a scale reference, optical flow, a wave-aware vertical model.
9. The camera-side faults `depth_bias` has no effect in RGB mode (there is no depth image).

## 9. Tests

The full suite inside the Docker image: 664 passed (636 before + 28 new). `tests/rgb/` (28 tests): estimator geometry, ground-anchor calibration, outlier and range-outlier rejection, baro jump handling,
out-of-order replay equivalence, status transitions, covariance validity, perception on rendered images, level-fit bias, detection message
superset, camera-mode launch and script switching, bench regression guards (RGB better and honest vs the existing estimator).
