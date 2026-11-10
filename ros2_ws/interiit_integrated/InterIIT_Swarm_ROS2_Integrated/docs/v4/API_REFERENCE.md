# Python API reference (v4, standalone, no ROS)

All modules are plain Python 3.11+ with NumPy/SciPy/OpenCV. Conventions used everywhere:

| Item | Convention |
|---|---|
| World frame | ENU, metres. x east, y north, z up. z = 0 is the floor. |
| Time | seconds on the **simulator clock** (starts at 100.0 s). Every sensor sample carries `t_capture` (physical) and `t_arrival` (GCS receipt); estimates are stamped with the time they are valid for. |
| Camera frame | OpenCV optical: x right, y down, z forward. Nominal camera looks straight down from about 5 m. Depth = z-depth along the optical axis in metres, `NaN` = invalid. |
| RC | roll/pitch/yaw/throttle in microsecond-style counts, integers 1000–2000, 1500 = neutral. |
| Units | SI. Angles in radians unless a name ends in `_deg`. |

## End-to-end mission — `swarm_mission.executive`

```python
from swarm_mission.executive import Mission, MissionConfig
report = Mission(MissionConfig(n=6, tasks=('circle','line'), wave_s=10.0, seed=1,
                               out_dir='out')).run()          # dict (JSON-serialisable)
```

`MissionConfig` (selected fields; all have defaults): `n` (4..10), `tasks` (`'circle'`/`'line'` sequence), `wave_s`,
`seed` (random ground layout and noise), `starts` (explicit `((x,y),...)` layout), `link` (`LinkModel`),
`mismatch` (`PlantMismatch`), `faults` (see below), `hide_camera` (anti-leak test), `takeoff_stagger_s`,
`camera_hz`, `depth_noise`, `sensor_timing`, `ctl_overrides`, `est_overrides`, `max_seconds`, `out_dir`.

Fault dictionaries (times are seconds after mission start): `marker_occlusion{drone,t0,t1}`,
`camera_blackout{t0,t1}`, `depth_bias{t0,t1,bias_m}`, `rc_blackout{drone|'all',t0,t1}`,
`motor_degrade{drone,motor,scale,t0}`, `wind{wind,gust_sd,t0}`, `tilt_kick{drone,angle_rad,t0}`,
`identity_swap{a,b,t0}`, `outlier_packet{drone,offset_m,t0,t1}`, `baro_jump{drone,offset,t0}`.

Report keys: `outcome` (`COMPLETED`, `FAULT_LANDING_COMPLETED`, `PREFLIGHT_REJECTED`, `TIMEOUT`, `ENDED`),
`stop_reason`, `min_true_center_separation_m`, `body_contact_ticks_lt_0p20m`, `clearance_violation_ticks_lt_0p36m`,
`mean/p95_tracking_error_m`, `mean/p99_estimation_error_m`, `wave_sync`, `touchdown_impact_speeds_m_s`,
`hard_landings`, `controller_tier_counts_by_phase`, `controller_emergency_ticks`, `planner_status_counts`,
`phase_seconds`, `perception`, `calibration`, `rc_link`, `timing_ms`, `events`, `faults_logged`.

**Truth boundary.** Rigid-body truth leaves `World` in exactly three places: the RGB-D renderer's scene, the
barometer's sensor model, and the evaluation metrics. `MissionConfig(hide_camera=True)` must end in
`PREFLIGHT_REJECTED` (tested in `tests/mission`).

## RGB-D renderer — `swarm_simulation.rgbd_camera`

| Symbol | Contract |
|---|---|
| `Intrinsics.from_hfov(width=1280,height=960,hfov_deg=100,dist=(k1,k2,p1,p2,k3))` | pinhole + Brown–Conrady distortion |
| `CameraPose(C, rotvec)` | camera centre (world, m) and small tilt rotation vector |
| `Scene` with `Quad(center, R_body, half_x, half_y, texture)` and `Disc(center, normal, radius)` | textured plates and the drone body |
| `RGBDCameraSim(intr, pose).render(scene) -> (bgr uint8 HxWx3, depth float32 HxW)` | per-pixel ray-plane intersection, z-buffer occlusion; **output contains no truth** |
| `DepthNoiseModel` | PROVISIONAL: sd = 0.005 + 0.002 z² m, per-frame bias, edge dropout, 1 mm quantisation, injectable `systematic_bias_m` |
| `SensorTiming` | PROVISIONAL: 55 ms ± 8 ms latency, frame drops, burst dropouts |
| `RGBDSensor.capture(scene_provider, t)` / `.poll(now) -> [RGBDFrame]` | frames appear only after their arrival time; each carries RGB, depth, `t_capture`, `t_arrival` |

## Calibration and perception — `swarm_state_layer.rgbd_perception`

* `calibrate_intrinsics(sim, n_views, seed) -> (Intrinsics, diag)` — chessboard views.
* `calibrate_extrinsics(sim, intrinsics, tag_xy) -> EstimatedCamera` — floor ArUco PnP. The camera model used for
  every measurement is this **estimated** model, never the true one.
* `calibrate_depth_bias(sensor, camera, scene_provider)` — floor-plane offset (depth *scale* is unobservable).
* `RGBDMarkerPerception(camera, {marker_id: drone_id}).process(frame) -> [MarkerMeasurement]` — the only input is the
  frame. Output: world position of the airframe centre, 1-σ `[x,y,z]`, quality, capture/arrival stamps. Rejection counts
  per reason in `.stats`.
* `IdentityMonitor` — compares commanded takeoff order against observed marker rise times (marker↔drone identity swap detection).

## State estimation — `swarm_state_layer.fusion`

`SwarmFusion.add_camera_detection(drone_id, t_capture, t_receive, point_map_m=..., sigma...)`, barometer through
`Packet('baro', ...)`, `get_state(drone_id, now, command_delay_s) -> FusedState(position, velocity, pos_sigma, covariance, status)`.
Status: `TRACKING`, `PREDICTED`, `DEGRADED`, `LOST`. 11-state constant-velocity Kalman filter with fixed-lag replay for
latency compensation. The barometer is fused as a **bias-corrected** altitude measurement; the bias is estimated against
camera z so the same height is never counted twice.

## Planner — `swarm_planner`

`SwarmPlanner(PlannerConfig).update(DroneState)`, `.request('circle'|'line', ids=...)`, `.plan_now(now)`,
`.step(now) -> PlannerOutput(status, setpoints{id: Setpoint(position, velocity, acceleration, stamp, phase, mission_state)})`,
`.replan_after_recovery(now)`, `.resume_after_hold(now, ids=None)`, `.stop()`.
Hungarian slot assignment, A* + quintic paths with time reservations, `LocalPhaseCoordinator`, and the
`AcquisitionSafety` tier ladder (tier 0 comfort → tier 1 structural clearance → tier 2 flagged best-effort LP).

## Controller — `swarm_cascaded_controller.core`

`SwarmController(Config).step(now, states{id: State}, refs{id: Reference}, headings{id: Heading}, phase) -> Result(status, commands, diagnostics)`.
Outer P loop 10 Hz, inner velocity PI loop 50 Hz, saturation with anti-windup, RC quantisation, and the tiered
`CoupledSafety` gate (prediction horizon 0.80 s). `Result.diagnostics['tier']` ∈ {0,1,2}; tier 2 sets `emergency=True`.
`Config` carries the provisional RC-mapping numbers (`rc_per_rad`, `rc_per_mps2`, hover RC).

## Supervisor — `swarm_cascaded_controller.supervisor`

`FaultSupervisor(ids, SupervisorConfig).update(SupervisorInput) -> SupervisorDecision(swarm_mode, drone_mode, overrides, disarm, controller_phase, new_faults, resume_ok)`.
Modes: `NOMINAL → HOLD → LAND → DISARMED`. DISARM happens only after touchdown, or for one drone with extreme tilt
(≥ 60°) or a flyaway beyond the geofence kill margin. `request_hold`, `request_land`, `release_hold` are for the
executive. Inputs are estimates, detection ages, controller diagnostics and attitude/link telemetry — never truth.

## Plant — `swarm_simulation.rigid_body`

`RigidBodyQuad(p, q=QuadParameters(), link=LinkModel(...), mismatch=PlantMismatch(...))`; `.set_rc(rc)` (queued through
the delay/jitter/loss/blackout link), `.step(dt)`. Mismatch fields: mass, per-motor thrust, motor τ, drag, hover bias,
RC scales, wind + OU gust, inertia. Tracks impact speed and `hard_landing`. `failsafe_timeout_s` is an **assumed**
firmware RC-loss failsafe (unverified). All `QuadParameters` values are PROVISIONAL (`PROVISIONAL_PARAMETER_NOTE`).
