# Final design: raw sensors in -> position + velocity out

## Interface
```python
fusion = SwarmFusion(['D1','D2'], baro_lag_s=<measured>, use_vario=True, use_imu_accel=False)
fusion.add_camera_detection(id, t_capture=, t_receive=, point_cam_m=, T_map_cam=, sigma_m=, marker_type='aruco'|'whycon')
fusion.add_msp_frame(id, raw_frame_bytes, t_recv=...)     # MSP_ALTITUDE(109), MSP_ATTITUDE(108), MSP_RAW_IMU(102)
s = fusion.get_state(id, now, command_delay_s)            # s.position, s.velocity, s.pos_sigma, s.vel_sigma, s.status, s.health
```
All timestamps share one clock (e.g. `time.monotonic()`); camera stamps must be CAPTURE times.

## Estimator
11-state Kalman filter per drone with fixed-lag replay (every measurement is applied at its capture time):
`[x y z vx vy vz | b_baro b_cam2 b_vario b_ax b_ay]`.  The camera (ArUco = reference) is absolute; every other
source is bias-calibrated against it online.

| Source | Role | Independent of IMU? |
|---|---|---|
| ArUco (cam1) | absolute x,y,z; reference for all adaptation | yes |
| WhyCon (cam2) | extra x,y,z at high rate; offset vs ArUco estimated | yes |
| MSP altitude (EstAlt) | height bridge during camera loss (offset+drift estimated) | no (INS+baro) |
| MSP vario | vertical velocity (5 cm/s firmware deadband undone) | no |
| MSP raw IMU (opt-in) | horizontal acceleration input (firmware rotation, heading offset calibrated) | no |

## Safety layers (why a bad IMU cannot take the estimate with it)
1. Bias states for vario, accelerometer, altitude, cam2 (self-calibrated vs camera).
2. Innovation-based variance inflation of baro/vario; persistent camera disagreement inflates them further.
3. Accelerometer supervisor: switches the input off (>=3 s) if XY innovations stay large.
4. Re-acquisition: persistent camera rejection widens covariance (no gate lock-out).
5. Baro bias re-zero after firmware altitude steps.
6. Adaptive process noise (driven by the reference camera): quiet in hover, agile when manoeuvring.

## Commissioning checklist
1. `calibration.estimate_lag` on an up/down excitation flight -> `baro_lag_s`.
2. `calibration.fit_noise_model` on a representative flight -> baro sigma and `baro_bias_rw_sd`
   (use ~1.5x margins).
3. To use the IMU: log a flight with real horizontal motion; `msp.imu_to_world_accel` then
   `calibration.fit_yaw_offset`; enable only if `quality > 0.6`, pass `yaw_offset_rad` / `imu_mirrored`.
4. Re-do step 3 if the firmware heading-hold changes.
5. Watch `state.health` and `rejected` counters in flight.

## Measured behaviour (simulation, examples/final_bench.py, 4 drones, 2 seeds; see output file)
| config | XY pos | Z pos | XY vel | Z vel |
|---|---|---|---|---|
| camera only | 2.8 cm | 1.8 cm | 0.174 | 0.120 |
| full (altitude+vario+IMU) | 1.4 cm | 1.3 cm | 0.052 | 0.088 |
| legacy v2 tuning | 4.7 cm | 3.2 cm | 0.232 | 0.173 |

3 s camera outage: Z 16.4 -> 1.9 cm, XY 36.5 -> 6.0 cm.  Gross IMU faults stay bounded
(IMU sign flip: XY vel 0.301 vs 0.174 camera-only; vario sign flip: Z 3.6 cm, 0.161 m/s vs 1.8 cm, 0.120).
Without the protections a vario bias drives Z off by >1 m.  10 drones, all channels: p95 8.3 ms / max 13.4 ms per 50 Hz tick.

## Known limits
* Everything above is simulation; the firmware altitude loop is a reconstruction from `altitudehold.cpp`.
* IMU rotation convention is derived from firmware source and self-consistency tested, not hardware-validated.
* Gross IMU faults (sign/frame) still cost up to ~1.7x camera-only XY velocity error; the commissioning check is the real defence.
* Lag is only weakly identifiable from onboard-filter data (+-50 ms).
* WhyCon: use its true sigma; weight 0.5 default.
