# Hardware timing handoff (do NOT assume example delays are Pluto specifications)

## What our team must measure before tuning gains

1. Camera physical capture times and packet receive times, actual XY and Z sample Hz and missing-frame distribution (for each detected drone and marker ID).
2. Barometer acquisition time, reported barometer time, IMU/yaw estimate timestamp/precision, and telemetry receive time. Avoid treating a barometer sample from 300 ms ago as freshly measured just because a new ROS packet arrived.
3. The estimator's physical sample age and covariance at each predicted-state output; align clocks and measure the worst credible GCS compute delay.
4. ROS 2 planner reference and controller tick interval distributions (median, p95, p99, maximum), including all 10 drones and worst-case CPU load.
5. Controller command production -> Wi-Fi command receipt -> verified actuator response p50/p95/p99 and worst credible time, plus loss/jitter. You need hardware instrumentation; GCS send time alone is not the complete delay.
6. Actual single-drone velocity/attitude step response, yaw sign, RC angle and throttle maps, response saturation, and operational flight mode. Do not assume an onboard response rate or a 1500 hover throttle.

## Time alignment

- One common time basis is mandatory: capture times and ROS estimator/plan times must be comparable.
- The planner emits the intended execution time (usually now + `planner.control_lead_s`). The controller's `command_delay_s` must agree with it.
- The GCS estimator can publish a state already projected to intended execution time. Read its `Odometry.header.stamp` and never predict it twice.
- Camera sampling interval and network delay are different physical quantities.
- Use conservative age and latency percentiles plus uncertainty during collision forecasting. Average Wi-Fi RTT is insufficient.

## V2 ROS status diagnostics

- `diagnostics.position_outer_updated`: true on the actual 10 Hz position update.
- `diagnostics.dt_inner_s`, `diagnostics.dt_outer_s`: real observed integration intervals.
- `input_timing`: measured ROS topic arrival cadence, not raw camera sample cadence.
- `observation_ages_s`: physical XY and freshest Z ages derived from estimator health JSON, plus a configured guard.
- `command_delay_assumed_s`: assumption configured in ROS, NOT an online measured p99.
- `status=BLOCKED`: RC preview is suppressed, but an airborne drone requires its **own verified** watchdog/failsafe and operator override.

## Go/no-go

The controller is a simulation-only, preview-output component until all the above are characterized and an independently tested flight safety layer is present. Do not use the illustrative geometry or gains as evidence of real-world separation or stable flight.
