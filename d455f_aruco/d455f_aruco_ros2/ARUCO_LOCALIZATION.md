# D455f four-marker localization

Run the new entry point, `d455f_aruco_localization.py`, from the project folder.
The original tracker and its raw/Kalman scripts are still usable.

| File | Role |
|---|---|
| `d455f_aruco_localization.py` | New CLI, pose candidate selection, mounting transforms, uncertainty and live telemetry |
| `d455f_aruco_swarm.py` | Shared RealSense capture, detection, depth checks, floor calibration and run loop |
| `swarm_world.py` | Shared IPPE Square solver, floor fitting and tracking filters |
| `drone_pose_reports.py` | Background export of comparison CSV, JSON and SVG plots |
| `drone_pose_ros.py` | Optional standard ROS 2 publisher |
| `requirements.txt` | Python dependencies for standalone operation |
| `test_aruco_localization.py` | Synthetic geometry, ambiguity, covariance, timestamp and tracking tests |

## Run it

If needed, install the Python packages in a virtual environment. The ROS 2
Ubuntu packages use the system Python ABI, so create the environment with that Python and
`--system-site-packages` if using ROS.

```bash
python3 -m venv --system-site-packages .venv-localization
source .venv-localization/bin/activate
python -m pip install -r requirements.txt
```

Stop other processes using the D455f. Aim the camera down from a fixed mount,
keep the floor clear during the initial calibration, and measure each printed
marker's black square. The default IDs are 0–3 and default widths are 0.08 m.

```bash
# Existing tracker measurements before temporal filtering.
python3 d455f_aruco_localization.py --fps 60 --output-mode raw --csv-hz 0

# Filtered floor XYZ and velocity, with optional brief predictions.
python3 d455f_aruco_localization.py --fps 60 --output-mode kalman --csv-hz 0

# Both estimates from the same frames. Press S for stationary or M for a step.
python3 d455f_aruco_localization.py --fps 60 --compare-id 3
```

The ROS launcher uses 55 mm black squares. Pass `--marker-sizes` in ID order for other sizes.
Use `--fps 30` if that better fits your USB or processing budget. Use
`--calibration-mode marker --reference-id 10 --reference-size SIZE_M` for a
surveyed floor marker, with SIZE_M replaced by its measured black-square width.
Auto floor mode uses the existing `--calibration-seconds`, `--max-height`, and
floor motion thresholds. No physical mounting height is assumed.

## Coordinate frames and mounting

- Camera optical coordinates are right, down and forward. The reported camera
  marker pose refers to the RGB optical camera. Stereo depth remains axial
  distance in the depth camera frame.
- In automatic floor mode, the world origin is the calibrated camera's
  perpendicular projection onto the floor. Z points up, X is projected camera
  right, and Y completes a right-handed frame. In fixed-marker mode, the
  reference tag centre and decoded right/up directions set the world origin and
  heading. These are local coordinates with no geographic heading.
- The marker axes are decoded right (+X), decoded top (+Y), and out of the
  printed face (+Z). The drone body convention is forward, left, up (FLU).
- `--mount ID ROLL PITCH YAW DX DY DZ` takes degrees and metres. RPY specifies
  the **body-to-marker** rotation `Rz(yaw) @ Ry(pitch) @ Rx(roll)`. The vector
  `[DX,DY,DZ]` points **from the marker centre to the drone centre**, expressed
  in body axes. Use one `--mount` per ID, or use `--mount-default` with the
  same six values for IDs that share a mount. Per-ID settings override it.
- Example only. If the drone nose points to the marker's printed top and its
  centre is exactly 3 cm below the tag in body Z, use
  `--mount 3 0 0 90 0 0 -0.03`. A flat tag on a bench can use an explicit
  `--mount-default 0 0 90 0 0 0` to define its orientation and a zero offset.
  Measure the actual mounting geometry before using drone-centre estimates.
- Without a mount, the display reports marker XYZ and marker height. It leaves
  drone attitude and centre height unavailable. The legacy `--marker-offset`
  still works for a marker-frame point; it cannot be combined with body mounts.

The centre is `P_world_marker + R_world_body @ offset_body`. Height is its
world Z, including when filtered or briefly predicted. Marker height is a
separate measured value. Body roll/pitch/yaw describe the world-from-body
rotation using ZYX composition. The quaternion is XYZW. The wrapped yaw uses
[-180°, 180°), and telemetry includes a continuous yaw over valid observations.
Euler angles can be non-unique near ±90° pitch; the quaternion remains usable.

## Geometry, filter and validation

ArUco runs once through the existing detector, motion-guided crops and
full-frame/contrast fallback. The shared solver corrects lens distortion,
checks positive camera depth and marker facing, and scores both IPPE Square
solutions when available. The iterative fallback handles degenerate square
fits. The new entry point reuses one set of RGB-corresponding depth probes to
check the competing planes. Reprojection, depth agreement, and recent
world-frame attitude can resolve a branch. When they cannot, attitude is
unavailable; position is also withheld if the plausible centres differ by
more than `--ambiguity-position-m`. [OpenCV IPPE documentation](https://docs.opencv.org/4.12.0/d5/d1f/calib3d_solvePnP.html)

The measurement covariance uses the reprojection Jacobian and tuning priors for
depth reliability and floor uncertainty. It rotates the fixed-axis uncertainty
into the floor frame and propagates the mounting lever arm. These covariances
are estimates for weighting and diagnostics, not a measured accuracy guarantee.
Stereo depth validates PnP and affects its weight. In long-range mode, tags
8–24 pixels wide can use the synchronized centre depth to refine translation
when at least two additional interior samples agree and the range is consistent
with the observed width to within two pixels. RGB-only poses remain available unless `--require-depth`
is supplied.

Each ID has one six-state constant-velocity Kalman filter in Kalman mode, with
elapsed time between samples, a displacement gate, a squared Mahalanobis
innovation gate and covariance propagation. Defaults are
`--kalman-acceleration-std 8` m/s², `--kalman-gate 16.27` and
`--prediction-seconds 0.2`. Set `--kalman-gate 0` to disable the innovation
gate. Predictions are flagged and expire. Held attitude during prediction is
flagged separately and has increased uncertainty. Camera reconnect and floor
relocalization clear filter and attitude history.

The automatic floor plane can detect tilt and distance changes but cannot
observe lateral camera displacement or yaw. Brief disagreements withhold
world XYZ until the reference agrees. Sustained changes invalidate automatic
floor calibration and require a restart with the mount fixed. A surveyed,
visible floor marker allows geometric pose updates during vibration and
relocalization after sustained change.

## Trials and logs

Use **S** with a stationary, rigidly supported tag for jitter. Add
`--truth-xyz X Y Z` and/or `--truth-depth D` with independent measurements in
the specified frames to report bias or RMSE. Use **M** for a repeatable one-way
move between stable start and end positions. The step result is the filtered
signal's delay relative to the raw signal. Host processing time and SDK frame
age are reported separately where available. Lower jitter alone does not
establish higher accuracy.

The existing rotating logs and optional `--csv-hz 0` measurements include
calibration, pose quality, uncertainty, dropouts and rejection reasons.
Comparison trials also save `logs/kalman_id*_*.csv`, a JSON summary and a
standalone SVG plot. Reports include XYZ and velocity traces, measured depth,
recovery times and prediction uncertainty. Graphs leave invalid samples blank.
With `--headless --compare-id ID`, the first valid floor XYZ starts a
stationary trial automatically.

## ROS 2

Source your installed ROS 2 release with `rclpy`, `geometry_msgs`, and `std_msgs`.
Use `jazzy` in the path below if that is the installed release.

```bash
source /opt/ros/humble/setup.bash
python3 d455f_aruco_localization.py --ros --fps 60 --mount 3 0 0 90 0 0 -0.03
```

Replace the example mount with your measured values. The ROS worker consumes
only the latest event. For each configured ID it publishes:

| Topic | Message |
|---|---|
| `/drone_3/pose` | `geometry_msgs/PoseWithCovarianceStamped`, centre XYZ and quaternion |
| `/drone_3/velocity` | `geometry_msgs/TwistWithCovarianceStamped`, linear velocity and covariance |
| `/drone_3/tracking_status` | `std_msgs/String` with JSON validity, observation age, estimate state and diagnostic data |

Pose requires a configured mount, a valid world estimate, and a supported or
explicitly held quaternion. Check status for `observed`, `predicted`, and
`orientation_valid`; a pose with held attitude is not a fresh attitude.
Status also carries position when the quaternion is unavailable. The ROS
covariance uses fixed-axis rotation in radians; angular velocity is unobserved
and has large covariance. [ROS coordinate conventions](https://www.ros.org/reps/rep-0103.html)

The header uses the RGB SDK frame timestamp when correlated to Unix time,
with an explicit host-receipt fallback for hardware-clock values. Use system
time on subscribers consuming live hardware data. No pose or velocity is
published for stale or invalid world data. This entry point does not publish
flight commands. The existing `tracker_node` and `/d455f/markers` Gazebo
mirror remain available as the original workflow.

```bash
ros2 topic echo /drone_3/tracking_status
ros2 topic echo /drone_3/pose --qos-reliability best_effort
```

## Validate

```bash
python3 -m unittest test_aruco_localization test_aruco_swarm test_kalman_compare \
  test_aruco_json test_gravity_alignment
```

The integration was also checked with four rendered ArUco tags and synthetic
depth using the live tracker and a local ROS subscriber. The check covered
per-ID poses and quaternions, brief predictions, loss and reacquisition, and
comparison CSV, JSON, and SVG output. No new hardware accuracy or latency
measurements were taken.

Before using results as flight measurements, run the stationary, tilt and
step tests with measured marker sizes and mount geometry on the actual D455f.
Check the logged observed/predicted distinction and verify floor-frame origin,
axes, orientation and altitude against independent references.
