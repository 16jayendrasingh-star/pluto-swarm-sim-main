# Hand this to the ROS teammate: a first working ROS 2 swarm simulation

## Your job

Do **not** rewrite GCS V3, the planner, or cascaded PID. They are present in `src/`. First run the provided ROS2 simulation, ensure the messages flow correctly, measure timing, and report when/how it fails. All of this is **without physical drones**.

Understand these concepts before modifying code: (1) ROS 2 node, publisher/subscriber/timer, (2) topic type and serialization, (3) `header.stamp` and world `frame_id`, (4) ROS 2 `colcon` packages and launch files, (5) QoS reliability, (6) `ros2 topic list/echo/hz/info`, (7) RViz markers. Custom messages, Gazebo physics plugins, tf2 and complex robot models are **not necessary** to run the initial test.

## Phase 1 — Environment

Use Ubuntu 24.04 with ROS 2 **Jazzy** desktop, because this is a maintained LTS release and works with RViz. Installation: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html . ROS must be installed before this step (see official apt repository setup there).

```bash
sudo apt update
sudo apt install -y ros-jazzy-desktop python3-colcon-common-extensions python3-numpy python3-scipy python3-pytest
source /opt/ros/jazzy/setup.bash
ros2 --help
```

Extract the ZIP; enter its root (the folder containing `src/`):

```bash
cd ~/InterIIT_Swarm_ROS2_Integrated
colcon list
colcon build --symlink-install
source install/setup.bash
ros2 pkg list | grep -E 'swarm_integration|swarm_cascaded_controller'
```

Expected two ROS packages: `swarm_integration` and `swarm_cascaded_controller`. The `swarm_planner` and `swarm_state_layer` pure Python libraries are installed by `swarm_integration`.

## Phase 2 — First complete simulation

Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/InterIIT_Swarm_ROS2_Integrated
source install/setup.bash
ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle
```

Terminal 2 (also source both ROS setup files):

```bash
ros2 node list
ros2 topic list -t
ros2 topic echo /swarm/formation_status
ros2 topic echo /swarm/control_status
ros2 topic echo /swarm/metrics
```

You should see `WAITING_FOR_GCS` -> `PLANNING` -> `ACQUIRE` -> `WAVE` -> (`COMPLETE` after autostop). PID should report `SAFE_CANDIDATE` during active flight; before that, `BLOCKED / MISSION_NOT_ACTIVE` is expected. The plant starts drones already hovering at separated positions; it is NOT a takeoff/arming simulation.

Run `rviz2` in a third terminal. Set **Fixed Frame** = `map`. Add **MarkerArray** display, topic `/swarm/markers`: solid spheres = simulated true positions, smaller translucent spheres = planner targets.

Try replacing first command with:

```bash
ros2 launch swarm_integration simulation.launch.py drones:=7 task:=circle
ros2 launch swarm_integration simulation.launch.py drones:=10 task:=line
ros2 launch swarm_integration simulation.launch.py drones:=10 task:=circle
```

Only run one simulation.launch.py at a time (same fixed node names/topics).

## Phase 3 — Verify messages (ROS packets)

No custom `.msg` files have to be created for this test. The serialization/message types are built-in ROS 2 packages. Open `docs/TOPICS_AND_FRAMES.md` and examine these exact topics:

1. `/swarm/D1/camera_pose` — `PoseWithCovarianceStamped`, image-capture timestamp, map-frame XYZ. This is where calibrated marker detection will later plug in.
2. `/swarm/D1/baro_sample` — `Vector3Stamped`, simulation-only height and vertical speed. Do not confuse the altitude with raw pressure.
3. `/swarm/D1/estimated_state` — `Odometry`, position, velocity and covariance **predicted to execution time** by GCS V3.
4. `/swarm/D1/estimator_health` and `/swarm/D1/heading` — physical observation ages and separate measured yaw for PID.
5. `/swarm/desired_trajectory` — `MultiDOFJointTrajectory`, one point, N transforms/velocities/accelerations aligned to `joint_names`; header timestamp is intended execution time.
6. `/swarm/control_status` and `/swarm/rc_candidates` — PID outputs (RC candidates **simulation-only**).
7. `/swarm/D1/ground_truth` — used ONLY by metrics, NEVER by estimation, planner or PID.

Useful commands:

```bash
ros2 interface show trajectory_msgs/msg/MultiDOFJointTrajectory
ros2 topic hz /swarm/D1/camera_pose
ros2 topic hz /swarm/D1/estimated_state
ros2 topic hz /swarm/desired_trajectory
ros2 topic info /swarm/desired_trajectory -v
ros2 service list
```

Camera ~30 Hz, GCS ~50 Hz, planner references ~50 Hz after planning, PID ~50 Hz. Compare `header.stamp`, actual capture age from `/swarm/D1/estimator_health` and controller timings; an arrival rate does **not** measure latency.

## Phase 4 — Test basic faults

Restart the launch with a simulated camera dropout:

```bash
ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle dropout_start:=10.0
```

At ~10 s after simulator startup, camera data stops for 2 s. Watch estimator health degrade / camera observation age grow, planner `BLOCKED` and control `BLOCKED` without new RC candidates. The synthetic plant switches to ideal hover after its timeout. **This is not a real emergency maneuver or safety certification**.

Restart and increase the toy plant acceleration lag:

```bash
ros2 launch swarm_integration simulation.launch.py drones:=4 task:=circle plant_lag:=0.15
```

Record the rise in tracking error and the actual failure reason. Do not disable safety gates simply to get a pretty animation.

## Phase 5 — Chaining and wave stop

By default, the planner requests stop after 8 seconds in WAVE, then enters `COMPLETE` (HOLD). Request a new formation using:

```bash
ros2 service call /swarm/request_line std_srvs/srv/Trigger "{}"
```

This is a new acquisition; planning runs on a worker. No old trajectory is forwarded while replanning. Full automatic recovery/formation reconfiguration after unexpected faults is intentionally not implemented.

## Phase 6 — Gazebo integration (next step, NOT included yet)

After the first middleware run works, you can replace ONLY `plant_node` with your actual ROS Gazebo drone models/plugins, leaving these interfaces unchanged:

- Publish each drone's calibrated camera-observed centre position on `/swarm/D*/camera_pose` with real capture stamps and measured covariance; produce it through the virtual camera or marker detector, **not directly from Gazebo ground truth**.
- Publish an equivalent barometer/altitude stream (`/swarm/D*/baro_sample`) and measured yaw (`/swarm/D*/imu_heading`); if the simulator can instead produce raw MSP frames, write the transport adapter and invoke `SwarmFusion.add_msp_frame`.
- Consume `/swarm/rc_candidates` in a **simulation-only** bridge and implement a *validated* actuator model or use a Gazebo motor/flight-controller plugin that truly supports the expected command semantics. The provided toy plant assumes an unvalidated RC mapping and cannot predict physical Pluto behavior.
- Publish `/swarm/D*/ground_truth` **only for metrics**, never for control.
- If Gazebo provides `/clock`, set `use_sim_time=true` on all ROS nodes and use consistent simulated-time stamp semantics. Test clock reset, pause, and replay behavior.
- Do not create all ROS interfaces by guessing; confirm the simulator/plugin outputs, units, QoS and control surface first.

A physics-based Gazebo drone model is a **different verification level** from this supplied ROS Python plant. The ZIP does not contain a Pluto URDF/SDF or motor plugin.

## Deliverables to send back to swarm software team

Share: (a) terminal log from 4-drone circle, 10-drone circle and 10-drone line; (b) `/swarm/metrics` JSON after WAVE starts; (c) `control_status` BLOCKED reason if any; (d) plots or rosbag2 of reference versus estimated versus ground-truth trajectory and physical sample age; (e) `ros2 topic hz` outputs; (f) RViz screenshots; (g) CPU usage and 50-Hz controller callback P95/P99 timing. A successful build alone is **not** sufficient.

Suggested bag command (while simulation runs):

```bash
ros2 bag record /swarm/formation_status /swarm/control_status /swarm/metrics /swarm/desired_trajectory /swarm/D1/estimated_state /swarm/D1/ground_truth /swarm/D1/camera_pose /swarm/D1/estimator_health
```

## If something fails

- `No module named rclpy`: source the ROS install and use ROS' Python interpreter (Ubuntu system Python).
- No `desired_trajectory`: inspect `/swarm/formation_status`; waiting for fresh estimates or planning worker can be normal.
- `ESTIMATOR_NOT_FLIGHT_READY`: inspect physical `age_s`, covariance and warm-up; do not force true.
- `ESTIMATOR_HEALTH_STALE`/`OBSERVATION_AGE_UNKNOWN`: inspect `/swarm/D1/estimator_health` JSON; check the exact documented keys.
- `REFERENCE_EXECUTION_TIME_MISMATCH`: controller and planner must share `command_delay_s=0.03`; check both headers and clock domain.
- `CONTROL_DEADLINE_MISSED`: controller must finish inside 20 ms at 50 Hz; measure scheduler/CPU and algorithm cost. This is especially important for 10 drones.
- `POSITION_HOLD_UNINITIALIZED` or `CONTROL_LOOP_GAP`: inspect callback jitter, controller timing and rates.
- `Unsafe actual separation`: the planner or controller correctly refused an unsafe condition; inspect predicted and true states rather than overriding it.
