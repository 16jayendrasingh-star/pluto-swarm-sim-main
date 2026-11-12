# Integration audit: what is truly ready and what is not

## Review of uploaded archives

**Planner**: validated reference data contract (4–10 drones, formation acquisition, local circle/line wave, phase corrections, health/separation gates); asynchronous worker wrapper added to avoid blocking its ROS reference timer while Hungarian/A* runs. Wrapped algorithm source unchanged.

**GCS V3**: actual `SwarmFusion` Kalman-based estimator instantiated for N drones; camera-centre map positions and simulated altimeter samples converted into its native sensor packets; full 6x6 covariance and real sample age published. Wrapped source unchanged. Critically, original GCS V3 does **NOT** produce a live yaw signal, so the simulation provides `imu_heading` separately; actual heading must be sourced from verified sensors/MSP and transformed/calibrated.

**PID V2.1**: original ROS2 controller subscribes to the exact newly published `Odometry`, health JSON, heading, formation status and trajectory; published output remains `SAFE_CANDIDATE` and RC previews, never a hardware command. Original PID source unchanged. `hover_rc=1500`, RC scales and signs are unvalidated placeholders.

**Interface points resolved**:
- Planner and PID both consume GCS predicted position/velocity; no double prediction of the 30 ms command lead.
- Planner trajectory `header.stamp` is execution time; PID accepts that frame and one trajectory point for all N.
- `nav_msgs/Odometry.child_frame_id=map`: the velocity is **world-frame**, not body-frame; standard ROS conventions require explicit attention here.
- ROS `flight_ready` in simulation means the estimator passed freshness/uncertainty warm-up checks only.
- Upstream `ControllerNode` requires valid camera and height *source ages*, not simply fresh 50-Hz estimates; new estimator health includes the `age_s` map.
- Mission status `COMPLETE` still produces HOLD setpoints and is treated by PID as active.

## Simplifications and limitations

1. ROS 2 **was not installed in the packaging runtime**, so `colcon build`, `rclpy` callbacks, multi-process timer jitter, DDS discovery/QoS and RViz GUI **were not executed**. Python sources were compiled, the shared algorithms executed via the offline closed-loop harness, and Python unit tests ran. The ROS teammate must do the first true ROS runtime verification.
2. The included plant is a first-order acceleration-lag **point mass**, not Gazebo, not a quadrotor attitude/motor model, not a MagisV2 flight model. Initial drones are already airborne and separated.
3. Synthetic camera output gives each drone's map-frame centre directly. There is no RGB-D rendering, OpenCV marker detection, ID association, occlusion or camera calibration in this simulator. This isolates the estimator's measurement fusion from vision detection.
4. Barometer is simulated height/vario with additive bias, NOT true pressure or on-board MSP packet transport. GCS V3's MSP parser is retained and needs a real telemetry adapter after device verification.
5. Fixed yaw zero and simulated instantaneous heading. Real heading is not reconstructed from GCS camera measurements; calibrated yaw/roll/pitch conventions are pending.
6. Command mapping is a nominal invertible preview used by PID and the toy plant; real thrust/tilt/yaw response is uncalibrated. Do not connect to physical motors.
7. The PID uses coupled safety optimization; its runtime can grow with N. 50-Hz deadlines may be missed in a real ROS Python process, especially for 10 drones; measure callback P99.
8. ROS clock is wall clock, not Gazebo /clock. For Gazebo, all nodes must opt into simulated time and handle clock resets; use a dedicated test before relying on time stamps.
9. The current basic safety behavior blocks references/RC previews when unsafe, with synthetic ideal hover on timeout. Physical recovery/hover/land/kill is intentionally deferred and **not implemented**.
10. Downwash distances, speed/acceleration limits, camera rate, simulated transport lag, PID gains, reaction and clearance margins are provisional. They must be tuned from hardware and competition constraints.
11. The GCS filter publishes a predicted state at `control_time`, plus covariance, so position sigma is checked as an execution-time uncertainty; no second full command-lead extrapolation is applied. Relative timing errors (message arrival jitter) are still possible.
12. There is no obstacle geometry, dynamic obstacle detection, drone failure takeover, or collision avoidance certifiable by this simple test. The planner's nominal static geometry and controller prospective separation gates are only model-based safeguards.
13. Health/status JSON and Vector3 baro are convenience ROS contracts; typed messages/QoS and actual sensor drivers should replace these for flight.

## Review verdict

All three source algorithms can be wired together and command a *synthetic* 4–10 drone plant without replacing their mathematical cores. This is appropriate for the first ROS integration run and interface debugging, **not** for claims of real swarm flight readiness.
