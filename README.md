# Pluto Swarm Simulation — `chayan_ws`

This branch contains the ROS 2 integrated simulation workspace in
[`ros2_integrated/`](ros2_integrated/).

## Build and run

```bash
cd /home/luffy/ros2_integrated && source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash && ROS_DOMAIN_ID=92 ros2 launch swarm_integration v4_mission.launch.py drones:=10 task:=circle seed:=101 gui:=true physics_engine:=pybullet controller_profile:=baseline_pid dob_mode:=full filter_type:=hybrid-warmup transition_planner:=cbs wave_seconds:=20.0 wave_period_s:=4.0 wave_amplitude_m:=0.2 circle_radius_m:=1.0 orbit_period_s:=9.666438934 real_time_factor:=1.0 compute_deadline_s:=0.08 vision_pacing:=true show_paths:=true trail_len:=300 rviz:=true path_markers:=true log_dir:=/home/luffy/swarm_sim_logs/fixed_10drone wind_x:=1.44 wind_y:=1.65 gust_sd_mps:=0.04
```

The command uses a strong steady wind. Use smaller values such as `wind_x:=0.28 wind_y:=-0.24` for the default realism profile.

## How this differs from `new_ps` / `main`

| Area | `new_ps` / `main` | `chayan_ws` integrated workspace |
|---|---|---|
| ROS version | Documents ROS 2 Jazzy | Built and run with ROS 2 Humble |
| Source layout | `src/swarm_v4` standalone package | `ros2_integrated/src/swarm_integration` and `swarm_cascaded_controller` ROS packages |
| Runtime | Scenario/mission scripts | Separate camera, perception, estimator, executive, supervisor, controller, plant, metrics and logger nodes |
| Simulation clock | Main project timing flow | Vision-paced `/clock` prevents slow RGB-D processing from becoming false sensor staleness |
| Physics and disturbances | v4 simulation framework | PyBullet 6-DoF plant with RC delay/loss, motor lag, mass/hover mismatch, barometer model, wind and gust parameters |
| Planner | Main project planner flow | CBS transition option with continuous-path validation and rejected-path visualization |
| Visual tools | Main project views and logs | PyBullet desired/actual trails, RViz markers, self-contained dashboard with 3D trajectories and tracking/estimation errors |
| Safety recovery | Main project safety flow | Fresh hold-reference timestamps and learned short-gap hover trim so planning/timing gaps do not cause artificial descent |

This is simulation-only code. It does not include a real-drone command bridge.
