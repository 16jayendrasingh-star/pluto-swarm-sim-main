# v4 architecture (for teammates)

## Data flow

```
                         /clock (simulated time, published by the plant)
 v4_plant_node ───────────────────────────────────────────────────────────────┐
   │  /sim/truth_poses (camera only)                                          │ rc_candidates
   ▼                                                                          │
 v4_rgbd_camera_node ──color/depth images──> v4_perception_node               │
                                               │ /swarm/perception/detections  │
 plant ──baro_sample, imu_heading──────────┐   ▼                              │
                                           └> estimator_node ──estimated_state, estimator_health, heading
                                                   │                          │
                                                   ▼                          │
                                            v4_executive_node                 │
                                                   │ /swarm/mission_trajectory│
                                                   ▼                          │
                                            v4_supervisor_node  (safety gate) │
                                                   │ /swarm/desired_trajectory, /swarm/formation_status
                                                   ▼                          │
                                            controller_node ──────────────────┘
                                              /swarm/rc_candidates, /swarm/control_status
```

Side channels: executive → `/swarm/arm_cmd`, `/swarm/supervisor_request`, `/swarm/mission_status`;
supervisor → `/swarm/supervisor_status`, `/swarm/arm_cmd` (disarm); plant → `/swarm/<id>/telemetry`;
controller → `/swarm/control_status` (read by executive and supervisor).

**Truth boundary:** ground truth goes only to the camera renderer, the plant's own barometer model, and
metrics/logger. The estimator, executive, supervisor, planner and controller never read truth.
`hide_camera:=true` must end in `PREFLIGHT_REJECTED`; that is the anti-leak test.

## Nodes

| Node (file in `nodes/`) | Wraps | In | Out |
|---|---|---|---|
| `v4_plant_node` | `simulation.rigid_body.RigidBodyQuad` ×N | `rc_candidates`, `arm_cmd`, `mission_status` | `/clock`, `/sim/truth_poses`, `<id>/ground_truth`, `<id>/baro_sample`, `<id>/imu_heading`, `<id>/telemetry`, `plant_status` |
| `v4_rgbd_camera_node` | `simulation.rgbd_camera` + calibration | `/sim/truth_poses`, `mission_status` | `/camera/rgbd/{color,depth}/image_raw`, `camera_info`, `estimated_calibration`, `status` |
| `v4_perception_node` | `state_layer.rgbd_perception` | images, `estimated_calibration` | `/swarm/perception/detections`, `<id>/camera_pose`, `/camera/rgbd/overlay`, `perception/status` |
| `estimator_node` (`v4_mode:=true`) | `state_layer.fusion.SwarmFusion` | detections, `baro_sample`, `imu_heading` | `<id>/estimated_state`, `<id>/estimator_health`, `<id>/heading` |
| `v4_executive_node` | `planner.mission.SwarmPlanner`, `IdentityMonitor` | estimates, perception/camera/plant/supervisor/control status | `mission_trajectory`, `mission_status`, `supervisor_request`, `arm_cmd` |
| `v4_supervisor_node` | `controller.supervisor.FaultSupervisor` | mission trajectory, estimates, telemetry, control status, requests | `desired_trajectory`, `formation_status`, `supervisor_status`, `arm_cmd` |
| `controller_node` (`controller/ros_node.py`) | `controller.core.SwarmController` | estimates, health, heading, `desired_trajectory`, `formation_status` | `rc_candidates`, `<id>/rc_candidate`, `control_status` |
| `metrics_node`, `logger_node` | — | truth + estimates | `/swarm/metrics`, markers, run folder with CSV/summary |

Payload types: most status/command topics are JSON in `std_msgs/String` (a temporary contract, see
`nodes/v4_common.py` docstring for the full list); trajectories are `MultiDOFJointTrajectory`;
state is `nav_msgs/Odometry`; images are `sensor_msgs/Image`.

## Mission phases (executive)

`WAIT_SENSORS → DISCOVER → TAKEOFF → SETTLE → PLAN → ACQUIRE ⇄ RECOVERY → WAVE → COMPLETE → (TRANSITION → …) → LAND → DONE`

- **WAIT_SENSORS:** camera, perception, supervisor and controller must all be live, plus 2 s settling.
- **DISCOVER (preflight):** 5 consecutive frames with all markers; σ < 2.5 cm; ground spacing ≥ 0.84 m;
  inside geofence; on the ground; formation fits the camera FOV. Otherwise `PREFLIGHT_REJECTED`.
- **TAKEOFF:** staggered arming (0.6 s apart), trapezoidal climb at 0.3 m/s, `IdentityMonitor` checks that the
  drone commanded is the marker that rose; mismatch → land.
- **SETTLE → PLAN:** stable for 0.5 s, then Hungarian slot assignment + 3D A* on a worker thread while hover refs go out.
- **ACQUIRE / WAVE / COMPLETE:** planner setpoints; wave for `wave_seconds`; `RECOVERY` does a local replan.
- Planner `BLOCKED` / `REPLAN_REQUIRED` → `hold` request to the supervisor; more than 3 resumes → land.
- Writes `mission_v4_n<N>_report.json` at the end.

## Supervisor modes

Swarm: `CONTINUE → HOLD → LAND` (latched). Per drone: `NOMINAL / HOLD / LAND / DISARMED`, plus (v5) an authority
`CLOSED_LOOP / FALLBACK / FALLBACK_CTRL / NO_LINK / OFF`: only `CLOSED_LOOP` drones go to the controller
(`/swarm/desired_trajectory` may name a subset), the supervisor publishes its own fallback RC for the others on
`/swarm/rc_candidates`, and `/swarm/formation_status.rc_owner` says who owns each drone's RC.
Disarm only after touchdown, one drone tumbling > 60° for 0.3 s, flyaway for 0.3 s, or crashed on the ground.
Controller blocked ≥ 0.5 s (leaky time accumulator) → HOLD; ≥ 2 s → LAND; 1.5 s continuously → supervisor fallback RC.
The controller node lands every drone if `/swarm/formation_status` (supervisor heartbeat) stops for 0.5 s.
Mission references older than 0.08 s are not forwarded. Details: [FAILSAFE_SUPERVISOR.md](FAILSAFE_SUPERVISOR.md).

## Timing rules (why things look the way they do)

- **Plant is the clock master.** `/clock` advances only with physics steps actually taken, so a host stall (WSL2 pauses
  1–2 s about once a minute) pauses the simulation instead of looking like a sensor gap. Plant runs with
  `use_sim_time:=false`; **every other node must use `use_sim_time:=true`**.
- `real_time_factor` (launch default 0.5) gives the Python vision pipeline time so its compute delay in *simulated* time
  stays within the modelled 55 ms sensor latency.
- **Command delay 0.03 s.** The estimator predicts state to `t+0.03`, the planner generates the reference for `t+0.03`,
  the controller computes the command for `t+0.03`. The controller must not extrapolate that delay a second time.
- Frames are stamped with the capture time of the truth sample they show; the estimator applies measurements at
  capture time (fixed-lag replay), not arrival time.
- Rates: physics 100 Hz; truth/heading 50 Hz; baro/telemetry 20 Hz; camera 20 Hz; estimator, executive,
  supervisor and controller inner loop 50 Hz; controller position loop 10 Hz.

## Where to change what

| Want to change… | Edit |
|---|---|
| Formation / wave / collision-avoidance logic | `planner/` |
| Fusion filter, detection quality, height estimate | `state_layer/` |
| Gains, safety QP, RC mapping | `controller/core.py`, launch params |
| Drone physics, link delay, faults | `simulation/rigid_body.py`, `nodes/v4_plant_node.py` |
| Mission sequence, preflight, takeoff, resume | `nodes/v4_executive_node.py` |
| Hold/land/disarm rules | `controller/supervisor.py` (logic), `nodes/v4_supervisor_node.py` (wiring) |
| A topic, QoS or message field | the node file in `nodes/` plus `nodes/v4_common.py` |
| Launch arguments / parameters | `launch/v4_mission.launch.py` |

## Known limits (details in `docs/v4_reference/STATUS_AND_LIMITATIONS.md`)

- Simulation only; do not route `/swarm/rc_candidates` to hardware.
- All `QuadParameters` and RC-mapping numbers are provisional; Pluto firmware failsafe behaviour is assumed.
- Yaw is not estimated from vision (IMU heading is used).
- `flight_ready` in estimator health is a controller input gate, not an airworthiness check.
