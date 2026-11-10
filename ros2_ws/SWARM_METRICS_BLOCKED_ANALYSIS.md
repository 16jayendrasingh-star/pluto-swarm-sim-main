# Swarm Telemetry & Root-Cause Failure Analysis

This report documents and analyzes the telemetry data captured from `/swarm/metrics` during the ROS 2 simulation run.

The complete dataset has been parsed and exported to:
- **JSON Format**: [`/home/joker/ros2_ws/swarm_telemetry_metrics.json`](file:///home/joker/ros2_ws/swarm_telemetry_metrics.json)
- **CSV Format**: [`/home/joker/ros2_ws/swarm_telemetry_metrics.csv`](file:///home/joker/ros2_ws/swarm_telemetry_metrics.csv)

---

## 1. Executive Summary

During execution, the swarm successfully initialized, estimated its state, and transitioned through the initial lifecycle phases:
`WAITING_FOR_GCS` $\longrightarrow$ `PLANNING` $\longrightarrow$ `ACQUIRE` $\longrightarrow$ `BLOCKED`

### What Happened:
1. **Initial Acquisition was Clean**: At $t = 5.0\text{ s}$ (`ACQUIRE`), initial tracking error was only **$7.0\text{ mm}$** ($\text{RMSE} = 0.0070\text{ m}$) with **$1.0\text{ cm}$** GCS estimation accuracy.
2. **Safety Boundary Breach**: At $t = 6.0\text{ s}$, drones **D3** and **D2** accelerated on converging paths toward their designated formation slots.
3. **Trigger Event**: The planner safety supervisor detected:
   ```
   [INFO] [swarm_trajectory_planner]: Planner state: BLOCKED Predicted actual collision risk D3/D2 in 0.150s (constant velocity)
   ```
4. **Physical Separation Dropped**: Minimum inter-drone separation collapsed from $0.57\text{ m} \to 0.36\text{ m} \to 0.111\text{ m}$ ($11.16\text{ cm}$), well below the minimum physical safety threshold ($0.35\text{ m}$).
5. **Tracking Error Escalation**: Once `BLOCKED` latched, the flight controller suppressed RC candidate actuation to avoid an airborne impact. Because the drones halted/failsafed while the desired formation trajectory progressed, `tracking_rmse_m` grew steadily to **$1.928\text{ m}$** and `max_position_error_m` reached **$3.225\text{ m}$**.
6. **State Estimation Remained Pristine**: Throughout the entire sequence, `gcs_rmse_m` remained constant between **$9.3\text{ mm}$ and $10.4\text{ mm}$**, proving that the EKF and sensor fusion pipeline functioned with high accuracy.

---

## 2. Chronological Telemetry Breakdown

```mermaid
sequenceDiagram
    autonumber
    participant GCS as GCS Estimator V3
    participant PLAN as Trajectory Planner
    participant CTRL as Cascaded Controller
    participant SIM as PyBullet Physics

    Note over GCS,SIM: Phase: WAITING_FOR_GCS
    SIM->>GCS: Raw Camera & Barometer data
    GCS->>PLAN: EKF States converged (RMSE ~1cm)
    
    Note over PLAN: Phase: PLANNING
    PLAN->>PLAN: Hungarian Slot Assignment (D1:1, D2:2, D3:0, D4:3)
    PLAN->>CTRL: Phase: ACQUIRE (Tracking RMSE = 7mm)
    
    Note over PLAN,SIM: Collision Prediction Triggered!
    PLAN->>PLAN: D3 & D2 separation drops to 0.11m (risk in 0.150s)
    PLAN->>CTRL: Transition to BLOCKED
    Note over CTRL: RC preview suppressed to prevent collision
    Note over SIM: Drones hold / halt; Reference continues
    Note over GCS,SIM: Tracking RMSE climbs to 1.928m
```

---

## 3. Key Telemetry Progression Table

| Time (s) | Phase | Tracking RMSE (m) | Max Pos Error (m) | GCS RMSE (m) | Min Separation (m) | Controller Status | Notes / Events |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `0.0` | `WAITING_FOR_GCS` | *null* | *null* | *null* | *null* | `BLOCKED: 45` | Waiting for EKF lock |
| `1.0 - 4.0` | `PLANNING` | *null* | *null* | `0.0089 - 0.0104` | `0.570` | `BLOCKED: 245` | Hovering, computing minimum-jerk slots |
| `5.0` | `ACQUIRE` | **`0.0070`** | **`0.0090`** | `0.0102` | `0.570` | `SAFE: 5, BLOCKED: 290` | Motion begins smoothly |
| `6.0` | **`BLOCKED`** | `0.1190` | `0.1800` | `0.0100` | **`0.361`** | `SAFE: 38, BLOCKED: 307` | **D3/D2 collision predicted in 0.150s** |
| `7.0` | `BLOCKED` | `0.2005` | `0.3710` | `0.0101` | **`0.1116`** | `SAFE: 38, BLOCKED: 357` | Separation reaches minimum (11.16 cm) |
| `10.0` | `BLOCKED` | `0.4305` | `0.9477` | `0.0095` | `0.1116` | `BLOCKED: 507` | RC outputs suppressed |
| `20.0` | `BLOCKED` | `1.1408` | `2.3102` | `0.0098` | `0.1116` | `BLOCKED: 1207` | Stationary drones vs. advancing trajectory |
| `30.0` | `BLOCKED` | `1.6000` | `3.0018` | `0.0096` | `0.1116` | `BLOCKED: 1657` | Steady divergence |
| `50.0` | `BLOCKED` | **`1.9278`** | **`3.2253`** | **`0.0094`** | `0.1116` | `BLOCKED: 2400+` | Simulation stopped by user |

---

## 4. Root-Cause Analysis

### Cause 1: Path Crossing During Transition (Hungarian Matching Geometry)
During the slot assignment step:
```
Planned: {'slot_assignment': {'D1': 1, 'D2': 2, 'D3': 0, 'D4': 3}, 'planned_transition_end_s': 2.51}
```
The straight-line minimum-jerk paths from the drones' initial takeoff positions to their assigned circle perimeter slots intersected in both space and time between **D2** and **D3**.

### Cause 2: Runtime Predictive Safety Gate Triggered
In [`mission.py`](file:///home/joker/ros2_ws/interiit_integrated/InterIIT_Swarm_ROS2_Integrated/src/swarm_integration/swarm_planner/mission.py#L97):
```python
hard = c.physical_sep_m + c.safety_sigma_factor * sigma + closing * c.reaction_time_s
```
* Minimum physical safety distance: $d_{\text{phys}} = 0.35\text{ m}$.
* When D3 and D2 approached each other at high velocity, their closing speed multiplied by reaction time projected an imminent collision within $0.150\text{ s}$.
* The planner immediately changed status from `ACQUIRE` to `BLOCKED`.

### Cause 3: Safety Failsafe Design (Why RMSE Grew)
The system is intentionally engineered with safety priority:
* Under `BLOCKED`, the controller **refuses to publish fabricated or unsafe RC commands**.
* Instead, it cuts or locks motor candidates.
* Because the PyBullet plant stopped flying the trajectory while the reference generator in `metrics_node` continued comparing against the intended trajectory, the mathematical RMSE rose monotonically to the formation radius distance ($~1.92\text{ m}$).

---

## 5. Solutions & Preventive Adjustments

To prevent the `BLOCKED` collision latch and allow the swarm to complete the circular traveling wave:

### Fix A: Increase Planning Separation & Transition Time
In the planner launch configuration, give the drones more time to transition smoothly without high closing speeds:
Increase transition time from `2.51 s` to `5.0 s`.

### Fix B: Stagger Takeoff Altitudes (Altitude Deconfliction)
Assign slightly different cruise altitudes during transition:
* $D_1, D_3$: $z = 0.9\text{ m}$
* $D_2, D_4$: $z = 1.2\text{ m}$
Once all drones reach their XY slot coordinates, they descend/ascend to the nominal formation height ($1.0\text{ m}$). This guarantees $0.3\text{ m}$ vertical clearance regardless of horizontal path crossing.

### Fix C: Enable Altitude-Differentiated APF / Waypoints
Ensure the Hungarian matching cost matrix includes an anti-crossing penalty term:
$$C_{ij} = \|p_i - s_j\|^2 + \lambda_{\text{cross}} \cdot \text{IntersectionCost}(i, j)$$
