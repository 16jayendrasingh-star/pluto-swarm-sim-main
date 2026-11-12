# Swarm Top-Layer Planner V2: collision-checked formations + local phase recovery

**Inter IIT Tech Meet 15 — Drona Aviation / Pluto.** This package defines *where each drone should be at each intended execution time*. It does not implement cascaded PID, the estimator, the radio command adapter, or motor control. The standalone version needs only Python, NumPy and SciPy; the separately packaged ROS 2 version wraps this identical core.

## What changed from V1

1. **Removed the global worst-drone error gate** (`exp(-3.5*max(error)^2)` and phase-speed scaling). The shared wave time **never automatically pauses** due to a small or moderate tracking error.
2. **Added a centralized constrained local phase coordinator** (`phase_sync.py`). Each drone may receive a bounded local reference-time offset and speed correction. One lagging drone can advance slightly faster while others yield, without stopping the group. Multiple conflicting requests are resolved in one optimization, never by mutually conflicting peer messages.
3. **Ordinary position and velocity error remains the cascaded PID's job.** The coordinator estimates only errors *along the current trajectory* that are consistent with a timing/phase lag. No correction is applied if trajectory phase is not observable.
4. **Smoothed circle start** with a quintic angular-speed ramp to avoid an instantaneous velocity jump.
5. **Formation acquisition is still required before the wave.** Hungarian assignment from arbitrary measured initial positions, visibility/A* detours, temporal path validation, and staging remain. Independent adaptive transitions are now allowed in parallel after space-time validation; other moves are serialized if necessary.
6. **Preserved independent safety gates** (state age, covariance, actual separation, workspace, reference limits, and short-horizon predicted reference separation). Dangerous faults request external safety action rather than pretending the planner is a flight-certified collision controller.

## Data flow

```text
Per-drone state estimate (world ENU x,y,z,vx,vy,vz, sigma, timestamp, ID)
   |
   +--> Validate localization + actual separation + workspace
   |
   v
Mission request: line / circle (N=4..10)
   |
   +--> Choose feasible geometry (center, radius, orientation)
   +--> Hungarian assignment (global one-to-one squared-distance minimum)
   +--> Collision-aware paths: visibility graph / bounded A*, quintic timing
   +--> Parallel scheduling if pairwise trajectories remain disjoint
   +--> Pre-flight separation validation (time samples + speed bound)
   v
ACQUIRE -> every drone inside configurable formation tolerance + low velocity
   v
WAVE: common monotonic time; traveling Z wave; circle also revolves
   |
   +--> Nominal p,v,a for every drone at intended execution time
   +--> Estimate along-path time lag (p/v residual, with observability test)
   +--> Single constrained optimizer, local rate & offset per drone
   +--> Corrected p,v,a references + bounds/collision check
   v
Per-drone cascaded PID and independent safety supervisor (NOT INCLUDED)
```

**The mission coordinator does gate the *start* of the wave** until all assigned slots are acquired, within configurable tolerances. Once the wave is active, it does **not** continually gate the entire group's clock on one drone's PID tracking error.

## Nominal formations and waves

Line: slot `j` is at horizontal centre plus `(j-(N-1)/2)*spacing*[cos(theta),sin(theta)]`. Circle: angular slot `theta_j = theta0+2*pi*j/N`, radius at least `spacing/(2*sin(pi/N))`, center and orientation selected from feasible candidates. Hungarian assigns drone IDs to slots.

The nominal line/circle travelling wave uses a **common** time `t` and slot index `j`:

```text
Z_j(t) = z0 + A * quintic_ramp(t) * sin(omega_wave*t - 2*pi*j/N)
Circle: X_j(t) = Cx + R*cos(theta0 + 2*pi*j/N + psi(t))
        Y_j(t) = Cy + R*sin(theta0 + 2*pi*j/N + psi(t))
```

`psi(t)` is a smoothly accelerated common rotation angle. The independent phase coordinator is a *bounded correction* to this nominal common schedule, not N independent free-running clocks.

## Relative phase recovery — exact implementation

At each planning step, compute the nominal reference `(p_i^d,v_i^d,a_i^d)` for every drone. Estimate a **time lag in seconds** by projecting position/velocity residuals onto the nominal motion trajectory:

```text
lag_i = [ v_d·(p_d-p_actual_pred) + T_obs²*a_d·(v_d-v_actual) ]
        / [ ||v_d||² + T_obs²||a_d||² + eps ]
```

The result is noise-gated, filtered and bounded. It is deliberately zero for nearly stationary, unobservable trajectories; velocity error helps at vertical wave turning points.

Subtract the swarm mean lag, so equal lag across all drones is handled by PID and does **not** slow the global clock:

```text
r_i = lag_i - mean(lag)
g_i = sign(r_i) * clip[ 0.115*(exp(3.5*min(|r_i|/.25s,1)^2)-1), -0.24, +0.24 ]
preferred_i = g_i - mean(g) - 0.70*local_offset_i
```

The `3.5` comes from the proposed exponential error response, but **the error is normalized** first. Otherwise applying an exponent to raw metres² or seconds² is dimensionally arbitrary and gives an unpredictable response. All rates/offsets are bounded.

A **single centralized convex quadratic objective** chooses `u_i = 1 + d_i` (dimensionless local trajectory rate), minimizing disagreement with preferred rates, discontinuity from prior rates, drift from zero offsets, and unnecessary neighbor-rate differences. It enforces:

- `sum(d_i) = 0` — **average swarm rate remains 1**; the nominal shared clock does not slow to follow the worst drone.
- `0.76 <= u_i <= 1.24` — bounded per-drone rate changes.
- Rate slew `|d_i(k+1)-d_i(k)| <= 0.55*dt` — avoids abrupt local timing changes.
- `|local_offset_i| <= 0.15 seconds`, including anticipatory braking before saturation.
- On circle: cyclic neighbor angular order and **minimum nominal horizontal chord separation** at the next update, assuming the configured circle radius and clearance.

The last constraint is **not** a guaranteed physical collision-avoidance barrier. The formation reference also passes the runtime separation/limits check. Actual motion and uncertainty require independent flight safety and controller watchdogs.

Each drone's local virtual time becomes `t_i = t + local_offset_i`. The planner evaluates its line Z wave, or circle XY+Z reference, at `t_i`; the common Z amplitude ramp and start time remain shared. Velocity/acceleration are differentiated with the local rate and its derivative. Because offsets are bounded and restored toward zero, the designed travelling-wave phase order is retained within an explicit deviation budget.

### Why competing requests cannot deadlock the phase coordinator

Drones **do not** send each other speed commands. The GCS collects all lag estimates and solves **one** constrained optimization for a single coherent set of rates. One drone's desired speed-up is allocated together with the neighbors' slowdowns, and the circle's angular-order constraints are checked before publication. If constraints are infeasible, the planner reports `REPLAN_REQUIRED`; it does not silently publish contradictory or unsafe setpoints. Repeated saturation produces `sync_degraded=true` telemetry so a supervisor can decide whether to change the mission.

A multi-agent *path-planning* deadlock is different: one drone can physically occupy another's required slot. The acquisition planner still handles that through alternate detours, time reservation and staging; it can reject an infeasible formation.

## Output to cascaded PID

Every successful `step(now)` yields per-drone references:

```text
{
  drone_id,
  t_execution: now + control_lead_s,
  position_m: [x_d,y_d,z_d],
  velocity_m_s: [vx_d,vy_d,vz_d],
  acceleration_m_s2: [ax_d,ay_d,az_d],
  mission_state: ACQUIRE | WAVE,
  phase_rad
}
```

Global status info includes `nominal_wave_speed_fraction=1.0`, `local_phase_rates`, `local_time_offsets_s`, `relative_lags_s`, `sync_degraded`, and slot IDs. Normal PID correction is separate; no RC signals are emitted.

## Start and run

```bash
python -m pip install -r requirements.txt
python -m pytest tests -q
python -m examples.phase_recovery_demo
python -m swarm_planner.simulate --drones 4 --task both --duration 30
python -m swarm_planner.simulate --drones 10 --task circle --duration 35
python -m swarm_planner.simulate --drones 10 --task line --duration 65
```

Simulation uses an **idealized tracking follower** and is not evidence of physical safety. No ROS needed for this standalone package. See `examples/interface_demo.py` for the PID-facing function call. Inputs MUST be real, distinct, synchronized world-frame estimates; do not use duplicated synthetic start positions.

### Safety assumptions and limitations

- Problem statement does not prescribe an exact numeric 20 cm minimum. Defaults (`physical_sep=0.35m`, `planning_clearance=0.50m`, `nominal_spacing=0.56m`) are illustrative engineering settings **not certified on Pluto**.
- The current planner has *reference* collision checks, short-horizon actual separation checks, and a vertical downwash heuristic. It does **not** include actuator-aware control barrier functions or verified evasive trajectories. Any `BLOCKED`/`REPLAN_REQUIRED` output carries **no setpoints**; the independent downstream flight controller MUST react safely to missing references with a watchdog. Silence is not an emergency braking command.
- The phase solver addresses moderate along-track timing error, not gross position error, external obstacles, failed motors, or lost localization. It does not guarantee the PID can physically track a faster reference.
- Geometry search is approximate. Hungarian minimizes slot assignment distance for a chosen geometry, **not** collision risk. The separate path planner is conservative and can still fail or stage moves.
- Ten-drone line acquisition may remain slow in crowded starts; the test scenario takes approximately 57s with the independent-move parallelization. This is not a time-optimal joint MAPF solution.
- The `local_speed_fraction=0.24`, 0.15s local offset, wave parameters, rates, and all safety margins are tunable illustrative defaults. They need repeated hardware and closed-loop PID tests. The entire choreography should start only after tracking quality and control authority have been validated.
- ROS 2 integration is **syntax/test-package verified**, not ROS-runtime/flight tested in this environment.

## Source files

- `swarm_planner/geometry.py` — line, circle, Hungarian.
- `swarm_planner/paths.py` — visibility/A*, quintic paths, space-time collision checks, parallel/adaptive staging.
- `swarm_planner/phase_sync.py` — exp(3.5 r²) gain, centralized constrained phase allocation, anti-deadlock.
- `swarm_planner/mission.py` — mission lifecycle, references, sensor/readiness gates, output checks.
- `swarm_planner/models.py` — world-frame time-stamped interfaces and config.
- `swarm_planner/simulate.py` — synthetic follower simulation.
- `tests/` — regression, formation, multi-lag/lead, deadlock and boundary tests.

## Additional required for deployment

Verified position/velocity PID, independent safety supervisor (including collision-evasion/land/fail-safe authority), calibrated camera and telemetry delays, ROS 2 end-to-end timing, boundary setup and actual Pluto flight tests. Do not use this planner alone to fly drones.


---

## V2.1 verification fixes (this revision)

Found by independent verification against a lagged / noisy / latency-affected follower (not the idealized one):

| # | Problem found | Fix |
|---|---|---|
| 1 | `step()` plans synchronously (up to ~9 s for N=10 line). The next real-time call then saw dt>0.3 s and latched `BLOCKED`. Hidden in simulation because it uses virtual time. | The first step after planning treats an oversized dt as a planning stall (dt=0). New `plan_now(now)` lets you plan *before* starting the control loop. |
| 2 | Runtime separation gate was 0.50 m = planning clearance, only 2 cm under planned transit separation and 6 cm under line spacing. 1.2 cm sensor noise latched `BLOCKED` within seconds (line N=4/7). | Gate = `physical_sep + 3*sigma + closing*t_react + runtime_gate_pad_m(0.06)` (~0.46 m) with a 0.10 s debounce for soft violations; a hard floor (`physical_sep + 3*sigma`) still trips immediately. `check()` asserts the gate stays below planning clearance. |
| 3 | `COMPLETE` was never assigned and there was no stop API: after one assignment the planner could not run the next (line -> circle). | `stop()` ramps Z amplitude and circle rotation to zero (quintic), then `COMPLETE` and the final formation is **held** (`mission_state='HOLD'`). `request()` can then start the next task, seeded from the held pose (no setpoint seam). |
| 4 | Circle radius could not be chosen. | `request('circle', radius=R)` and `request('line', spacing=S)`; validated for N, clearance and arena. |

Typical sequence for real flights:

```python
planner.request('line');   planner.plan_now(now)      # plan while hovering
... loop: planner.step(now) -> setpoints to PID ...
planner.stop()                                         # ramps down, then status == 'COMPLETE' (hold)
planner.request('circle', radius=1.0); planner.plan_now(now)
```

`python -m swarm_planner.simulate --drones 6 --task sequence --noise 0.012` runs line -> stop -> circle.

### Known limitations (unchanged, verified)
- Start altitudes far from `hover_z` can make the N=10 *line* plan fail (2 of 6 random mixed-altitude starts); failure is explicit (`BLOCKED`, reason string). Take all drones to `hover_z` first.
- N=10 line acquisition is serialized (~57 s).
- `BLOCKED` / `REPLAN_REQUIRED` remain terminal and emit no setpoints (external watchdog required).
- Line spacing 0.56 m leaves ~10 cm under the runtime gate; consider `spacing=0.65-0.70` for hardware.

### Usage: one task, N drones, fixed arena
Line and circle are **separate missions**. Pick one and N (4-10):

```bash
python -m swarm_planner.cli                         # prompts for task and N
python -m swarm_planner.cli --task line --drones 8
```
The arena (`PlannerConfig` x/y/z limits, default 6 x 6 m) is fixed and independent of N. N only sets formation size:
line length = (N-1) x 0.56 m (1.7 m at N=4 to 5.0 m at N=10); circle radius = 0.56/(2 sin(pi/N)) + 0.03 m, i.e. a function of N only
(0.43, 0.51, 0.59, 0.68, 0.76, 0.85, 0.94 m for N=4..10; override with `request('circle', radius=R)`).
`stop()` / `COMPLETE` and line->circle chaining are optional and not needed for single-task use.


## Correctness patch (9 November 2026)

See [PATCH_NOTES.md](PATCH_NOTES.md) for the new path, ring-order, phase-braking, acquisition and HOLD corrections, tests and limitations.
