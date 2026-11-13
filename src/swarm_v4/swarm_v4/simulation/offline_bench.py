"""No-ROS closed-loop smoke test using THE actual three algorithms.

Simple plant, synthetic camera and baro; NOT a Pluto flight-validation test.
Legacy v3 integration smoke test (superseded by swarm_mission).

WHAT THIS FILE DOES:
  Legacy no-ROS smoke test that runs the real planner, estimator and controller together against the
  simple point-mass plant and a synthetic camera/barometer. Quick check that nothing is badly broken.
"""

from __future__ import annotations
import argparse, json, math, time
from collections import Counter
import numpy as np
from swarm_v4.state_layer.fusion import SwarmFusion
from swarm_v4.state_layer.filter_core import Packet
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import DroneState, PlannerConfig
from swarm_v4.controller.core import SwarmController, Config, State, Reference, Heading
from .plant import SimplePlant, initial_positions, rc_to_world_accel


# Run the closed loop for a few seconds and return tracking/separation metrics.
def simulate(n=4, task='circle', seconds=12.0, seed=22, dt=0.02, acquisition_schedule='parallel'):
    ids = [f'D{i+1}' for i in range(n)]
    rng = np.random.default_rng(seed)
    plants = {d: SimplePlant.create(p) for d, p in zip(ids, initial_positions(n))}
    fusion = SwarmFusion(ids, whycon_weight=0.0, use_imu_accel=False)
    planner = SwarmPlanner(PlannerConfig(acquisition_schedule=acquisition_schedule))
    ctl = SwarmController(Config())
    t0 = 100.0
    camera_next = t0
    baro_next = t0
    command = {d: np.zeros(3) for d in ids}
    counts = Counter()
    phases = Counter()
    errors = []
    est_errors = []
    min_sep = math.inf
    max_sigma = math.inf
    reason = ''
    plan_done = False
    wave_started = None
    last_ref = None
    planned_at = None
    ticks = int(seconds / dt)
    core_timings = []
    loop_timings = []
    for k in range(ticks):
        tick_wall_start = time.perf_counter()
        t = t0 + k * dt
        if t + 1e-9 >= camera_next:
            camera_next += 1 / 30
            for d, p in plants.items():
                actual = p.p - p.v * 0.02
                meas = actual + rng.normal(0, [0.006, 0.006, 0.008])
                fusion.add_camera_detection(
                    d, t_capture=t - 0.02, t_receive=t, point_map_m=meas, sigma_m=(0.006, 0.006, 0.008), now=t
                )
        if t + 1e-9 >= baro_next:
            baro_next += 1 / 20
            for d, p in plants.items():
                h = float(p.p[2] - 0.10 * p.v[2] + 0.065 + rng.normal(0, 0.045))
                fusion.swarm.add(
                    d, Packet('baro', t - 0.10, t, (math.nan, math.nan, h), (0.05, 0.05, 0.045), seq=fusion._next()), t
                )
        fused = {d: fusion.get_state(d, t, command_delay_s=0.03) for d in ids}
        for d in ids:
            s = fused[d]
            max_sigma = min(max_sigma, float(max(s.pos_sigma)))
            planner.update(DroneState(d, s.position, s.velocity, s.raw.control_time, float(max(s.pos_sigma)), s.status))
            est_errors.append(float(np.linalg.norm(s.position - plants[d].p)))
        ready = t - t0 > 0.6 and all(
            s.status in ('TRACKING', 'PREDICTED')
            and max(s.pos_sigma) < 0.026
            and s.raw.freshness.get('xy', math.inf) < 0.13
            for s in fused.values()
        )
        if ready and not plan_done:
            planner.request(task, ids=ids)
            plan = planner.plan_now(t)
            plan_done = True
            planned_at = t - t0
            if plan.status != 'ACQUIRE':
                reason = 'PLANNING: ' + str(plan.info)
                break
        if plan_done:
            out = planner.step(t)
            phases[out.status] += 1
            if out.status == 'WAVE' and wave_started is None:
                wave_started = t - t0
            if out.status in ('BLOCKED', 'REPLAN_REQUIRED'):
                reason = 'PLANNER ' + out.status + ': ' + str(out.info.get('reason', ''))
                break
            if out.setpoints:
                refs = {
                    d: Reference(d, r.position, r.velocity, r.acceleration, r.stamp, t)
                    for d, r in out.setpoints.items()
                }
                states = {
                    d: State(
                        d,
                        s.position,
                        s.velocity,
                        s.raw.control_time,
                        t,
                        float(max(s.pos_sigma)),
                        ready,
                        s.status,
                        float(max(s.vel_sigma)),
                    )
                    for d, s in fused.items()
                }
                headings = {d: Heading(0.0, t, t) for d in ids}
                core_start = time.perf_counter()
                res = ctl.step(t, states, refs, headings, out.status)
                core_timings.append(1000.0 * (time.perf_counter() - core_start))
                counts[res.status] += 1
                if res.status == 'SAFE_CANDIDATE':
                    command = {d: rc_to_world_accel(res.commands[d].rc) for d in ids}
                    last_ref = out.setpoints
                else:
                    command = {d: np.zeros(3) for d in ids}
                    if not reason:
                        reason = 'CONTROLLER ' + res.reason
            if last_ref is not None:
                errors.extend([float(np.linalg.norm(plants[d].p - last_ref[d].position)) for d in ids])
        for d, p in plants.items():
            p.step(command[d], dt)
        min_sep = min(
            min_sep,
            min(float(np.linalg.norm(plants[a].p - plants[b].p)) for i, a in enumerate(ids) for b in ids[i + 1 :]),
        )
        loop_timings.append(1000.0 * (time.perf_counter() - tick_wall_start))
    return {
        'drones': n,
        'task': task,
        'duration_simulated_s': round((k + 1) * dt, 2),
        'planned_at_s': planned_at,
        'wave_started_s': wave_started,
        'phase_counts': dict(phases),
        'control_status_counts': dict(counts),
        'first_block_reason': reason,
        'tracking_rmse_m': round(float(np.sqrt(np.mean(np.square(errors)))), 4) if errors else None,
        'max_tracking_error_m': round(float(max(errors)), 4) if errors else None,
        'estimated_rmse_m': round(float(np.sqrt(np.mean(np.square(est_errors)))), 4) if est_errors else None,
        'minimum_actual_separation_m': round(min_sep, 4),
        'smallest_max_axis_sigma_m': round(max_sigma, 5),
        'pid_compute_p95_ms': round(float(np.percentile(core_timings, 95)), 2) if core_timings else None,
        'pid_compute_p99_ms': round(float(np.percentile(core_timings, 99)), 2) if core_timings else None,
        'whole_offline_loop_p99_ms': round(float(np.percentile(loop_timings, 99)), 2) if loop_timings else None,
        'simulator': 'synthetic 30Hz camera + 20Hz baro, RC inverse + point mass; NO ROS/Gazebo/Pluto',
    }


# Command-line entry point.
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--drones', type=int, default=4)
    parser.add_argument('--task', choices=['line', 'circle'], default='circle')
    parser.add_argument('--seconds', type=float, default=12)
    parser.add_argument('--seed', type=int, default=22)
    parser.add_argument('--acquisition-schedule', choices=['parallel', 'sequential'], default='parallel')
    a = parser.parse_args()
    out = simulate(a.drones, a.task, a.seconds, a.seed, acquisition_schedule=a.acquisition_schedule)
    print(json.dumps(out, indent=2))
    if out['planned_at_s'] is None or out['control_status_counts'].get('SAFE_CANDIDATE', 0) == 0:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
