"""Synthetic reference-tracking harness. No Pluto commands, no ROS dependency.

WHAT THIS FILE DOES:
  A tiny, ROS-free test harness that runs the SwarmPlanner against an idealised drone model so you
  can check planner behaviour (acquire -> wave -> stop -> next task) from the command line.

HOW IT WORKS:
  - initial_poses() scatters N drones at random, mutually safe start positions.
  - Each tick: feed noisy drone states to the planner, call planner.step(), then move the fake
    drones towards the returned setpoints with _follow() (a simple PD tracker or the legacy "teleport").
  - run() does one task; run_sequence() chains several tasks (e.g. line then circle) with planner.stop()
    in between. Both record the minimum drone separation and the planner status history.
  NOTE: the follower is idealised - results show planner logic works, NOT that real flight is safe.
"""

import argparse, json, time, math
import numpy as np
from .models import DroneState, PlannerConfig
from .mission import SwarmPlanner
from .paths import valid_pair


# Random start positions that already satisfy the planner clearance (seeded, reproducible).
def initial_poses(n: int, cfg: PlannerConfig, seed: int = 8):
    rng = np.random.default_rng(seed)
    poses = {}
    for i in range(n):
        for _ in range(10000):
            p = np.array([rng.uniform(-1.9, 1.9), rng.uniform(-1.8, 1.8), cfg.hover_z])
            if all(valid_pair(p, q, cfg, cfg.planning_clearance_m + 0.04) for q in poses.values()):
                poses[f'D{i+1}'] = p
                break
        else:
            raise RuntimeError('Cannot draw safe initial positions')
    return poses


# Move the fake drones one tick towards the planner references (bounded-accel PD, or legacy teleport).
def _follow(simpos, velocity, out_setpoints, dt, mode):
    """Advance the idealized plant one tick.
    mode 'legacy': teleport 80 % of the way to the reference each tick (UNPHYSICAL: velocity = 0.8*err/dt, so a
                   12 mm noise sample at start produces an 0.8 m/s 'velocity'; kept only to reproduce the
                   original failing fixture).
    mode 'second_order': bounded-acceleration PD tracker (wn~5 rad/s, zeta~0.9, |a|<=accel_max) -- physically
                   consistent velocity/position pair, still NOT a flight-controller model.
    """
    for d, r in out_setpoints.items():
        if mode == 'legacy':
            old = simpos[d].copy()
            simpos[d] = old + 0.80 * (r.position - old)
            velocity[d] = (simpos[d] - old) / dt
        else:
            a = r.acceleration + 25.0 * (r.position - simpos[d]) + 9.0 * (r.velocity - velocity[d])
            n = float(np.linalg.norm(a))
            if n > 0.8:
                a = a * (0.8 / n)
            velocity[d] = velocity[d] + a * dt
            simpos[d] = simpos[d] + velocity[d] * dt


# Simulate one task end-to-end and return a summary dict (status, min separation, timing).
def run(n=4, task='line', duration=70.0, dt=0.02, seed=8, output=None, noise=0.0, follower='second_order'):
    cfg = PlannerConfig()
    nrng = np.random.default_rng(seed + 1)
    simpos = initial_poses(n, cfg, seed)
    velocity = {d: np.zeros(3) for d in simpos}
    planner = SwarmPlanner(cfg)
    for d, p in simpos.items():
        planner.update(DroneState(d, p, np.zeros(3), 0))
    planner.request(task)
    records = []
    t0 = time.perf_counter()
    states = set()
    min_sep = float('inf')
    wave_start = None
    # Idealized trajectory follower: near perfect kinematic tracking of the
    # planned setpoint, NOT evidence of a flight controller's performance.
    for k in range(math.ceil(duration / dt) + 1):
        t = k * dt
        for d, p in simpos.items():
            planner.update(
                DroneState(d, p + (nrng.normal(0, noise, 3) if noise > 0 else 0.0), velocity[d], t, sigma_m=0.012)
            )
        out = planner.step(t)
        states.add(out.status)
        if out.status == 'WAVE' and wave_start is None:
            wave_start = t
        if out.setpoints:
            _follow(simpos, velocity, out.setpoints, dt, follower)
        ids = list(simpos)
        for i, d in enumerate(ids):
            for e in ids[:i]:
                min_sep = min(min_sep, float(np.linalg.norm(simpos[d] - simpos[e])))
        if k % max(1, round(0.2 / dt)) == 0:
            records.append(
                {
                    'time_s': round(t, 3),
                    'status': out.status,
                    'p': {d: simpos[d].round(4).tolist() for d in ids},
                    'min_sep_m': round(min_sep, 4),
                    'phase': out.info.get('phase_rad', 0),
                    'refs': {d: r.as_dict() for d, r in out.setpoints.items()},
                }
            )
        if out.status in ('BLOCKED', 'REPLAN_REQUIRED'):
            break
    summary = {
        'task': task,
        'drones': n,
        'duration_simulated_s': round(t, 3),
        'status': out.status,
        'visited': sorted(states),
        'wave_start_s': (None if wave_start is None else round(wave_start, 3)),
        'minimum_observed_sep_m': round(min_sep, 4),
        'physical_sep_config_m': cfg.physical_sep_m,
        'planning_clearance_m': cfg.planning_clearance_m,
        'wall_compute_s': round(time.perf_counter() - t0, 2),
        'note': 'synthetic idealized follower; does NOT establish flight safety',
    }
    if output:
        with open(output, 'w') as f:
            json.dump({'summary': summary, 'records': records}, f, indent=2)
    return summary


# Chain several tasks back-to-back through one planner, logging each transition.
def run_sequence(
    n=4,
    tasks=('line', 'circle'),
    wave_s=12.0,
    dt=0.02,
    seed=8,
    noise=0.0,
    radius=None,
    max_s=400.0,
    follower='second_order',
):
    """One planner, several assignments back to back: task -> WAVE for wave_s -> stop() ->
    COMPLETE (hold) -> next task. Idealized follower + optional sensor noise."""
    cfg = PlannerConfig()
    nrng = np.random.default_rng(seed + 1)
    simpos = initial_poses(n, cfg, seed)
    vel = {d: np.zeros(3) for d in simpos}
    planner = SwarmPlanner(cfg)
    for d, p in simpos.items():
        planner.update(DroneState(d, p, np.zeros(3), 0))
    queue = list(tasks)
    planner.request(queue.pop(0), radius=radius if tasks[0] == 'circle' else None)
    log = []
    t = 0.0
    wave_t0 = None
    stopped = False
    min_sep = float('inf')
    cur = tasks[0]
    maxjump = 0.0
    last = {}
    while t < max_s:
        for d, p in simpos.items():
            planner.update(
                DroneState(d, p + (nrng.normal(0, noise, 3) if noise > 0 else 0.0), vel[d], t, sigma_m=0.012)
            )
        out = planner.step(t)
        if out.status in ('BLOCKED', 'REPLAN_REQUIRED'):
            log.append((cur, out.status, round(t, 2), out.info.get('reason')))
            break
        for d, r in out.setpoints.items():
            if d in last:
                maxjump = max(maxjump, float(np.linalg.norm(r.position - last[d])))
            last[d] = r.position.copy()
        _follow(simpos, vel, out.setpoints, dt, follower)
        ids = list(simpos)
        for i, d in enumerate(ids):
            for e in ids[:i]:
                min_sep = min(min_sep, float(np.linalg.norm(simpos[d] - simpos[e])))
        if out.status == 'WAVE':
            if wave_t0 is None:
                wave_t0 = t
                log.append((cur, 'WAVE start', round(t, 2), None))
            if not stopped and t - wave_t0 >= wave_s:
                planner.stop()
                stopped = True
                log.append((cur, 'stop()', round(t, 2), None))
        if out.status == 'COMPLETE':
            zs = [round(float(r.position[2]), 3) for r in out.setpoints.values()]
            log.append((cur, 'COMPLETE', round(t, 2), f'hold z={sorted(set(zs))}'))
            if not queue:
                break
            cur = queue.pop(0)
            planner.request(cur, radius=radius if cur == 'circle' else None)
            wave_t0 = None
            stopped = False
        t += dt
    return {
        'n': n,
        'sequence': list(tasks),
        'log': log,
        'min_sep_m': round(min_sep, 3),
        'max_setpoint_jump_m': round(maxjump, 4),
        'end_s': round(t, 1),
    }


# Command-line entry point (--drones, --task, --noise, --output).
def main():
    p = argparse.ArgumentParser()
    p.add_argument('--drones', type=int, default=4)
    p.add_argument('--task', choices=['line', 'circle', 'both', 'sequence'], default='line')
    p.add_argument('--duration', type=float, default=70)
    p.add_argument('--seed', type=int, default=8)
    p.add_argument('--noise', type=float, default=0.0, help='position noise sigma [m]')
    p.add_argument('--output', default=None)
    args = p.parse_args()
    if args.task == 'sequence':
        print(json.dumps(run_sequence(args.drones, noise=args.noise, seed=args.seed), indent=1, default=str))
    elif args.task == 'both':
        for task in ('line', 'circle'):
            print(
                json.dumps(
                    run(
                        args.drones,
                        task,
                        args.duration,
                        seed=args.seed,
                        noise=args.noise,
                        output=(args.output + '_' + task + '.json' if args.output else None),
                    ),
                    indent=2,
                )
            )
    else:
        print(
            json.dumps(
                run(args.drones, args.task, args.duration, seed=args.seed, output=args.output, noise=args.noise),
                indent=2,
            )
        )


if __name__ == '__main__':
    main()
