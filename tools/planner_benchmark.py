#!/usr/bin/env python3
"""Offline comparison of acquisition planners on random layouts.

WHAT THIS FILE DOES:
  Generates random safe start layouts, lets geometry.choose_formation pick the slots exactly as a
  mission would, runs each planner on the same layouts and prints success rate, arrival time,
  start delay and planning time. Every returned plan is re-verified here, outside the planner,
  with paths.paths_clear_over_time against the plain mission configuration.

  It measures PLANS only. It says nothing about closed-loop tracking; use the simulation tests
  and scenarios for that.

USAGE (from the repository root):
  python3 tools/planner_benchmark.py                       # mission config, n = 4..10
  python3 tools/planner_benchmark.py --config compact --seeds 20
  python3 tools/planner_benchmark.py --drones 4 6 --tasks circle --planners v4 optimized
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, 'src', 'swarm_v4'))

from swarm_v4.planner.acquisition_planner import (  # noqa: E402
    plan_acquisition_with_tier, plan_with_v4_chain)
from swarm_v4.planner.geometry import choose_formation  # noqa: E402
from swarm_v4.planner.models import PlannerConfig  # noqa: E402
from swarm_v4.planner.paths import paths_clear_over_time, valid_pair  # noqa: E402

# Extra spacing between random start positions, above the planning clearance (metres).
START_SPACING_PAD_M = 0.04
START_EDGE_PAD_M = 0.05
START_MOVED_TOL_M = 0.03


def mission_config() -> PlannerConfig:
    """The configuration the mission executive flies with (see nodes/v4_executive_node.py)."""
    return PlannerConfig(acquisition_schedule='parallel', nominal_spacing=0.68,
                         safety_early_margin_m=0.12, acquisition_velocity_max=0.22,
                         acquisition_accel_max=0.40, slot_margin_m=0.25).check()


def compact_config() -> PlannerConfig:
    """Library defaults in a 3 m x 3 m arena: the dense case the optimized planner was built for."""
    return PlannerConfig(x_min=-1.5, x_max=1.5, y_min=-1.5, y_max=1.5).check()


CONFIGS = {'mission': mission_config, 'compact': compact_config}

# name -> function(starts, goals, cfg) returning (routes, tier name)
PLANNERS = {'v4': plan_with_v4_chain, 'optimized': plan_acquisition_with_tier}


def random_starts(drone_count: int, cfg: PlannerConfig, seed: int) -> np.ndarray:
    """Random hover positions inside the arena, pairwise separated by more than the clearance."""
    rng = np.random.default_rng(seed)
    inset = cfg.boundary_margin + START_EDGE_PAD_M
    placed = []
    for _ in range(drone_count):
        for _ in range(20000):
            point = np.array([rng.uniform(cfg.x_min + inset, cfg.x_max - inset),
                              rng.uniform(cfg.y_min + inset, cfg.y_max - inset), cfg.hover_z])
            if all(valid_pair(point, other, cfg, cfg.planning_clearance_m + START_SPACING_PAD_M)
                   for other in placed):
                placed.append(point)
                break
        else:
            raise RuntimeError(f'could not place {drone_count} safe starts (seed {seed})')
    return np.array(placed)


def build_case(config_name: str, drone_count: int, task: str, seed: int):
    """(cfg, starts, goals) for one layout, or None if the formation does not fit the arena.

    task 'line' / 'circle' start from a random layout. 'line_to_circle' / 'circle_to_line' start
    from the other formation's slots, as a chained mission does.
    """
    cfg = CONFIGS[config_name]()
    ids = [f'D{i + 1}' for i in range(drone_count)]
    try:
        positions = random_starts(drone_count, cfg, seed)
        if '_to_' in task:
            first_task, task = task.split('_to_')
            first, assignment = choose_formation(positions, first_task, cfg)
            positions = np.array([first.slots[int(assignment[i])] for i in range(drone_count)])
        formation, assignment = choose_formation(positions, task, cfg)
    except (ValueError, RuntimeError):
        return None
    starts = {d: positions[i].copy() for i, d in enumerate(ids)}
    goals = {d: formation.slots[int(assignment[i])].copy() for i, d in enumerate(ids)}
    return cfg, starts, goals


def first_motion_time(route, start, finish: float) -> float:
    """First time the reference has left the start position (works for any route type)."""
    moment = 0.0
    while moment < finish:
        if np.linalg.norm(route.sample(moment)[0] - start) > START_MOVED_TOL_M:
            return moment
        moment += 0.05
    return finish


def run_case(job):
    """Run one planner on one layout; returns a result row (picklable for the process pool)."""
    config_name, drone_count, task, seed, planner_name = job
    row = {'config': config_name, 'n': drone_count, 'task': task, 'seed': seed,
           'planner': planner_name, 'ok': False, 'unsafe': False}
    case = build_case(config_name, drone_count, task, seed)
    if case is None:
        row['skipped'] = True
        return row
    cfg, starts, goals = case
    began = time.perf_counter()
    try:
        routes, tier = PLANNERS[planner_name](starts, goals, cfg)
    except ValueError as error:
        row.update(plan_s=time.perf_counter() - began, error=str(error)[:80])
        return row
    row['plan_s'] = time.perf_counter() - began
    ids = list(routes)
    clear = all(paths_clear_over_time(routes[a], routes[b], cfg)
                for i, a in enumerate(ids) for b in ids[:i])
    reaches_goals = all(np.linalg.norm(routes[d].sample(routes[d].finish + 1.0)[0] - goals[d]) < 1e-6
                        for d in ids)
    finish = max(route.finish for route in routes.values())
    row.update(ok=clear and reaches_goals, unsafe=not clear, missed_goal=not reaches_goals,
               tier=tier, makespan_s=finish,
               start_delay_s=max(first_motion_time(routes[d], starts[d], finish) for d in ids))
    return row


def percentile(values, q):
    return float(np.percentile(values, q)) if values else float('nan')


def summarise(rows, planner_names):
    """Print one line per planner, plus the tiers the optimized ladder used."""
    usable = [r for r in rows if not r.get('skipped')]
    cases = len({(r['n'], r['task'], r['seed']) for r in usable})
    print(f'{cases} layouts')
    header = (f"{'planner':<22}{'solved':>10}{'unsafe':>8}{'makespan p50/p95':>20}"
              f"{'start delay p50/p95':>22}{'plan s p50/p95/max':>24}")
    print(header)
    for name in planner_names:
        mine = [r for r in usable if r['planner'] == name]
        good = [r for r in mine if r['ok']]
        makespan = [r['makespan_s'] for r in good]
        delay = [r['start_delay_s'] for r in good]
        plan = [r['plan_s'] for r in mine if 'plan_s' in r]
        print(f"{name:<22}{len(good):>6}/{len(mine):<3}{sum(r['unsafe'] for r in mine):>8}"
              f"{percentile(makespan, 50):>11.2f} /{percentile(makespan, 95):>6.2f}"
              f"{percentile(delay, 50):>13.2f} /{percentile(delay, 95):>6.2f}"
              f"{percentile(plan, 50):>11.2f} /{percentile(plan, 95):>5.2f} /{max(plan, default=0):>5.2f}")
    # Head-to-head on layouts every planner solved, so the comparison is like for like.
    solved_by = {name: {(r['n'], r['task'], r['seed']): r for r in usable
                        if r['planner'] == name and r['ok']} for name in planner_names}
    common = set.intersection(*(set(v) for v in solved_by.values())) if solved_by else set()
    if common and len(planner_names) > 1:
        print(f'mean makespan on the {len(common)} layouts every planner solved:')
        for name in planner_names:
            mean = np.mean([solved_by[name][key]['makespan_s'] for key in common])
            print(f'  {name:<20}{mean:6.2f} s')
    for name in planner_names:
        tiers = {}
        for r in usable:
            if r['planner'] == name and r['ok']:
                family = r['tier'].split('@')[0]
                tiers[family] = tiers.get(family, 0) + 1
        print(f'  tiers[{name}]: ' + ', '.join(f'{k}={v}' for k, v in sorted(tiers.items())))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--config', choices=sorted(CONFIGS), default='mission')
    parser.add_argument('--drones', type=int, nargs='+', default=[4, 5, 6, 7, 8, 9, 10])
    parser.add_argument('--tasks', nargs='+', default=['line', 'circle'],
                        help='line, circle, line_to_circle, circle_to_line')
    parser.add_argument('--seeds', type=int, default=10, help='layouts per drone count and task')
    parser.add_argument('--planners', nargs='+', default=sorted(PLANNERS))
    parser.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    parser.add_argument('--json', help='write every result row to this file')
    args = parser.parse_args(argv)

    jobs = [(args.config, n, task, seed, planner)
            for n in args.drones for task in args.tasks
            for seed in range(args.seeds) for planner in args.planners]
    # One process per job keeps the wall-clock planning budgets honest (no shared interpreter).
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(run_case, jobs, chunksize=1))
    print(f'config={args.config} drones={args.drones} tasks={args.tasks} seeds={args.seeds}')
    summarise(rows, args.planners)
    if args.json:
        with open(args.json, 'w') as handle:
            json.dump(rows, handle, indent=1)
    return rows


if __name__ == '__main__':
    main()
