"""Simulation-only acquisition recovery stress test; NOT real-vehicle validation.

WHAT THIS FILE DOES:
  Stress test for the acquisition-recovery logic: forces two drones towards each other at a chosen
  relative speed and reports whether RECOVERY keeps them apart. Simulation only.
"""

import argparse, json, math, csv
import numpy as np
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import DroneState, PlannerConfig
from swarm_v4.simulation.plant import initial_positions, SimplePlant, rc_to_world_accel
from swarm_v4.simulation.planning import make_plan
from swarm_v4.controller.core import SwarmController, State, Reference, Heading


# Run the head-on stress scenario and return minimum separation and planner status history.
def run(drones=4, task='circle', seconds=12.0, relative_speed=0.30, schedule='parallel', trace_file=None):
    ids = [f'D{i}' for i in range(1, drones + 1)]
    plants = {d: SimplePlant.create(p) for d, p in zip(ids, initial_positions(drones))}
    planner = SwarmPlanner(PlannerConfig(acquisition_schedule=schedule))
    controller = SwarmController()
    for d, p in plants.items():
        planner.update(DroneState(d, p.p, p.v, 0.0))
    planner.request(task, ids)
    start = planner.plan_now(0.0)
    if start.status != 'ACQUIRE':
        return {'result': 'PLAN_FAILED', 'detail': start.info}
    ia = (drones - 1) // 2
    ib = ia + 1
    plants[ids[ia]].v[0] = relative_speed / 2
    plants[ids[ib]].v[0] = -relative_speed / 2
    phases = {}
    events = []
    minimum = math.inf
    first_failure = None
    wave = None
    replans = 0
    trace = []
    for k in range(math.ceil(seconds / 0.02)):
        t = (k + 1) * 0.02
        for d, p in plants.items():
            planner.update(DroneState(d, p.p, p.v, t))
        out = planner.step(t)
        phases[out.status] = phases.get(out.status, 0) + 1
        if not events or events[-1][1] != out.status:
            events.append((round(t, 3), out.status, out.info.get('reason', '')))
        if not out.setpoints:
            first_failure = {'source': 'planner', 'time_s': round(t, 3), 'detail': out.info}
            break
        ss = {d: State(d, p.p, p.v, t, t, 0.012, True, 'TRACKING', 0.01) for d, p in plants.items()}
        rr = {d: Reference(d, r.position, r.velocity, r.acceleration, r.stamp, t) for d, r in out.setpoints.items()}
        result = controller.step(t, ss, rr, {d: Heading(0.0, t, t) for d in ids}, out.status)
        if result.status != 'SAFE_CANDIDATE':
            first_failure = {'source': 'controller', 'time_s': round(t, 3), 'detail': result.reason}
            break
        for d, p in plants.items():
            p.step(rc_to_world_accel(result.commands[d].rc), 0.02)
        separation = min(np.linalg.norm(plants[d].p - plants[e].p) for i, d in enumerate(ids) for e in ids[i + 1 :])
        minimum = min(minimum, float(separation))
        trace.append((round(t, 3), out.status, float(separation)))
        if out.status == 'WAVE' and wave is None:
            wave = round(t, 3)
        if out.status == 'RECOVERY' and out.info.get('replan_ready', False):
            snapshot = {d: DroneState(d, p.p, p.v, t) for d, p in plants.items()}
            candidate, report = make_plan(
                snapshot, ids, task, t, 0.03, planner_options={'acquisition_schedule': schedule}
            )
            if report.status == 'ACQUIRE':
                planner = candidate
                replans += 1
            else:
                first_failure = {'source': 'replan', 'time_s': round(t, 3), 'detail': report.info}
                break
    if trace_file is not None:
        with open(trace_file, 'w', newline='') as fh:
            writer = csv.writer(fh)
            writer.writerow(['time_s', 'planner_phase', 'min_true_separation_m'])
            writer.writerows(trace)
    return {
        'scenario': 'SYNTHETIC_POSITION_VELOCITY_INJECTION_NOT_REAL_DRONES',
        'drones': drones,
        'task': task,
        'relative_speed_m_s': relative_speed,
        'acquisition_schedule': schedule,
        'events': events,
        'minimum_actual_sep_m': round(minimum, 4) if minimum != math.inf else None,
        'safety_physical_sep_m': planner.cfg.physical_sep_m,
        'effective_structural_sep_m': round(planner.cfg.structural_sep(), 4),
        'wave_started_s': wave,
        'replans': replans,
        'phase_ticks': phases,
        'first_failure': first_failure,
    }


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', type=int, default=4)
    ap.add_argument('--task', choices=['line', 'circle'], default='circle')
    ap.add_argument('--seconds', type=float, default=12.0)
    ap.add_argument('--relative-speed', type=float, default=0.30)
    ap.add_argument('--acquisition-schedule', choices=['parallel', 'sequential'], default='parallel')
    ap.add_argument('--trace-file', default=None)
    a = ap.parse_args()
    print(
        json.dumps(run(a.drones, a.task, a.seconds, a.relative_speed, a.acquisition_schedule, a.trace_file), indent=2)
    )
