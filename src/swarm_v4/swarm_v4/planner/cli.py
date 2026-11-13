"""User entry point: choose the task (line | circle) and the number of drones (4-10).

    python -m swarm_v4.planner.cli                       # asks for both
    python -m swarm_v4.planner.cli --task circle --drones 6

The arena is FIXED (PlannerConfig x/y/z limits) and does not depend on N. N only changes
the formation size inside it: line length = (N-1)*spacing, circle radius = spacing/(2 sin(pi/N)) + 3 cm.
Simulation uses an idealized follower; it is a planner check, not flight evidence.

WHAT THIS FILE DOES:
  Friendly command-line front end for the planner: asks (or takes flags for) the task and drone
  count, prints the formation that will be flown, then runs the simulated sequence and its log.

HOW IT WORKS:
  describe() derives formation numbers (line length or circle radius/speed) straight from PlannerConfig;
  main() validates the inputs (task line|circle, 4-10 drones) and calls simulate.run_sequence().
"""

import argparse, json, math
import numpy as np
from .models import PlannerConfig
from .geometry import min_circle_radius
from .simulate import run_sequence
from ..swarm_size import MIN_DRONES, MAX_DRONES


# Summarise arena, wave and formation geometry for the chosen task and drone count.
def describe(task: str, n: int, cfg: PlannerConfig) -> dict:
    info = {
        'task': task,
        'drones': n,
        'arena_m': {'x': [cfg.x_min, cfg.x_max], 'y': [cfg.y_min, cfg.y_max], 'z': [cfg.z_min, cfg.z_max]},
        'wave': {
            'axis': 'z',
            'amplitude_m': cfg.wave_amplitude,
            'period_s': cfg.wave_period_s,
            'phase_between_neighbours_deg': round(360 / n, 1),
            'centre_altitude_m': cfg.hover_z,
        },
    }
    if task == 'line':
        info['formation'] = {'spacing_m': cfg.nominal_spacing, 'length_m': round((n - 1) * cfg.nominal_spacing, 3)}
    else:
        R = min_circle_radius(n, cfg.nominal_spacing) + 0.03
        info['formation'] = {
            'radius_m': round(R, 3),
            'neighbour_chord_m': round(2 * R * math.sin(math.pi / n), 3) if n > 1 else None,
            'rotation_period_s': cfg.rotation_period_s,
            'tangential_speed_m_s': round(R * 2 * math.pi / cfg.rotation_period_s, 3),
        }
    return info


# Parse flags / prompt for task and drone count, then run the simulated sequence.
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--task', choices=['line', 'circle'])
    ap.add_argument('--drones', type=int)
    ap.add_argument('--wave-seconds', type=float, default=20.0, help='simulated wave duration')
    ap.add_argument('--noise', type=float, default=0.012, help='simulated position noise sigma [m]')
    a = ap.parse_args()
    task = a.task
    while task not in ('line', 'circle'):
        task = input('Task (line / circle): ').strip().lower()
    n = a.drones
    while n is None or not MIN_DRONES <= n <= MAX_DRONES:
        try:
            n = int(input(f'Number of drones ({MIN_DRONES}-{MAX_DRONES}): '))
        except ValueError:
            n = None
    cfg = PlannerConfig()
    print(json.dumps(describe(task, n, cfg), indent=1))
    r = run_sequence(n, (task,), wave_s=a.wave_seconds, noise=a.noise)
    for l in r['log']:
        print(' ', l)
    print({k: v for k, v in r.items() if k != 'log'})


if __name__ == '__main__':
    main()
