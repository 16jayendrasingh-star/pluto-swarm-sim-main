#!/usr/bin/env python3
"""Failsafe matrix: run scenarios/*.json (plus a few test-only faults) in the pure-Python mission simulator.

No ROS needed. This is the same simulator as tests/mission/test_mission_e2e.py (swarm_v4.mission.executive.Mission),
so results are single-seed observations from a stand-in plant, not hardware evidence.

  python3 tools/failsafe_matrix.py list
  python3 tools/failsafe_matrix.py run <scenario> [<scenario> ...] [--seed N] [--max-seconds S] [--json out.json]
  python3 tools/failsafe_matrix.py run all            every scenario file except phase_offset (not in this simulator)

Extra fault kinds understood ONLY by this harness (they are injected through a Mission subclass, the mission logic is
untouched):
  battery_sag   {"kind": "battery_sag", "drone": "D2", "t0": 20, "t1": 80, "scale_end": 0.80}
                all four motors of one drone lose thrust linearly from 1.0 at t0 to scale_end at t1 (LiPo sag model)
Extra pseudo-scenarios (no JSON file):
  battery_sag_one_mild    D2 thrust 1.00 -> 0.90 over the flight
  battery_sag_one_severe  D2 thrust 1.00 -> 0.80 over the flight
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import asdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'swarm_v4'))

from swarm_v4.mission.executive import Mission, MissionConfig  # noqa: E402
from swarm_v4.simulation.rigid_body import LinkModel, PlantMismatch  # noqa: E402

SDIR = os.path.join(ROOT, 'scenarios')

PSEUDO = {
    'battery_sag_one_mild': dict(drones=4, task='circle', wave_seconds=25, seed=3, launch_args={},
                                 faults=[{'kind': 'battery_sag', 'drone': 'D2', 't0': 15.0, 't1': 75.0,
                                          'scale_end': 0.90}]),
    'battery_sag_one_severe': dict(drones=4, task='circle', wave_seconds=25, seed=3, launch_args={},
                                   faults=[{'kind': 'battery_sag', 'drone': 'D2', 't0': 15.0, 't1': 60.0,
                                            'scale_end': 0.80}]),
}


class HarnessMission(Mission):
    """Mission + test-only fault kinds. Truth is touched only on the plant side (like every other fault hook)."""

    def _apply_fault_hooks(self, rel, bodies, ids):
        for f in self.faults:
            if f['kind'] == 'battery_sag' and rel >= f['t0']:
                u = min(max((rel - f['t0']) / max(f['t1'] - f['t0'], 1e-6), 0.0), 1.0)
                s = 1.0 + (f['scale_end'] - 1.0) * u
                b = bodies[f['drone']]
                b.mismatch = PlantMismatch(**{**asdict(b.mismatch), 'thrust_scale': (s, s, s, s)})
        super()._apply_fault_hooks(rel, bodies, ids)


def scenario_names():
    files = sorted(f[:-5] for f in os.listdir(SDIR) if f.endswith('.json'))
    return files + sorted(PSEUDO)


def load(name):
    if name in PSEUDO:
        return dict(PSEUDO[name], name=name)
    with open(os.path.join(SDIR, name + '.json'), encoding='utf-8') as fh:
        return json.load(fh)


def to_config(sc, seed=None, max_seconds=None):
    la = dict(sc.get('launch_args', {}))
    task = str(sc['task'])
    tasks = ('circle', 'line') if task == 'both' else tuple(t.strip() for t in task.split(','))
    link = LinkModel(delay_s=float(la.get('link_delay_s', 0.03)), jitter_s=float(la.get('link_jitter_s', 0.01)),
                     loss_prob=float(la.get('link_loss_prob', 0.0)))
    mm = PlantMismatch(mass_scale=float(la.get('mass_scale', 1.0)), hover_rc_bias=float(la.get('hover_rc_bias', 0.0)),
                       motor_tau_scale=float(la.get('motor_tau_scale', 1.0)),
                       wind_mps=(float(la.get('wind_x', 0.0)), float(la.get('wind_y', 0.0)), 0.0),
                       gust_sd_mps=float(la.get('gust_sd_mps', 0.0)))
    faults = tuple(f for f in sc.get('faults', []) if f.get('kind') != 'phase_offset')
    kw = dict(n=int(sc['drones']), tasks=tasks, wave_s=float(sc['wave_seconds']),
              seed=int(seed if seed is not None else sc.get('seed', 3)), link=link, mismatch=mm, faults=faults,
              hide_camera=bool(la.get('hide_camera', False)), save_images=False,
              max_seconds=float(max_seconds if max_seconds is not None else la.get('max_seconds', 150.0)))
    if 'camera_hz' in la:
        kw['camera_hz'] = float(la['camera_hz'])
    return MissionConfig(**kw)


def summarize(name, r):
    faults = [(round(f['t'] - 100.0, 2), f['drone'], f['kind'], f['severity']) for f in r['faults_logged']]
    return dict(
        scenario=name,
        outcome=r['outcome'],
        stop_reason=r['stop_reason'],
        sim_s=r['sim_seconds'],
        min_sep_m=r['min_true_center_separation_m'],
        contact_ticks=r['body_contact_ticks_lt_0p20m'],
        hard_landings=r['hard_landings'],
        impact_mps={k: v for k, v in r['touchdown_impact_speeds_m_s'].items()},
        final_modes=r['supervisor_final_modes'],
        controller=r['controller_status_counts'],
        phases=r['phase_seconds'],
        faults=faults[:25],
        events=[e for e in r['events'] if not e[1].startswith('INFO_')][:40],
    )


def run(names, seed=None, max_seconds=None, json_path=None):
    out = []
    for n in names:
        sc = load(n)
        if any(f.get('kind') == 'phase_offset' for f in sc.get('faults', [])):
            print(f'{n}: skipped (phase_offset is owned by the ROS executive, not this simulator)', flush=True)
            continue
        r = HarnessMission(to_config(sc, seed, max_seconds)).run()
        s = summarize(n, r)
        out.append(s)
        print(f"{n:34s} {s['outcome']:24s} t={s['sim_s']:6.1f}s minsep={s['min_sep_m']} hard={s['hard_landings']} "
              f"modes={s['final_modes']}", flush=True)
        if json_path:  # written after every scenario: a crash later in the list loses nothing
            with open(json_path, 'w', encoding='utf-8') as fh:
                json.dump(out, fh, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=('list', 'run'))
    ap.add_argument('names', nargs='*')
    ap.add_argument('--seed', type=int)
    ap.add_argument('--max-seconds', type=float)
    ap.add_argument('--json')
    a = ap.parse_args(argv)
    if a.cmd == 'list':
        print('\n'.join(scenario_names()))
        return 0
    names = scenario_names() if a.names in ([], ['all']) else a.names
    run(names, a.seed, a.max_seconds, a.json)
    return 0


if __name__ == '__main__':
    sys.exit(main())
