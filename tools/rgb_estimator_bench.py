#!/usr/bin/env python3
"""Paired benchmark: RGB-only estimator vs the existing estimator on identical synthetic sensor streams.

  python3 tools/rgb_estimator_bench.py --quick                      # ~2 min smoke
  python3 tools/rgb_estimator_bench.py --out docs/RGB_BENCH          # full run, writes .json and .md

Estimators: rgb (new) | legacy (existing estimator fed the existing monocular detections, as shipped) |
legacy_loose (same, packet-age gates widened to webcam latency) | rgbd (existing estimator fed a depth-camera style
measurement: a REFERENCE line, shows what depth hardware would give). Details: docs/RGB_ESTIMATOR.md.
"""
import argparse
import json
import multiprocessing as mp
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'swarm_v4'))

from swarm_v4.rgb.bench import compare                       # noqa: E402
from swarm_v4.rgb.scenarios import SCENARIOS                 # noqa: E402
from swarm_v4.rgb.synth import C920_ARENA, SIM_RGB           # noqa: E402

PROFILES = {'sim': SIM_RGB, 'c920': C920_ARENA}
WHICH = ('rgb', 'legacy', 'legacy_loose', 'rgbd')
NAMES = {'rgb': 'RGB estimator (new)', 'legacy': 'existing estimator, mono input', 'legacy_loose':
         'existing estimator, mono input, age gates widened', 'rgbd': 'existing estimator, depth camera (reference)'}


def one(task):
    prof_key, n, name, seed, duration = task
    sc = SCENARIOS[name]
    try:
        res = compare(PROFILES[prof_key], n, seed, sc['faults'], duration=duration, which=WHICH,
                      truth_kwargs=sc.get('truth'))
    except Exception as exc:                                   # keep the sweep alive, report the failure
        return task, {'error': repr(exc)}
    return task, res


def aggregate(results):
    """results: list of per-seed dicts for one (profile, n, scenario) -> per-estimator aggregate."""
    out = {}
    for w in WHICH:
        rows = [r[w] for r in results if r.get(w)]
        if not rows:
            continue
        agg = {'seeds': len(rows)}
        for a in 'xyz':
            agg[a] = {'rms_cm': float(np.sqrt(np.mean([r[a]['rms_cm'] ** 2 for r in rows]))),
                      'p95_cm': float(np.mean([r[a]['p95_cm'] for r in rows])),
                      'max_cm': float(np.max([r[a]['max_cm'] for r in rows])),
                      'bias_cm': float(np.mean([r[a]['bias_cm'] for r in rows])),
                      'sigma_cm': float(np.mean([r[a]['sigma_cm'] for r in rows])),
                      'nees': float(np.mean([r[a]['nees'] for r in rows])),
                      'cover95': float(np.mean([r[a]['cover95'] for r in rows]))}
        agg['rms3d_cm'] = float(np.sqrt(np.mean([r['rms3d_cm'] ** 2 for r in rows])))
        agg['vel_rms_cm_s'] = [float(np.sqrt(np.mean([r['vel_rms_cm_s'][a] ** 2 for r in rows]))) for a in range(3)]
        agg['jump_max_m'] = float(np.max([r['jump_max_m'] for r in rows]))
        agg['ms_mean'] = float(np.mean([r['ms_mean'] for r in rows]))
        agg['ms_p95'] = float(np.max([r['ms_p95'] for r in rows]))
        agg['frac_tracking'] = float(np.mean([r['frac_tracking'] for r in rows]))
        agg['frac_lost'] = float(np.mean([r['frac_lost'] for r in rows]))
        out[w] = agg
    return out


def markdown(table, meta):
    L = [f"# RGB estimator benchmark ({meta['stamp']})", '',
         f"Synthetic sensor streams (pixel-level marker projection through the real solvePnP code path, barometer and "
         f"latency models). Seeds per cell: {meta['seeds']}. Errors in cm; sigma = mean reported 1-sigma; "
         f"NEES = mean (error/sigma)^2 per axis (1.0 = honest, >1 over-confident, <1 conservative). "
         f"Errors are scored from 2 s after a drone's first estimate, while airborne (z > 5 cm).", '']
    for (prof, n, name), agg in table.items():
        L += [f'## {name} - profile `{prof}`, N={n}', '',
              '| estimator | X rms / p95 / max | Y rms / p95 / max | Z rms / p95 / max | Z bias | sigma x,y,z | NEES x,y,z | '
              'vel rms x,y,z cm/s | max jump m | TRACKING | filter ms |', '|---|---|---|---|---|---|---|---|---|---|---|']
        for w in WHICH:
            a = agg.get(w)
            if not a:
                continue
            f = lambda k: f"{a[k]['rms_cm']:.2f} / {a[k]['p95_cm']:.2f} / {a[k]['max_cm']:.1f}"
            L.append(f"| {NAMES[w]} | {f('x')} | {f('y')} | {f('z')} | {a['z']['bias_cm']:+.2f} | "
                     f"{a['x']['sigma_cm']:.1f}, {a['y']['sigma_cm']:.1f}, {a['z']['sigma_cm']:.1f} | "
                     f"{a['x']['nees']:.2f}, {a['y']['nees']:.2f}, {a['z']['nees']:.2f} | "
                     f"{a['vel_rms_cm_s'][0]:.1f}, {a['vel_rms_cm_s'][1]:.1f}, {a['vel_rms_cm_s'][2]:.1f} | {a['jump_max_m']:.2f} | {a['frac_tracking']*100:.0f}% | "
                     f"{a['ms_mean']:.2f} |")
        L.append('')
    return '\n'.join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--seeds', type=int, default=2)
    ap.add_argument('--duration', type=float, default=70.0)
    ap.add_argument('--procs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument('--out', default='')
    ap.add_argument('--scenarios', default='')
    a = ap.parse_args()
    names = [s for s in a.scenarios.split(',') if s] or list(SCENARIOS)
    tasks = []
    seeds = range(1, 2 if a.quick else a.seeds + 1)
    plan = [('sim', 4, names)]
    if not a.quick:
        plan += [('sim', 10, [n for n in ('nominal', 'camera_noise_latency', 'baro_jump_and_dropout', 'combined_worst')
                              if n in names]), ('c920', 4, names)]
    else:
        names = ['nominal', 'combined_worst']
        plan = [('sim', 4, names)]
    for prof, n, ns in plan:
        for name in ns:
            for s in seeds:
                tasks.append((prof, n, name, s, 45.0 if a.quick else a.duration))
    t0 = time.time()
    with mp.get_context('spawn').Pool(a.procs) as pool:
        done = pool.map(one, tasks, chunksize=1)
    grouped = {}
    for task, res in done:
        grouped.setdefault((task[0], task[1], task[2]), []).append(res)
    table = {}
    for key, rs in grouped.items():
        errs = [r['error'] for r in rs if 'error' in r]
        if errs:
            print('FAILED', key, errs[0])
            continue
        table[key] = aggregate(rs)
    meta = {'stamp': time.strftime('%Y-%m-%d %H:%M'), 'seeds': len(list(seeds)), 'wall_s': round(time.time() - t0)}
    md = markdown(table, meta)
    print(md)
    if a.out:
        with open(a.out + '.json', 'w') as f:
            json.dump({'meta': meta, 'table': {'|'.join(map(str, k)): v for k, v in table.items()}}, f, indent=1)
        with open(a.out + '.md', 'w') as f:
            f.write(md + '\n')
        print(f'wrote {a.out}.json / .md  ({meta["wall_s"]} s)')


if __name__ == '__main__':
    main()
