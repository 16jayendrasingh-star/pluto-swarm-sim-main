"""AUDIT DIAGNOSTIC (auditor's addition): non-default ground layouts + the LINE task through the project's run().
Only knob changed: integrated_flight.scattered_starts is replaced by explicit layouts (project code otherwise untouched)."""
import sys, json, math, multiprocessing as mp
from unittest import mock
import numpy as np
PROJ = '/home/claude/audit_src/InterIIT_Swarm_Integrated'
sys.path.insert(0, PROJ)


def layouts(n):
    L = {}
    s = 0.84
    # collinear rows (max 5 per row)
    rows = math.ceil(n / 5); per = math.ceil(n / rows)
    pts = []
    for i in range(n):
        r, c = divmod(i, per)
        pts.append([(c - (per - 1) / 2) * s, (r - (rows - 1) / 2) * s])
    L['collinear_rows_0.84'] = pts
    # tight grid at the preflight minimum (~0.81 m)
    g = math.ceil(math.sqrt(n)); s2 = 0.81
    L['tight_grid_0.81'] = [[(i % g - (g - 1) / 2) * s2, (i // g - (g - 1) / 2) * s2] for i in range(n)]
    # corner cluster
    L['corner_cluster'] = [[1.0 + (i % 3) * 0.84, 1.0 + (i // 3) * 0.84] for i in range(n)]
    # outer ring radius 2.35 (far from the formation, long transit)
    L['outer_ring_2.35'] = [[2.35 * math.cos(2 * math.pi * i / n), 2.35 * math.sin(2 * math.pi * i / n)] for i in range(n)]
    # crossing: two facing rows, labelled so the nearest-slot assignment must cross
    half = n // 2
    top = [[-2.0 + 0.84 * i, 1.6] for i in range(half)]
    bot = [[-2.0 + 0.84 * i, -1.6] for i in range(n - half)]
    L['two_rows_far'] = top + bot
    # one drone near the preflight geofence edge, others scattered tight
    base = [[(i % 3 - 1) * 0.84, (i // 3 - 1) * 0.84] for i in range(n)]
    base[0] = [2.65, 2.65]
    L['one_at_edge'] = base
    return L


def one(args):
    n, task, name, seed, secs = args
    import swarm_simulation.integrated_flight as IF
    lay = layouts(n)[name] if name != 'default' else None
    def fake(nn, sd, min_separation_m=.75, xy_bounds=None):
        return {f'D{i+1}': np.array([lay[i][0], lay[i][1], 0.0]) for i in range(nn)}
    try:
        if lay is None:
            r = IF.run(n=n, task=task, seconds=secs, seed=seed, output_dir=None)
        else:
            with mock.patch.object(IF, 'scattered_starts', fake):
                r = IF.run(n=n, task=task, seconds=secs, seed=seed, output_dir=None)
        return dict(n=n, task=task, layout=name, seed=seed, phase=r['phase'], wave_s=r['wave_started_s'], abort=(r['abort_reason'] or '')[:160],
                    minsep=r['min_true_center_separation_m'], tracking=r['mean_tracking_error_m'], events=[e[1] for e in r['events']][:6])
    except Exception as ex:
        return dict(n=n, task=task, layout=name, seed=seed, phase='EXCEPTION', abort=repr(ex)[:240])


if __name__ == '__main__':
    jobs = []
    for n in (4, 7, 10):
        for seed in (22, 42):
            jobs.append((n, 'line', 'default', seed, 50))
    for n in (7, 10):
        for name in layouts(n):
            jobs.append((n, 'circle', name, 1, 50))
    out = open('/home/claude/audit_out/layout_runs.jsonl', 'w')
    with mp.Pool(2) as pool:
        for r in pool.imap_unordered(one, jobs):
            out.write(json.dumps(r, default=str) + '\n'); out.flush()
    out.write(json.dumps({'DONE': True}) + '\n'); out.close()
