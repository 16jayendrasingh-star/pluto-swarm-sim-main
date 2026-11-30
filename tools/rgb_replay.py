#!/usr/bin/env python3
"""Replay a recording made by tools/estimator_probe.py --record through the RGB estimator, offline.

  python3 tools/rgb_replay.py rec.jsonl [--set q_z=1.5 --set range_bias_rw=0.001] [--series D2]

Feeds detections / barometer / armed telemetry exactly as rgb_estimator_node does (same arrival times), scores per axis
against the recorded truth (evaluation only) and can print the filter's bias states over time. Lets estimator tuning be
done on real simulator streams in seconds instead of re-running the simulation.
"""
import argparse
import bisect
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'swarm_v4'))
from swarm_v4.rgb.estimator import RgbConfig, SwarmRgbEstimator      # noqa: E402


def load(path):
    ev = [json.loads(l) for l in open(path) if l.strip()]
    ev.sort(key=lambda e: e['now'])
    return ev


def replay(events, cfg, delay=0.03, series=None, rate=50.0, baro_sigma=None):
    ids = sorted({e['d'] for e in events if 'd' in e and e['k'] == 'truth'})
    est = SwarmRgbEstimator(ids, cfg)
    truth = defaultdict(list)
    for e in events:
        if e['k'] == 'truth':
            truth[e['d']].append((e['t'], np.array(e['p'])))
    tt = {d: [t for t, _ in v] for d, v in truth.items()}
    rows, ser = [], []
    from collections import deque
    hist = {d: deque() for d in ids}
    jumps = []                                   # supervisor-style ESTIMATE_JUMP metric (window 0.3 s)
    nxt = events[0]['now']
    t_end = events[-1]['now']
    first = {}
    for e in events:
        while nxt <= e['now']:
            for d in ids:
                if d not in first:
                    continue
                try:
                    s = est.get_state(d, nxt, delay)
                except ValueError:
                    continue
                h = hist[d]
                h.append((nxt, np.array(s.position), np.array(s.velocity)))
                while h and nxt - h[0][0] > 0.5:
                    h.popleft()
                old = next((x for x in h if nxt - x[0] >= 0.3 - 1e-9), None)
                if old is not None:
                    jumps.append(float(np.linalg.norm(s.position - (old[1] + old[2] * (nxt - old[0])))))
                tc = nxt + delay
                i = bisect.bisect_left(tt[d], tc)
                if 0 < i < len(tt[d]):
                    t0, p0 = truth[d][i - 1]
                    t1, p1 = truth[d][i]
                    w = (tc - t0) / (t1 - t0)
                    pt = (1 - w) * p0 + w * p1
                    sig = s.pos_sigma
                    rows.append((nxt, d, *(s.position - pt), *sig, pt[2], s.status, s.baro_bias_m, s.inv_range_bias))
            nxt += 1.0 / rate
        k, now = e['k'], e['now']
        if k == 'det':
            fr = e['frame']
            for x in fr.get('detections', []):
                d, ray = x['drone_id'], x.get('ray')
                if ray and d in est.drones:
                    if est.drones[d].add_camera(float(fr['t_capture']), now, ray['o'], ray['d'], ray['sigma_ang'],
                                                ray['range_m'], ray['sigma_range_m'], max(float(x.get('quality', 1)), 0.3), now):
                        first.setdefault(d, now)
        elif k == 'baro' and e['d'] in est.drones:
            if math.isfinite(e['z']) and 0 < e['s'] < 2:
                est.drones[e['d']].add_baro(e['stamp'], now, e['z'], baro_sigma or e['s'], now)
        elif k == 'tel' and e['d'] in est.drones:
            x = json.loads(e['data'])
            if isinstance(x.get('armed'), bool):
                est.drones[e['d']].add_armed(min(float(x.get('stamp', now)), now), x['armed'], now)
    replay.jumps = jumps
    return rows


def summarize(rows, label=''):
    A = [r for r in rows if r[8] > 0.05]
    E = np.array([r[2:5] for r in A])
    S = np.maximum(np.array([r[5:8] for r in A]), 1e-6)
    out = {}
    for k, a in enumerate('xyz'):
        e, s = E[:, k], S[:, k]
        out[a] = (100 * np.sqrt(np.mean(e ** 2)), 100 * np.mean(e), 100 * np.percentile(np.abs(e), 95), 100 * np.max(np.abs(e)),
                  100 * np.mean(s), float(np.mean((e / s) ** 2)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('rec')
    ap.add_argument('--set', action='append', default=[], help='RgbConfig field=value')
    ap.add_argument('--series', default='')
    ap.add_argument('--lift', type=float, default=0.015)
    ap.add_argument('--baro-sigma', type=float, default=None, help='override the reported baro sigma')
    a = ap.parse_args()
    kw = {'lift_m': a.lift}
    for kv in a.set:
        k, v = kv.split('=')
        kw[k] = float(v)
    rows = replay(load(a.rec), RgbConfig(**kw), baro_sigma=a.baro_sigma)
    res = summarize(rows)
    J = np.array(replay.jumps) if replay.jumps else np.zeros(1)
    print('jump metric (supervisor trips at 0.30): max %.3f  n>0.20 %d  n>0.25 %d  n>0.30 %d  of %d' % (J.max(), (J > .2).sum(), (J > .25).sum(), (J > .3).sum(), len(J)))
    print(' '.join('%s: rms %.2f bias %+.2f p95 %.2f max %.1f sig %.2f nees %.2f |' % ((n,) + res[n]) for n in 'xyz'))
    per = defaultdict(list)
    for r in rows:
        if r[8] > 0.05:
            per[r[1]].append(r)
    for d, v in sorted(per.items()):
        e = np.array([r[4] for r in v])
        print('  %s z err mean %+.1f cm rms %.1f cm' % (d, 100 * e.mean(), 100 * np.sqrt((e ** 2).mean())))
    if a.series:
        v = [r for r in rows if r[1] == a.series]
        t0 = v[0][0]
        for r in v[:: int(len(v) / 40) or 1]:
            print('  t=%6.1f z_true %.2f ez %+6.1f sz %.1f bB %+6.1f b_inv %+8.5f %s' % (r[0] - t0, r[8], 100 * r[4], 100 * r[7], 100 * r[10], r[11], r[9]))


if __name__ == '__main__':
    main()
