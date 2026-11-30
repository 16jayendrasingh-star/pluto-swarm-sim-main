#!/usr/bin/env python3
"""One text line-block per flight log in ~/swarm_hw_logs: drones, markers, outcome, phases, battery, heights, faults.

    python3 tools/flight_log_index.py > FLIGHT_LOG_INDEX.txt
    python3 tools/flight_log_index.py --since live_20261129_180000

Read-only. Written 2026-11-29 for the hand-over to another PC.
"""
import argparse
import collections
import glob
import json
import os
import sys

import numpy as np

LOG_DIR = os.path.expanduser('~/swarm_hw_logs')
STEADY = {'SETTLE', 'HOVER', 'ACQUIRE', 'WAVE', 'RECOVERY', 'PLAN', 'TRANSITION', 'COMPLETE'}


def summarize(path):
    out = {'name': os.path.basename(path)}
    rep = sorted(glob.glob(os.path.join(path, 'mission_v4_n*_report.json')))
    r = None
    if rep:
        try:
            r = json.load(open(rep[0]))
        except (OSError, ValueError):
            r = None
    out['report'] = r
    marker, batt, zs, zmax, tilt = {}, collections.defaultdict(list), collections.defaultdict(list), {}, {}
    ip = {}
    t0 = None
    ph = None
    rec = os.path.join(path, 'record.jsonl')
    if os.path.exists(rec):
        with open(rec) as f:
            for line in f:
                try:
                    x = json.loads(line)
                except ValueError:
                    continue
                tp, d = x.get('topic', ''), x.get('data') or {}
                if tp == '/swarm/mission_status':
                    ph = d.get('phase')
                    t0 = t0 or d.get('mission_t0')
                elif tp == '/swarm/perception/detections':
                    for q in d.get('detections') or []:
                        marker[q.get('drone_id')] = q.get('marker_id')
                elif tp.endswith('/telemetry'):
                    dr = d.get('drone_id')
                    if d.get('battery_v_per_cell') and d.get('armed'):
                        batt[dr].append(d['battery_v_per_cell'])
                    r_ = d.get('roll')
                    if d.get('armed') and r_ is not None:
                        tilt[dr] = max(tilt.get(dr, 0.0), abs(np.degrees(r_)), abs(np.degrees(d.get('pitch') or 0)))
                elif tp.endswith('/estimated_state') and t0:
                    dr = tp.split('/')[2]
                    z = d['p'][2]
                    zmax[dr] = max(zmax.get(dr, -9), z)
                    if ph in STEADY:
                        zs[dr].append(z)
                elif tp == '/swarm/plant_status':
                    for dr, l in (d.get('links') or {}).items():
                        if l.get('voltage_v') and dr not in ip:
                            ip[dr] = True
    out.update(marker=marker, batt=batt, zs=zs, zmax=zmax, tilt=tilt)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--since', default='')
    a = ap.parse_args()
    paths = sorted(p for p in glob.glob(os.path.join(LOG_DIR, '*_2*')) if os.path.isdir(p) and os.path.basename(p) >= a.since)
    counts = collections.Counter()
    print(f'Flight log index of {LOG_DIR} ({len(paths)} runs). Drone ids are as in THAT run\'s config: identify the')
    print('physical drone by its marker (2 = MAC ..f7:50, 1 = ..af:29, 0 = ..a9:69, 3 = ..af:b7 new).')
    print('z = estimated height in SETTLE/HOVER/WAVE (mean +- sd, range); max = highest estimate; tilt = max |roll|,|pitch|.\n')
    for p in paths:
        s = summarize(p)
        r = s['report']
        if r is None:
            print(f"{s['name']}: no report (aborted before the end, or dry/sim run)")
            counts['no report'] += 1
            continue
        out = r.get('outcome')
        counts[out] += 1
        cfg = r.get('config') or {}
        ph = r.get('phase_seconds') or {}
        print(f"{s['name']}  {out}  task={','.join(cfg.get('tasks') or [])} n={cfg.get('n')}  "
              f"phases: {', '.join(f'{k} {v:.1f}s' for k, v in ph.items())}"
              + (f"  stop={r.get('stop_reason')}" if r.get('stop_reason') not in (None, 'SHUTDOWN') else ''))
        for e in r.get('events') or []:
            if e[1] in ('MISSION_END', 'ARM_AFTER_PREFLIGHT', 'PREFLIGHT_REJECTED') or 'REJECT' in e[1] or 'TIMEOUT' in e[1]:
                print(f"    event t={e[0]:.1f} {e[1]} {e[2][:150]}")
        for dr in sorted(set(s['marker']) | set(s['zmax'])):
            if dr is None:
                continue
            b = s['batt'].get(dr)
            z = s['zs'].get(dr)
            line = f"    {dr} marker {s['marker'].get(dr)}"
            if b:
                line += f" | battery {b[0]:.2f}->{min(b):.2f} V"
            if z:
                zz = np.array(z)
                line += f" | z {zz.mean():.2f}+-{zz.std() * 100:.0f}cm ({zz.min():.2f}-{zz.max():.2f})"
            if dr in s['zmax']:
                line += f" | max {s['zmax'][dr]:.2f} m"
            if dr in s['tilt']:
                line += f" | tilt {s['tilt'][dr]:.0f} deg"
            print(line)
        seen = set()
        fl = []
        for f in r.get('faults_logged') or []:
            key = (f[1], f[2])
            if f[3] == 'INFO' or key in seen:
                continue
            seen.add(key)
            fl.append(f"{f[1] or 'swarm'}:{f[2]}({f[3]})")
        if fl:
            print('    faults: ' + ', '.join(fl[:14]) + (' ...' if len(fl) > 14 else ''))
    print('\nTotals:', dict(counts))
    return 0


if __name__ == '__main__':
    sys.exit(main())
