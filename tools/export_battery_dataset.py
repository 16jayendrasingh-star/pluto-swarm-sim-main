#!/usr/bin/env python3
"""Export every live flight in ~/swarm_hw_logs as a battery-modelling dataset (one CSV per drone per flight).

    python3 tools/export_battery_dataset.py [--out DIR] [--logs DIR]

Layout (DIR defaults to ./Drone_Battery_Modelling):
    drone_specs.csv            one row per physical drone (marker, MAC, IP, current throttle model; unknown = NA)
    D1/ D2/ D3/ D4/            flight_01.csv ... per physical drone, chronological
    Unidentified/              flights whose marker was not yet on a known drone (or never seen by the camera)
    thrust_data.csv            1 s steady-hover windows: battery voltage vs throttle needed to hold height
    experiment_notes.txt       sources, units, how each column was made, flight index

Rows are the recorded telemetry messages of that drone (the recorder keeps ~4-5 per second), from the first to the
last message of the run. Nothing is interpolated or invented: a value that is not in the log is written as NA.
"""
import argparse
import datetime
import glob
import json
import os
import re
import sys
from bisect import bisect_left

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fit_hover_throttle as FIT  # noqa: E402  (same drone identity + steady-window method as ./fit_throttle.sh)

NA = 'NA'
HEIGHT_MATCH_S = 0.25          # estimated height used only if recorded within this time of the telemetry row
HW_YAML = os.path.join(HERE, '..', 'src', 'swarm_v4', 'config', 'hardware.yaml')
COLUMNS = ['timestamp', 'flight_id', 'drone_id', 'battery_voltage', 'throttle', 'height', 'target_height', 'roll',
           'pitch']


def physical_drones():
    """marker -> dict(drone_id, mac, ip, first_log, hardware.yaml entry). drone_id = slot in hardware.yaml."""
    drones = (yaml.safe_load(open(HW_YAML)) or {}).get('drones') or {}
    out = {}
    for slot, d in drones.items():
        m = (d or {}).get('marker_id')
        if m in FIT.MARKERS:
            mac = re.search(r'MAC (\S+)', FIT.MARKERS[m][0])
            out[m] = dict(drone_id=slot, mac=mac.group(1) if mac else NA, ip=d.get('ip') or NA,
                          first_log=FIT.MARKERS[m][1], cfg=d)
    return out


def fmt(v, nd):
    if v is None:
        return NA
    try:
        v = float(v)
    except (TypeError, ValueError):
        return NA
    return NA if not np.isfinite(v) else f'{v:.{nd}f}'


def read_run(path):
    """Everything needed from one record.jsonl."""
    r = dict(tel={}, est={}, marker={}, phases=[], events=[], start=None, t0=None, task=None, outcome=None)
    try:
        f = open(os.path.join(path, 'record.jsonl'))
    except OSError:
        return None
    with f:
        for line in f:
            try:
                x = json.loads(line)
            except ValueError:
                continue
            tp, d, t = x.get('topic', ''), x.get('data') or {}, x.get('t')
            if t is None:
                continue
            if tp == '/recorder/start':
                r['start'] = d
            elif tp == '/swarm/mission_status':
                r['t0'] = r['t0'] or d.get('mission_t0')
                if not r['phases'] or r['phases'][-1][1] != d.get('phase'):
                    r['phases'].append((t, d.get('phase')))
                r['events'] = d.get('events') or r['events']
                r['task'] = d.get('task') or r['task']
                r['outcome'] = d.get('outcome') or r['outcome']
            elif tp == '/swarm/perception/detections':
                for q in d.get('detections') or []:
                    if q.get('marker_id') is not None:
                        r['marker'][q['drone_id']] = int(q['marker_id'])
            else:
                m = re.match(r'/swarm/(D\d+)/(estimated_state|telemetry)$', tp)
                if not m:
                    continue
                slot, kind = m.groups()
                if kind == 'estimated_state':
                    p = d.get('p')
                    r['est'].setdefault(slot, []).append((t, p[2] if p and len(p) == 3 else None,
                                                          (d.get('v') or [None] * 3)[2]))
                else:
                    r['tel'].setdefault(slot, []).append((t, d))
    reports = glob.glob(os.path.join(path, 'mission_v4_*_report.json'))
    try:
        r['outcome'] = json.load(open(reports[0])).get('outcome') or 'NO_OUTCOME_IN_REPORT' if reports else \
            'NO_REPORT (stopped before the end, e.g. Ctrl-C / kill)'
    except (OSError, ValueError):
        r['outcome'] = 'REPORT_UNREADABLE'
    return r


def phase_at(phases, t):
    i = bisect_left([p[0] for p in phases], t + 1e-9) - 1
    return phases[i][1] if i >= 0 else None


def hover_height(events):
    for e in events:
        if len(e) >= 3 and e[1] == 'HOVER_STARTED':
            m = re.search(r' at ([0-9.]+) m', str(e[2]))
            if m:
                return float(m.group(1))
    return None


def steady_windows(r, slot):
    """Same filter as tools/fit_hover_throttle.flight_windows, keeping each window's start time."""
    if r['t0'] is None:
        return []
    est = [(t, z, vz) for t, z, vz in r['est'].get(slot, [])
           if z is not None and vz is not None and phase_at(r['phases'], t) in FIT.STEADY_PHASES]
    tel = [(t, d['rc_sent'][2], d['battery_v_per_cell'], max(abs(d.get('roll') or 0.0), abs(d.get('pitch') or 0.0)))
           for t, d in r['tel'].get(slot, [])
           if phase_at(r['phases'], t) in FIT.STEADY_PHASES and d.get('state') == 'FLYING' and d.get('rc_sent')
           and d.get('battery_v_per_cell')]
    if not est or not tel:
        return []
    e, tt_all = np.array(est, float), np.array(tel, float)
    rows = []
    for s in np.arange(e[0, 0], e[-1, 0] - 1.0, 1.0):
        ee = e[(e[:, 0] >= s) & (e[:, 0] < s + 1)]
        tt = tt_all[(tt_all[:, 0] >= s) & (tt_all[:, 0] < s + 1)]
        if len(ee) < 3 or len(tt) < 2 or ee[:, 1].min() < 0.4:
            continue
        if np.degrees(tt[:, 3].max()) > 6.0 or tt[:, 1].max() >= 1875 or tt[:, 1].min() <= 1100:
            continue
        accel = np.polyfit(ee[:, 0] - s, ee[:, 2], 1)[0]
        if abs(accel) > 0.8:
            continue
        rows.append((s, float(tt[:, 2].mean()), float(tt[:, 1].mean()), float(accel),
                     float(tt[:, 1].mean() - accel * FIT.COUNTS_PER_MPS2), float(ee[:, 1].mean())))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='Drone_Battery_Modelling')
    ap.add_argument('--logs', default=FIT.LOG_DIR)
    a = ap.parse_args()
    phys = physical_drones()
    runs = sorted(p for p in glob.glob(os.path.join(a.logs, 'live_*')) if os.path.isdir(p))
    flights = {}             # folder -> [(run name, slot, marker, run dict)]
    skipped = []
    for p in runs:
        name = os.path.basename(p)
        r = read_run(p)
        if r is None:
            skipped.append((name, 'no record.jsonl'))
            continue
        any_flight = False
        for slot, rows in sorted(r['tel'].items()):
            if any(d.get('dry_run') for _, d in rows):
                continue
            if not any(d.get('armed') for _, d in rows):
                continue
            any_flight = True
            m = r['marker'].get(slot)
            info = phys.get(m)
            folder = info['drone_id'] if info and name >= info['first_log'] else 'Unidentified'
            flights.setdefault(folder, []).append((name, slot, m, r))
        if not any_flight:
            skipped.append((name, 'no drone armed (preflight refused / aborted / dry run)'))
    os.makedirs(a.out, exist_ok=True)
    index, thrust = [], []
    for folder in sorted(flights):
        fl = flights[folder]
        width = max(2, len(str(len(fl))))
        os.makedirs(os.path.join(a.out, folder), exist_ok=True)
        for i, (name, slot, m, r) in enumerate(fl, 1):
            fid = f'F{i:0{width}d}'
            did = folder if folder != 'Unidentified' else (f'UNK_M{m}' if m is not None else 'UNK')
            tel = r['tel'][slot]
            est = r['est'].get(slot, [])
            et = [e[0] for e in est]
            hz = hover_height(r['events'])
            t_first = tel[0][0]
            out_rows, n_h, n_tgt = [], 0, 0
            for t, d in tel:
                h = None
                if et:
                    j = bisect_left(et, t)
                    best = min((k for k in (j - 1, j) if 0 <= k < len(et)), key=lambda k: abs(et[k] - t))
                    if abs(et[best] - t) <= HEIGHT_MATCH_S:
                        h = est[best][1]
                tgt = hz if hz is not None and phase_at(r['phases'], t) == 'HOVER' else None
                att = bool(d.get('attitude_valid'))
                rc = d.get('rc_sent')
                n_h += h is not None
                n_tgt += tgt is not None
                out_rows.append([fmt(t - t_first, 2), fid, did, fmt(d.get('battery_v_per_cell'), 3),
                                 str(int(rc[2])) if rc and len(rc) >= 3 and rc[2] is not None else NA,
                                 fmt(h, 3), fmt(tgt, 2),
                                 fmt(np.degrees(d['roll']), 2) if att and d.get('roll') is not None else NA,
                                 fmt(np.degrees(d['pitch']), 2) if att and d.get('pitch') is not None else NA])
            fn = f'flight_{i:0{width}d}.csv'
            with open(os.path.join(a.out, folder, fn), 'w') as f:
                f.write(','.join(COLUMNS) + '\n')
                f.writelines(','.join(row) + '\n' for row in out_rows)
            cfg = {}
            try:
                cfg = json.loads((r['start'] or {}).get('config') or '{}')
            except ValueError:
                pass
            v = [d.get('battery_v_per_cell') for _, d in tel if d.get('battery_v_per_cell')]
            fly = [t for t, d in tel if d.get('state') == 'FLYING']
            index.append(dict(folder=folder, file=fn, flight_id=fid, drone_id=did, log=name, slot=slot,
                              marker=NA if m is None else m, wall=(r['start'] or {}).get('wall_time') or NA,
                              task=r['task'] or NA, outcome=r['outcome'] or NA,
                              hw=os.path.basename(cfg.get('hardware_config') or '') or NA,
                              rows=len(out_rows), dur=tel[-1][0] - t_first,
                              air=(fly[-1] - fly[0]) if fly else 0.0,
                              v0=v[0] if v else None, v1=v[-1] if v else None, n_h=n_h, n_tgt=n_tgt,
                              hz=hz))
            if folder != 'Unidentified' and name not in FIT.SKIP_LOGS:
                for s, vv, thr, acc, need, z in steady_windows(r, slot):
                    thrust.append([did, fid, name, fmt(s - t_first, 2), fmt(vv, 3), fmt(thr, 1), fmt(acc, 3),
                                   fmt(need, 1), fmt(z, 3)])
    with open(os.path.join(a.out, 'thrust_data.csv'), 'w') as f:
        f.write('drone_id,flight_id,log_folder,window_start_s,battery_voltage,mean_throttle,vertical_accel_mps2,'
                'hover_throttle_needed,mean_height\n')
        f.writelines(','.join(r) + '\n' for r in thrust)
    counts = {}
    for e in index:
        counts[e['folder']] = counts.get(e['folder'], 0) + 1
    with open(os.path.join(a.out, 'drone_specs.csv'), 'w') as f:
        f.write('drone_id,marker_id,mac,ip,battery_cells,mass_g,battery_capacity_mAh,motor,propeller,'
                'hover_throttle,hover_counts_per_volt,hover_ref_v_per_cell,hover_comp_max_counts,roll_trim,'
                'pitch_trim,first_log_on_this_drone,flights_exported\n')
        cells = ((yaml.safe_load(open(HW_YAML)) or {}).get('telemetry') or {}).get('cells')
        for m, info in sorted(phys.items(), key=lambda kv: kv[1]['drone_id']):
            c = info['cfg']
            f.write(','.join(str(x) for x in (
                info['drone_id'], m, info['mac'], info['ip'], cells if cells is not None else NA, NA, NA, NA, NA,
                c.get('hover_throttle', NA), c.get('hover_counts_per_volt', NA), c.get('hover_ref_v_per_cell', NA),
                c.get('hover_comp_max_counts', NA), c.get('roll_trim', NA), c.get('pitch_trim', NA),
                info['first_log'], counts.get(info['drone_id'], 0))) + '\n')
    write_notes(a.out, index, skipped, thrust, phys)
    print(f'{len(index)} flights from {len(runs)} live logs -> {os.path.abspath(a.out)}')
    for k in sorted(counts):
        print(f'  {k}: {counts[k]} flights')
    print(f'  thrust_data.csv: {len(thrust)} steady 1 s windows; skipped logs: {len(skipped)}')


def write_notes(out, index, skipped, thrust, phys):
    L = []
    w = L.append
    w('Drone battery modelling dataset - Pluto swarm (pluto-swarm-sim)')
    w(f'Exported {datetime.datetime.now():%Y-%m-%d %H:%M} by tools/export_battery_dataset.py from ~/swarm_hw_logs '
      '(live_* runs, record.jsonl).')
    w('')
    w('MISSING VALUES: NA = not available (not recorded in the log at that moment). Nothing is interpolated.')
    w('')
    w('DRONES (identified by ArUco marker id; drone_id = slot name in hardware.yaml, which the 4-drone runs use)')
    for m, i in sorted(phys.items(), key=lambda kv: kv[1]['drone_id']):
        w(f'  {i["drone_id"]}: marker {m}, MAC {i["mac"]}, IP {i["ip"]}, marker on this drone since {i["first_log"]}')
    w('  Slot names in the logs change between configs (e.g. marker 0 flew as D1 alone and as D4 in the 4-drone runs);')
    w('  every flight here is filed under the PHYSICAL drone. Unidentified/ = marker used before it was put on a')
    w('  known drone, or never seen by the camera (drone_id UNK_M<marker> / UNK). Do not mix those into a model.')
    w('')
    w('COLUMNS (D*/flight_*.csv)')
    w('  timestamp       s, from this drone\'s first recorded telemetry message of the run (the whole recording:')
    w('                  pre-arm on the floor, take-off, flight, landing, after disarm). ~4-5 rows/s (recorder rate,')
    w('                  not evenly spaced).')
    w('  flight_id       F01.. per drone, chronological (see FLIGHT INDEX for the log folder).')
    w('  drone_id        physical drone (see DRONES).')
    w('  battery_voltage V per cell (1S LiPo), the Pluto\'s own raw reading (not smoothed). Note: the reading jumps')
    w('                  UP by 0.03-0.13 V in the first 2-4 s after arming, then drains normally; it is slow/coarse.')
    w('  throttle        RC throttle counts actually sent to the drone (1000-2000; ~900-1000 = disarmed / idle).')
    w('  height          m, the estimator\'s fused height (camera + barometer) recorded within 0.25 s of the row;')
    w('                  NA if none. Floor ~0.0 m.')
    w('  target_height   m, the commanded hover height. Only known exactly in the HOVER phase of hover missions')
    w('                  (constant, from the HOVER_STARTED event). The take-off ramp, wave and landing references')
    w('                  are not recorded in these logs -> NA.')
    w('  roll, pitch     degrees, drone attitude from its telemetry; NA when the drone marked attitude not valid.')
    w('')
    w('thrust_data.csv: every steady 1 s window (phases SETTLE..WAVE, height > 0.4 m, tilt < 6 deg, throttle not at a')
    w('  limit, |vertical accel| < 0.8 m/s^2). hover_throttle_needed = mean_throttle - vertical_accel x 75 counts per')
    w('  m/s^2 (the controller\'s thrust gain) = throttle that would have held height exactly. window_start_s is on')
    w('  the same time axis as that flight\'s CSV. Same method as ./fit_throttle.sh. Unidentified flights and')
    w(f'  hand-push tests ({", ".join(sorted(FIT.SKIP_LOGS))}) are left out. {len(thrust)} windows.')
    w('')
    w('drone_specs.csv: marker / MAC / IP and the CURRENT throttle model in hardware.yaml (hover = hover_throttle +')
    w('  hover_counts_per_volt x (hover_ref_v_per_cell - V)). Mass, battery capacity, motor, propeller are not in')
    w('  the project files -> NA (fill in by hand).')
    w('')
    w('CAVEATS')
    w('  * Flights were often flown back to back with short rests: motors and pack were warm (thrust needed rises')
    w('    ~50 counts over ~90 s of flight and recovers after rest).')
    w('  * Some flights ended in a fall / fault landing at low voltage (3.70-3.80 V); outcome is in the index.')
    w('  * The controller settings (gains, battery compensation, take-off) changed between days; the hardware config')
    w('    of each flight is in the index.')
    w('')
    w('FLIGHT INDEX')
    w('folder/file | flight_id | drone_id | log folder | slot in log | marker | start (wall) | task | outcome | '
      'hardware config | rows | recorded s | airborne s | V first->last | rows with height | rows with target')
    for e in index:
        w(f'{e["folder"]}/{e["file"]} | {e["flight_id"]} | {e["drone_id"]} | {e["log"]} | {e["slot"]} | {e["marker"]} | '
          f'{e["wall"]} | {e["task"]} | {e["outcome"]} | {e["hw"]} | {e["rows"]} | {e["dur"]:.1f} | {e["air"]:.1f} | '
          f'{fmt(e["v0"], 3)}->{fmt(e["v1"], 3)} | {e["n_h"]} | {e["n_tgt"]}')
    w('')
    w('LOGS WITH NO FLIGHT (not exported)')
    for n, why in skipped:
        w(f'  {n}: {why}')
    open(os.path.join(out, 'experiment_notes.txt'), 'w').write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
