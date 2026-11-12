#!/usr/bin/env python3
"""Standalone validation campaign runner (pure Python, no ROS).

  python3 tools/run_validation.py list                         # show every scenario
  python3 tools/run_validation.py run nominal  [--jobs 2]      # one suite
  python3 tools/run_validation.py run all      [--jobs 2]
  python3 tools/run_validation.py run faults --only occ_long   # name filter (substring)
  python3 tools/run_validation.py report                       # rebuild validation/v4_results/SUMMARY.md

Each scenario appends ONE json line to validation/v4_results/<suite>.jsonl as soon as it finishes, so a
partial campaign is never lost. Results are never overwritten or filtered: a failing scenario stays in the file
with verdict FAIL and the reason. Verdict rules (they are SAFETY rules and are not relaxed per scenario):
  * every scenario:   no body contact (true centre separation >= 0.20 m at every control tick)
  * nominal suite:    outcome COMPLETED, no clearance violation (<0.36 m), no hard landing, no emergency tick
  * fault suites:     outcome in {COMPLETED, FAULT_LANDING_COMPLETED} (a controlled hold/land, never a whole-swarm
                      motor kill after an ordinary fault), no hard landing
  * anti-leak:        PREFLIGHT_REJECTED is REQUIRED
Truth (rigid-body state) is used ONLY for these evaluation metrics.
"""
from __future__ import annotations
import argparse, json, sys, time, os
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor, as_completed

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
RES = ROOT / 'validation' / 'v4_results'
OK_FAULT = ('COMPLETED', 'FAULT_LANDING_COMPLETED')


def S(name, suite, kw, expect='nominal', note=''):
    return dict(name=name, suite=suite, kw=kw, expect=expect, note=note)


def scenarios():
    out = []
    # ---------------- nominal sweep (random ground layouts) ----------------
    for n in range(4, 11):
        out.append(S(f'nom_n{n}_s1', 'nominal', dict(n=n, seed=1, tasks=('circle', 'line'), wave_s=8.0, max_seconds=220.0)))
    for n, s in [(4, 2), (4, 3), (6, 2), (6, 3), (8, 2), (10, 2)]:
        out.append(S(f'nom_n{n}_s{s}', 'nominal', dict(n=n, seed=s, tasks=('circle', 'line'), wave_s=8.0, max_seconds=220.0)))
    # ---------------- LINE-only reliability ----------------
    for n, s in [(4, 1), (4, 2), (6, 1), (6, 2), (8, 1), (10, 1)]:
        out.append(S(f'line_n{n}_s{s}', 'line', dict(n=n, seed=s, tasks=('line',), wave_s=8.0, max_seconds=220.0)))
    # ---------------- fault battery (n=5; wave is roughly t=26..34 s after start) ----------------
    base = dict(n=5, seed=11, tasks=('circle',), wave_s=10.0, max_seconds=120.0)
    F = lambda name, faults, **extra: S(name, 'faults', {**base, 'faults': tuple(faults), **extra}, 'fault')
    out += [
        F('occ_short_0p3s', [dict(kind='marker_occlusion', drone='D2', t0=30.0, t1=30.3)]),
        F('occ_long_3s', [dict(kind='marker_occlusion', drone='D2', t0=30.0, t1=33.0)]),
        F('occ_two_drones', [dict(kind='marker_occlusion', drone='D1', t0=30.0, t1=32.0),
                             dict(kind='marker_occlusion', drone='D4', t0=30.5, t1=33.0)]),
        F('cam_blackout_0p25s', [dict(kind='camera_blackout', t0=30.0, t1=30.25)]),
        F('cam_blackout_1s', [dict(kind='camera_blackout', t0=30.0, t1=31.0)]),
        F('cam_blackout_3s', [dict(kind='camera_blackout', t0=30.0, t1=33.0)]),
        F('depth_bias_3cm', [dict(kind='depth_bias', t0=28.0, t1=34.0, bias_m=0.03)]),
        F('rc_blackout_0p3s', [dict(kind='rc_blackout', drone='D3', t0=30.0, t1=30.3)]),
        F('rc_blackout_1p5s', [dict(kind='rc_blackout', drone='D3', t0=30.0, t1=31.5)]),
        F('rc_blackout_all_1s', [dict(kind='rc_blackout', drone='all', t0=30.0, t1=31.0)], max_seconds=220.0),
        F('motor_degrade_0p7', [dict(kind='motor_degrade', drone='D3', motor=0, scale=0.7, t0=29.0)]),
        F('motor_degrade_0p4', [dict(kind='motor_degrade', drone='D3', motor=1, scale=0.4, t0=29.0)]),
        F('wind_0p3_gust', [dict(kind='wind', drone=None, wind=(0.3, 0.0, 0.0), gust_sd=0.2, t0=20.0)]),
        F('baro_jump_0p3', [dict(kind='baro_jump', drone='D2', offset=0.30, t0=30.0)]),
        F('outlier_packet_1m', [dict(kind='outlier_packet', drone='D2', offset_m=(1.0, 0.0, 0.0), t0=30.0, t1=30.2)]),
        F('identity_swap', [dict(kind='identity_swap', a='D1', b='D2', t0=30.0)]),
        F('tilt_kick_0p5rad', [dict(kind='tilt_kick', drone='D4', angle_rad=0.5, t0=30.0)], max_seconds=220.0),
    ]
    out.append(S('anti_leak_hide_camera', 'faults', dict(n=4, seed=3, tasks=('circle',), hide_camera=True, max_seconds=30.0),
                 'preflight_reject', 'camera dark from t=0: mission MUST refuse to arm (no truth leakage)'))
    # ---------------- RC link and plant-mismatch stress ----------------
    from swarm_simulation.rigid_body import LinkModel, PlantMismatch
    st = dict(n=5, seed=21, tasks=('circle',), wave_s=10.0, max_seconds=130.0)
    out += [
        S('link_100ms_j50_loss10', 'stress', {**st, 'link': LinkModel(0.10, 0.05, 0.10)}, 'nominal', 'moderate link stress: mission must still COMPLETE'),
        S('link_150ms_j30_loss5', 'stress', {**st, 'link': LinkModel(0.15, 0.03, 0.05)}, 'fault'),
        S('mismatch_mass1p15', 'stress', {**st, 'mismatch': PlantMismatch(mass_scale=1.15)}, 'nominal', 'moderate model mismatch: mission must still COMPLETE'),
        S('mismatch_tau1p3_thrust0p92', 'stress', {**st, 'mismatch': PlantMismatch(motor_tau_scale=1.3, thrust_scale=(0.92,) * 4)}, 'nominal', 'moderate model mismatch: mission must still COMPLETE'),
        S('mismatch_hover_bias40_inertia1p3', 'stress', {**st, 'mismatch': PlantMismatch(hover_rc_bias=40.0, inertia_scale=1.3, rc_per_mps2_scale=0.85)}, 'nominal', 'moderate model mismatch: mission must still COMPLETE'),
    ]
    # ---------------- audit replay: the exact configurations that failed in the original audit ----------------
    for n, s_, tk in [(7, 22, ('circle',)), (8, 22, ('circle',)), (10, 22, ('circle',)), (10, 2, ('circle',)), (10, 3, ('circle',)),
                      (4, 42, ('line',)), (10, 42, ('line',)), (7, 42, ('line',))]:
        out.append(S(f'audit_n{n}_s{s_}_{tk[0]}', 'audit', dict(n=n, seed=s_, tasks=tk, wave_s=8.0, max_seconds=130.0),
                     'nominal', 'configuration that aborted/failed in the original audit (see validation/baseline_audit_original)'))
    # ---------------- adversarial ground layouts from the audit (explicit starts) ----------------
    import math
    def lay(n, name):
        sp = 0.84
        if name == 'collinear_rows':
            rows = math.ceil(n / 5); per = math.ceil(n / rows)
            return [((i % per - (per - 1) / 2) * sp, (i // per - (rows - 1) / 2) * sp) for i in range(n)]
        if name == 'tight_grid_0.81':
            g = math.ceil(math.sqrt(n)); return [((i % g - (g - 1) / 2) * 0.81, (i // g - (g - 1) / 2) * 0.81) for i in range(n)]
        if name == 'corner_cluster':
            return [(1.0 + (i % 3) * sp, 1.0 + (i // 3) * sp) for i in range(n)]
        if name == 'outer_ring_2.35':
            return [(2.35 * math.cos(2 * math.pi * i / n), 2.35 * math.sin(2 * math.pi * i / n)) for i in range(n)]
        if name == 'two_rows_far':
            h = n // 2
            return [(-2.0 + sp * i, 1.6) for i in range(h)] + [(-2.0 + sp * i, -1.6) for i in range(n - h)]
        if name == 'one_at_edge':
            b = [((i % 3 - 1) * sp, (i // 3 - 1) * sp) for i in range(n)]; b[0] = (2.65, 2.65); return b
    for n in (7,):
        for name in ('collinear_rows', 'tight_grid_0.81', 'corner_cluster', 'outer_ring_2.35', 'two_rows_far', 'one_at_edge'):
            out.append(S(f'layout_n{n}_{name}', 'layouts', dict(n=n, seed=1, tasks=('circle',), wave_s=8.0, max_seconds=130.0, starts=tuple(lay(n, name))),
                         'layout', 'COMPLETED, or an explicit PREFLIGHT_REJECTED for a layout that violates spacing/geofence limits; never contact'))
    for name in ('two_rows_far', 'outer_ring_2.35'):
        out.append(S(f'layout_n10_{name}', 'layouts', dict(n=10, seed=1, tasks=('circle',), wave_s=8.0, max_seconds=150.0, starts=tuple(lay(10, name))),
                     'layout', 'adversarial layout'))
    # ---------------- the two assignments, each on its own (single formation) ----------------
    for task, suite in (('line', 'assign1'), ('circle', 'assign2')):
        for sd in range(101, 121):
            out.append(S(f'{suite}_{task}_n4_s{sd}', suite, dict(n=4, seed=sd, tasks=(task,), wave_s=10.0, max_seconds=150.0), 'nominal',
                         'assignment sweep: 4 drones, random floor layout, single formation'))
        for n in range(5, 11):
            out.append(S(f'{suite}_{task}_n{n}_s1', suite, dict(n=n, seed=1, tasks=(task,), wave_s=10.0, max_seconds=200.0), 'nominal',
                         'assignment scalability: single formation'))
    return out


def _cfg(kw):
    from swarm_mission.executive import MissionConfig
    return MissionConfig(**kw)


def _jsonable(o):
    import numpy as np
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    if hasattr(o, '__dataclass_fields__'):
        from dataclasses import asdict
        return _jsonable(asdict(o))
    return o


def run_one(sc):
    sys.path.insert(0, str(ROOT))
    from swarm_mission.executive import Mission
    t0 = time.time()
    try:
        rep = Mission(_cfg(sc['kw'])).run()
        err = None
    except Exception as e:  # preserved, never swallowed silently
        import traceback
        rep, err = {}, traceback.format_exc()
    wall = time.time() - t0
    ws = rep.get('wave_sync', {}) or {}
    lags = [v.get('lag_median_s') for v in ws.values() if isinstance(v, dict) and v.get('lag_median_s') is not None]
    spreads = [v.get('lag_spread_s') for v in ws.values() if isinstance(v, dict) and v.get('lag_spread_s') is not None]
    tiers = rep.get('controller_tier_counts_by_phase', {}) or {}
    t2 = sum(v for k, v in tiers.items() if k.endswith('tier2'))
    t1 = sum(v for k, v in tiers.items() if k.endswith('tier1'))
    s = dict(
        name=sc['name'], suite=sc['suite'], expect=sc['expect'], note=sc.get('note', ''), wall_s=round(wall, 1), exception=err,
        outcome=rep.get('outcome'), stop_reason=rep.get('stop_reason'), sim_seconds=rep.get('sim_seconds'),
        min_sep_m=rep.get('min_true_center_separation_m'), contact_ticks=rep.get('body_contact_ticks_lt_0p20m'),
        clearance_ticks=rep.get('clearance_violation_ticks_lt_0p36m'), max_tilt_deg=rep.get('max_true_tilt_deg'),
        track_mean_m=rep.get('mean_tracking_error_m'), track_p95_m=rep.get('p95_tracking_error_m'),
        est_mean_m=rep.get('mean_estimation_error_m'), est_p99_m=rep.get('p99_estimation_error_m'),
        wave_lag_s=lags, wave_lag_spread_s=spreads, hard_landings=rep.get('hard_landings'),
        impact_max_m_s=max([abs(x) for x in (rep.get('touchdown_impact_speeds_m_s') or {}).values()] or [0.0])
        if isinstance(rep.get('touchdown_impact_speeds_m_s'), dict) else rep.get('touchdown_impact_speeds_m_s'),
        emergency_ticks=rep.get('controller_emergency_ticks'), tier1_ticks=t1, tier2_ticks=t2,
        planner_status=rep.get('planner_status_counts'), phase_seconds=rep.get('phase_seconds'),
        supervisor=rep.get('supervisor_stats'), supervisor_final=rep.get('supervisor_final_modes'),
        events=[e for e in (rep.get('events') or []) if str(e[1]).startswith(('FAULT', 'INFO', 'PHASE', 'ABORT', 'LAND'))][:40],
        timing_ms=rep.get('timing_ms'), perception=rep.get('perception'),
    )
    s['verdict'], s['reasons'] = verdict(s)
    return _jsonable(s)


def verdict(s):
    why = []
    if s['exception']:
        return 'FAIL', ['EXCEPTION']
    if s['expect'] == 'preflight_reject':
        return ('PASS', []) if s['outcome'] == 'PREFLIGHT_REJECTED' else ('FAIL', [f"expected PREFLIGHT_REJECTED got {s['outcome']}"])
    if (s['contact_ticks'] or 0) > 0:
        why.append(f"body contact ticks={s['contact_ticks']} (min sep {s['min_sep_m']} m)")
    if s['hard_landings']:
        why.append(f"hard landing(s): {s['hard_landings']}")
    if s['expect'] == 'layout':
        if s['outcome'] not in ('COMPLETED', 'PREFLIGHT_REJECTED'):
            why.append(f"outcome {s['outcome']} ({s['stop_reason']})")
        if (s['clearance_ticks'] or 0) > 0:
            why.append(f"clearance violation ticks={s['clearance_ticks']}")
    elif s['expect'] == 'nominal':
        if s['outcome'] != 'COMPLETED':
            why.append(f"outcome {s['outcome']} ({s['stop_reason']})")
        if (s['clearance_ticks'] or 0) > 0:
            why.append(f"clearance violation ticks={s['clearance_ticks']}")
        if (s['emergency_ticks'] or 0) > 0:
            why.append(f"controller emergency ticks={s['emergency_ticks']}")
    else:
        if s['outcome'] not in OK_FAULT:
            why.append(f"outcome {s['outcome']} ({s['stop_reason']})")
    return ('PASS' if not why else 'FAIL'), why


def cmd_list():
    for sc in scenarios():
        print(f"{sc['suite']:8s} {sc['name']:36s} expect={sc['expect']}")


def cmd_run(args):
    RES.mkdir(parents=True, exist_ok=True)
    sel = [s for s in scenarios() if (args.suite in ('all', s['suite'])) and (not args.only or args.only in s['name'])]
    done = set()
    if args.resume:
        for f in RES.glob('*.jsonl'):
            for ln in f.read_text().splitlines():
                try:
                    done.add(json.loads(ln)['name'])
                except Exception:
                    pass
    sel = [s for s in sel if s['name'] not in done]
    print(f'{len(sel)} scenarios, jobs={args.jobs}', flush=True)
    t0 = time.time()
    with ProcessPoolExecutor(max_workers=args.jobs) as ex:
        futs = {ex.submit(run_one, s): s for s in sel}
        for fu in as_completed(futs):
            r = fu.result()
            with open(RES / f"{r['suite']}.jsonl", 'a') as fh:
                fh.write(json.dumps(r) + '\n')
            print(f"[{time.time()-t0:6.0f}s] {r['verdict']:4s} {r['name']:36s} outcome={r['outcome']} minsep={r['min_sep_m']} "
                  f"contact={r['contact_ticks']} clr={r['clearance_ticks']} wall={r['wall_s']}s {'; '.join(r['reasons'])}", flush=True)


def cmd_report():
    rows = []
    exp = {sc['name']: sc['expect'] for sc in scenarios()}
    for f in sorted(RES.glob('*.jsonl')):
        rows += [json.loads(l) for l in f.read_text().splitlines() if l.strip()]
    for r in rows:   # verdicts are recomputed from the stored metrics with the CURRENT expectations (stricter rules apply retroactively)
        r['expect'] = exp.get(r['name'], r['expect']); r['verdict'], r['reasons'] = verdict(r)
    L = ['# v4 validation campaign summary', '', f'{len(rows)} scenarios, {sum(r["verdict"]=="PASS" for r in rows)} PASS, '
         f'{sum(r["verdict"]=="FAIL" for r in rows)} FAIL (failures are preserved, rules are not relaxed).', '',
         '| suite | scenario | verdict | outcome | min sep m | contact | <0.36 m | emerg | est mean mm | track mean m | wave lag med s | reasons |',
         '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in sorted(rows, key=lambda r: (r['suite'], r['name'])):
        lag = r['wave_lag_s'][0] if r.get('wave_lag_s') else ''
        est = round(r['est_mean_m'] * 1000, 1) if r.get('est_mean_m') is not None else ''
        L.append(f"| {r['suite']} | {r['name']} | {r['verdict']} | {r['outcome']} | {r['min_sep_m']} | {r['contact_ticks']} | "
                 f"{r['clearance_ticks']} | {r['emergency_ticks']} | {est} | {r['track_mean_m']} | {lag} | {'; '.join(r['reasons'])} |")
    (RES / 'SUMMARY.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest='cmd', required=True)
    sp.add_parser('list'); sp.add_parser('report')
    r = sp.add_parser('run'); r.add_argument('suite', choices=['all', 'nominal', 'line', 'faults', 'stress', 'audit', 'layouts', 'assign1', 'assign2'])
    r.add_argument('--jobs', type=int, default=2); r.add_argument('--only', default=''); r.add_argument('--resume', action='store_true')
    a = ap.parse_args()
    {'list': lambda: cmd_list(), 'run': lambda: cmd_run(a), 'report': lambda: cmd_report()}[a.cmd]()
