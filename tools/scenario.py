#!/usr/bin/env python3
"""Scenario helper for the v4 simulation (no ROS needed).

  python3 tools/scenario.py list                 table of all scenarios
  python3 tools/scenario.py validate [name|all]  check fields, fault kinds, drone ids, launch args
  python3 tools/scenario.py cmd <name>           lines consumed by run_scenario.sh

Scenario files live in scenarios/*.json. See scenarios/README.md.
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SDIR = os.path.join(ROOT, 'scenarios')

# kind -> (required fields, optional fields). Must match what the plant / camera / perception nodes implement
# (nodes/v4_plant_node.py PLANT_FAULTS, nodes/v4_rgbd_camera_node.py CAMERA_FAULTS, nodes/v4_perception_node.py).
FAULT_KINDS = {
    'rc_blackout':      ({'drone', 't0', 't1'}, set()),                 # drone may be 'all'
    'motor_degrade':    ({'drone', 'motor', 'scale', 't0'}, set()),
    'wind':             ({'wind', 't0'}, {'gust_sd'}),
    'tilt_kick':        ({'drone', 'angle_rad', 't0'}, set()),
    'baro_jump':        ({'drone', 'offset', 't0'}, set()),
    'camera_blackout':  ({'t0', 't1'}, set()),
    'marker_occlusion': ({'drone', 't0', 't1'}, set()),
    'depth_bias':       ({'t0', 't1', 'bias_m'}, set()),
    'identity_swap':    ({'a', 'b', 't0'}, set()),
    'outlier_packet':   ({'drone', 'offset_m', 't0', 't1'}, set()),
    # owned by v4_executive_node -> planner.phase_fault_s: shifts one drone's WAVE phase by degrees/360 of a wave period
    'phase_offset':     ({'drone', 'degrees', 't0'}, {'t1'}),
}
# launch arguments a scenario may set (declared in launch/v4_mission.launch.py)
LAUNCH_ARGS = {'link_delay_s', 'link_jitter_s', 'link_loss_prob', 'mass_scale', 'hover_rc_bias', 'motor_tau_scale',
               'wind_x', 'wind_y', 'gust_sd_mps', 'hide_camera', 'camera_hz', 'camera_latency_s', 'camera_height_m',
               'hfov_deg', 'real_time_factor', 'baro_report_sigma_m', 'heading_zero', 'max_seconds', 'render_workers'}
REQUIRED_KEYS = ('name', 'category', 'description', 'expected', 'how_to_run', 'drones', 'task', 'wave_seconds', 'seed',
                 'faults', 'launch_args')


def load(name):
    path = os.path.join(SDIR, name + '.json')
    if not os.path.isfile(path):
        raise SystemExit(f'unknown scenario "{name}". Run: ./run_scenario.sh list')
    with open(path) as fh:
        return json.load(fh)


def names():
    return sorted(f[:-5] for f in os.listdir(SDIR) if f.endswith('.json'))


def problems(sc, fname):
    out = []
    for k in REQUIRED_KEYS:
        if k not in sc:
            out.append(f'missing key "{k}"')
    if out:
        return out
    if sc['name'] != fname:
        out.append(f'"name" ({sc["name"]}) must equal the file name ({fname})')
    n = int(sc['drones'])
    if not 4 <= n <= 10:
        out.append('drones must be 4..10')
    tasks = [t.strip() for t in str(sc['task']).split(',')]
    if str(sc['task']) != 'both' and any(t not in ('circle', 'line') for t in tasks):
        out.append('task must be circle | line | both | comma list')
    ids = {f'D{i + 1}' for i in range(n)}
    for i, f in enumerate(sc['faults']):
        k = f.get('kind')
        if k not in FAULT_KINDS:
            out.append(f'fault[{i}]: unknown kind "{k}" (it would be SILENTLY ignored by the nodes)')
            continue
        req, opt = FAULT_KINDS[k]
        miss = req - set(f)
        extra = set(f) - req - opt - {'kind'}
        if miss:
            out.append(f'fault[{i}] {k}: missing {sorted(miss)}')
        if extra:
            out.append(f'fault[{i}] {k}: unexpected fields {sorted(extra)}')
        for key in ('drone', 'a', 'b'):
            if key in f and f[key] != 'all' and f[key] not in ids:
                out.append(f'fault[{i}] {k}: {key}={f[key]} is not one of {sorted(ids)}')
        if 't0' in f and 't1' in f and not f['t0'] < f['t1']:
            out.append(f'fault[{i}] {k}: t0 must be < t1')
        if k == 'motor_degrade' and f.get('motor') not in (0, 1, 2, 3):
            out.append(f'fault[{i}] motor_degrade: motor must be 0..3')
    for a in sc['launch_args']:
        if a not in LAUNCH_ARGS:
            out.append(f'launch_args: "{a}" is not an allowed launch argument')
    return out


def cmd_validate(target):
    sel = names() if target in (None, 'all') else [target]
    bad = 0
    for n in sel:
        p = problems(load(n), n)
        for line in p:
            print(f'{n}: {line}', file=sys.stderr)
        bad += bool(p)
    if bad:
        raise SystemExit(f'{bad} scenario(s) invalid')
    if target in (None, 'all'):
        print(f'{len(sel)} scenarios valid')


def fmt(v):
    return str(v).lower() if isinstance(v, bool) else str(v)


def cmd_cmd(name):
    sc = load(name)
    print(sc['drones'])
    print(sc['task'])
    print(sc['wave_seconds'])
    print(sc['seed'])
    print(json.dumps(sc['faults'], separators=(',', ':')) if sc['faults'] else '')
    for k, v in sc['launch_args'].items():
        print(f'{k}:={fmt(v)}')


def cmd_list():
    cats = {}
    for n in names():
        sc = load(n)
        cats.setdefault(sc['category'], []).append(sc)
    for c in sorted(cats):
        print(f'\n[{c}]')
        for sc in cats[c]:
            print(f'  {sc["name"]:<34} {sc["description"]}')
    print('\nRun one:  ./run_scenario.sh <name>      (GUI=false for headless, --dry-run to only print the command)')


if __name__ == '__main__':
    a = sys.argv[1:]
    if not a or a[0] == 'list':
        cmd_list()
    elif a[0] == 'validate':
        cmd_validate(a[1] if len(a) > 1 else None)
    elif a[0] == 'cmd' and len(a) == 2:
        cmd_cmd(a[1])
    else:
        raise SystemExit(__doc__)
