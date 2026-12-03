"""dashboard_node: hardware read-only lock, wave validation, params override YAML, SSE payload, process-group kill.

No ROS graph is needed: the node's logic (DashboardApp / DashboardState / SimProcessManager) is plain Python.
"""
import http.client
import json
import math
import os
import sys
import time

import pytest
import yaml

from swarm_v4.nodes import dashboard_node as dn
from swarm_v4.params import load_params


# ------------------------------------------------------------------------------------------------ helpers
@pytest.fixture
def served():
    apps = []

    def make(mode, **kw):
        app = dn.DashboardApp(mode=mode, **kw)
        host, port = app.serve('127.0.0.1', 0)
        apps.append(app)
        return app, port
    yield make
    for a in apps:
        a.shutdown()


def request(port, method, path, body=None, ctype='application/json'):
    c = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
    headers = {'Content-Type': ctype} if body is not None else {}
    c.request(method, path, body=None if body is None else json.dumps(body), headers=headers)
    r = c.getresponse()
    data = r.read()
    c.close()
    return r.status, data


# ------------------------------------------------------------------------------------------------ hardware lock
def test_hardware_mode_rejects_sim_control_with_403(served, monkeypatch):
    app, port = served('hardware')
    started = []
    monkeypatch.setattr(dn.SimProcessManager, 'start', lambda *a, **k: started.append(a))
    for path in ('/api/sim/start', '/api/sim/stop'):
        code, data = request(port, 'POST', path, {'drones': 4})
        assert code == 403, path
        assert 'read-only' in json.loads(data)['error']
    assert request(port, 'GET', '/api/sim/log')[0] == 403
    assert app.sim is None and not started
    cfg = json.loads(request(port, 'GET', '/api/config')[1])
    assert cfg['mode'] == 'hardware' and cfg['sim_controls'] is False and 'sim_defaults' not in cfg
    assert json.loads(request(port, 'GET', '/api/scenarios')[1]) == []


def test_static_files_whitelisted(served):
    app, port = served('hardware')
    code, data = request(port, 'GET', '/')
    assert code == 200 and b'PLUTO' in data
    assert request(port, 'GET', '/vendor/three.min.js')[0] == 200
    assert request(port, 'GET', '/vendor/OrbitControls.js')[0] == 200
    assert request(port, 'GET', '/vendor/ColladaLoader.js')[0] == 200
    assert request(port, 'GET', '/models/rotor_0.dae')[0] == 200
    for bad in ('/vendor/../index.html', '/models/../model.sdf', '/models/%2e%2e/model.sdf', '/vendor/x.js'):
        assert request(port, 'GET', bad)[0] == 404, bad


def test_mode_must_be_known():
    with pytest.raises(ValueError):
        dn.DashboardApp(mode='live')


# ------------------------------------------------------------------------------------------------ wave physics
def test_wave_speed_limit_and_geofence():
    assert dn.wave_peak_speed(0.15, 6.0) == pytest.approx(2 * math.pi * 0.15 / 6.0)
    assert dn.check_wave(0.15, 6.0, 0.90) == pytest.approx(0.1571, abs=1e-4)
    with pytest.raises(dn.SimRequestError, match='0.50'):
        dn.check_wave(0.40, 4.0, 0.90)                      # 0.628 m/s
    assert dn.check_wave(0.477, 6.0, 1.30) <= 0.5           # exactly at the speed limit (0.4995)
    with pytest.raises(dn.SimRequestError, match='geofence'):
        dn.check_wave(0.49, 7.0, 0.90)                      # 0.41..1.39: below 0.42 (speed 0.44 is fine)
    with pytest.raises(dn.SimRequestError, match='geofence'):
        dn.check_wave(0.30, 6.0, 2.0)                       # 1.70..2.30 above 2.18
    with pytest.raises(dn.SimRequestError, match='acceleration'):
        dn.check_wave(0.20, 3.0, 0.90, accel_limit=0.44)    # 0.877 m/s^2


def test_parse_sim_request_validation():
    base = load_params('')
    cfg = dn.parse_sim_request({'drones': 4, 'task': 'circle', 'amplitude_m': 0.15, 'period_s': 6}, base, None)
    assert cfg['drones'] == 4 and cfg['tasks'] == ['circle'] and cfg['faults'] == []
    assert cfg['wave_peak_speed_mps'] == pytest.approx(0.1571, abs=1e-3)
    bad = [{'drones': 0}, {'drones': 11}, {'drones': 2.5}, {'task': 'square'}, {'camera_mode': 'ir'},
           {'amplitude_m': 0.4, 'period_s': 4}, {'task': 'circle', 'wavelengths_across_formation': 1.5},
           {'wind_x': 9}, {'drones': 'x'}, {'preset': '../etc/passwd'}]
    for b in bad:
        with pytest.raises(dn.SimRequestError):
            dn.parse_sim_request(b, base, None)
    # fractional wavelengths are fine on the line
    assert dn.parse_sim_request({'task': 'line', 'wavelengths_across_formation': 1.5}, base, None)['task'] == 'line'


def test_preset_faults_must_reference_existing_drones():
    base = load_params('')
    sdir = dn.find_scenarios_dir()
    assert sdir is not None
    names = [s['name'] for s in dn.list_scenarios(sdir)]
    assert names[0] == dn.NOMINAL and 'link_rc_blackout_long_one' in names
    with pytest.raises(dn.SimRequestError, match='D2'):
        dn.parse_sim_request({'drones': 1, 'preset': 'link_rc_blackout_long_one'}, base, sdir)
    cfg = dn.parse_sim_request({'drones': 4, 'preset': 'link_high_latency'}, base, sdir)
    assert cfg['launch_args'] == {'link_delay_s': 0.12, 'link_jitter_s': 0.04}


# ------------------------------------------------------------------------------------------------ YAML override
def test_params_override_yaml_roundtrip(tmp_path):
    base = load_params('')
    with pytest.raises(dn.SimRequestError, match='circle or line'):   # 'both' was removed from the sandbox
        dn.parse_sim_request({'task': 'both'}, base, None)
    cfg = dn.parse_sim_request({'drones': 5, 'task': 'circle', 'amplitude_m': 0.12, 'period_s': 7.5,
                                'wavelengths_across_formation': 2, 'rotation_period_s': 24}, base, None)
    assert cfg['tasks'] == ['circle']
    p = dn.build_params_override(base, cfg)
    path = dn.write_params_yaml(p, str(tmp_path))
    loaded = load_params(path)                       # the same loader + schema validation the nodes use
    assert loaded['wave']['amplitude_m'] == 0.12 and loaded['wave']['period_s'] == 7.5
    assert loaded['wave']['wavelengths_across_formation'] == 2
    assert loaded['rotation']['period_s'] == 24.0 and loaded['rotation']['angular_velocity_radps'] is None
    for sec in ('flight', 'pid', 'landing', 'failsafe'):  # everything else copied unchanged
        assert loaded[sec] == base[sec]
    assert '_path' not in yaml.safe_load(open(path))
    cmd = dn.build_launch_cmd(cfg, path)
    assert cmd[:6] == ['ros2', 'launch', 'swarm_v4', 'v4_mission.launch.py', 'gui:=false', 'log:=false']
    assert f'params_file:={path}' in cmd and 'drones:=5' in cmd and 'task:=circle' in cmd
    assert not any(a.startswith('faults_json') for a in cmd)


def test_sim_start_writes_params_and_launches(served, monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_DOMAIN_ID', '77')
    monkeypatch.setattr(dn, 'hardware_stack_running', lambda: [])
    app, port = served('sim')
    seen = {}

    def fake_start(cmd, cfg=None, env=None):
        seen['cmd'] = cmd
        return 4242
    monkeypatch.setattr(app.sim, 'start', fake_start)
    app.state.on_odom('D1', (0, 0, 1), (0, 0, 0), 0.01)
    code, data = request(port, 'POST', '/api/sim/start',
                         {'drones': 4, 'preset': 'link_rc_blackout_long_one', 'amplitude_m': 0.15, 'period_s': 6})
    assert code == 200, data
    out = json.loads(data)
    assert out['pid'] == 4242 and os.path.isfile(out['params_file'])
    faults = [a for a in seen['cmd'] if a.startswith('faults_json:=')]
    assert len(faults) == 1 and json.loads(faults[0][len('faults_json:='):])[0]['kind'] == 'rc_blackout'
    assert app.state.snapshot()['drones'] == []      # cached state cleared on (re)start
    code, data = request(port, 'POST', '/api/sim/start', {'amplitude_m': 0.4, 'period_s': 4})
    assert code == 400 and '0.50' in json.loads(data)['error']
    assert request(port, 'POST', '/api/sim/start', {'drones': 2}, ctype='text/plain')[0] == 415


def test_sim_refuses_flight_domain_and_running_hardware(served, monkeypatch):
    app, port = served('sim')
    monkeypatch.setattr(app.sim, 'start', lambda *a, **k: pytest.fail('must not launch'))
    monkeypatch.setenv('ROS_DOMAIN_ID', dn.FLIGHT_DOMAIN_ID)
    assert request(port, 'POST', '/api/sim/start', {})[0] == 409
    monkeypatch.setenv('ROS_DOMAIN_ID', '77')
    monkeypatch.setattr(dn, 'hardware_stack_running', lambda: ['123 pluto_bridge_node'])
    assert request(port, 'POST', '/api/sim/start', {})[0] == 409


# ------------------------------------------------------------------------------------------------ SSE payload
def test_snapshot_payload_structure_and_metrics():
    t = [100.0]
    st = dn.DashboardState(clock=lambda: t[0])
    st.on_odom('D1', (0.0, 0.0, 1.0), (0.1, 0, 0), 0.012)
    st.on_odom('D2', (0.6, 0.8, 1.0), (0, 0, 0), 0.02)
    st.on_odom('D3', (5.0, 5.0, 1.0), (0, 0, 0), 0.02, now=98.0)          # 2 s old -> not shown
    st.on_heading('D1', 0.5)
    st.on_desired({'D1': (0.0, 0.0, 1.10), 'D2': (0.6, 0.8, 1.0)})
    st.on_raw('tel/D1', json.dumps({'armed': True, 'link_ok': True, 'roll': 0.01, 'pitch': -0.02, 'yaw': 9.0,
                                    'link_rtt_s': 0.021, 'battery_v_per_cell': 3.91, 'battery_v_per_cell_smoothed': 3.9}))
    st.on_raw('health/D1', json.dumps({'drone_id': 'D1', 'status': 'TRACKING', 'flight_ready': True,
                                       'max_pos_sigma_m': 0.015, 'age_s': {'xy': 0.084, 'baro': None}}))
    st.on_raw('supervisor', json.dumps({'swarm_mode': 'HOLD', 'authority': {'D1': 'CLOSED_LOOP', 'D2': 'NO_LINK'},
                                        'drone_mode': {'D1': 'NOMINAL', 'D2': 'HOLD'},
                                        'keepout': {'D2': [0.6, 0.8, 0.55]}, 'faults': [[1.0, 'D2', 'X', 'HOLD', '']]}))
    st.on_raw('mission', json.dumps({'phase': 'WAVE', 't_rel': 31.2, 'mission_t0': 50.0, 'events': [[1, 'A', '']]}))
    st.on_raw('control', 'not json')
    s = st.snapshot()
    json.dumps(s)                                                          # serialisable
    assert [d['id'] for d in s['drones']] == ['D1', 'D2'] and s['n_active'] == 2
    d1 = s['drones'][0]
    assert d1['yaw'] == 0.5 and d1['armed'] is True and d1['authority'] == 'CLOSED_LOOP'
    assert d1['sigma_cm'] == pytest.approx(1.5) and d1['rtt_ms'] == pytest.approx(21.0) and d1['batt_v'] == 3.9
    assert d1['vis_age_ms'] == 84.0 and s['drones'][1]['vis_age_ms'] is None
    assert d1['err_cm'] == pytest.approx(10.0) and s['drones'][1]['err_cm'] == 0.0
    assert s['min_separation_m'] == pytest.approx(1.0) and s['min_pair'] == ['D1', 'D2']
    assert s['rmse_cm'] == pytest.approx(math.sqrt(100 / 2), abs=0.01)
    assert s['supervisor']['keepout'] == [{'id': 'D2', 'x': 0.6, 'y': 0.8, 'r': 0.55}]
    assert s['mission']['phase'] == 'WAVE' and s['control'] is None
    t[0] = 100.7                                                           # targets go stale before estimates
    s = st.snapshot()
    assert s['n_active'] == 2 and s['rmse_cm'] is None and s['drones'][0]['target'] is None
    t[0] = 101.6
    assert st.snapshot()['drones'] == []


def test_sse_stream_sends_snapshots(served):
    app, port = served('hardware')
    app.state.on_odom('D4', (0.1, 0.2, 0.9), (0, 0, 0), 0.01)
    c = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
    c.request('GET', '/stream')
    r = c.getresponse()
    assert r.status == 200 and r.getheader('Content-Type') == 'text/event-stream'
    events = []
    while len(events) < 3:
        line = r.fp.readline().decode()
        if line.startswith('data: '):
            events.append((time.monotonic(), json.loads(line[6:])))
    c.close()
    snap = events[0][1]
    for k in ('drones', 'n_active', 'min_separation_m', 'rmse_cm', 'mission', 'supervisor', 'mode', 'sim'):
        assert k in snap
    assert snap['mode'] == 'hardware' and snap['sim'] is None and snap['drones'][0]['id'] == 'D4'
    assert 0.12 < events[-1][0] - events[0][0] < 0.6                     # ~10 Hz


# ------------------------------------------------------------------------------------------------ process group
CHILD = ('import subprocess, sys, time\n'
         'p = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)"])\n'
         'print(p.pid, flush=True)\n'
         'time.sleep(120)\n')
STUBBORN = ('import signal, subprocess, sys, time\n'
            'signal.signal(signal.SIGTERM, signal.SIG_IGN)\n'
            'p = subprocess.Popen([sys.executable, "-c", "import signal, time; '
            'signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(120)"])\n'
            'print(p.pid, flush=True)\n'
            'time.sleep(120)\n')


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    try:   # a zombie is dead for our purpose
        with open(f'/proc/{pid}/stat') as fh:
            return fh.read().split(')')[-1].split()[0] != 'Z'
    except OSError:
        return False


@pytest.mark.skipif(not hasattr(os, 'killpg'), reason='POSIX process groups')
@pytest.mark.parametrize('script,grace', [(CHILD, 3.0), (STUBBORN, 0.5)])
def test_process_group_killed_without_survivors(script, grace):
    m = dn.SimProcessManager(grace_s=grace)
    try:
        pid = m.start([sys.executable, '-c', script])
        assert os.getpgid(pid) == pid != os.getpgrp()                     # own session / process group
        for _ in range(100):
            if m.log:
                break
            time.sleep(0.05)
        child = int(m.log[0])
        assert _alive(pid) and _alive(child) and m.status()['running']
        assert m.stop() is True
        time.sleep(0.2)
        assert not _alive(pid) and not _alive(child)
        with pytest.raises(ProcessLookupError):
            os.killpg(pid, 0)
        assert m.status()['running'] is False and m.stop() is False
    finally:
        m.close()
    assert not os.path.exists(m.tmpdir)


# ------------------------------------------------------------------------------------------------ hardware control
def test_hardware_control_off_by_default(served):
    app, port = served('hardware')
    assert app.hw is None
    for path in ('/api/hw/launch', '/api/hw/land', '/api/hw/kill', '/api/hw/stop', '/api/hw/battery'):
        code, data = request(port, 'POST', path, {'drones': 1, 'confirm': True})
        assert code == 403 and 'control:=true' in json.loads(data)['error'], path
    assert request(port, 'GET', '/api/hw/status')[0] == 403
    cfg = json.loads(request(port, 'GET', '/api/config')[1])
    assert cfg['hw_controls'] is False and cfg['camera_feed'] is True and 'hw_configs' not in cfg
    assert json.loads(request(port, 'GET', '/api/snapshot')[1])['hw'] is None
    sim, sport = served('sim')
    assert sim.hw is None and json.loads(request(sport, 'GET', '/api/config')[1])['camera_feed'] is False
    assert dn.DashboardApp(mode='sim', control=True).hw is None          # control is hardware-only


def test_hardware_configs_listed():
    cfgs = dn.list_hardware_configs(dn.find_dir('config'))
    assert cfgs[0]['name'] == 'hardware.yaml' and cfgs[0]['n'] == 4
    assert [d['id'] for d in cfgs[0]['drones']] == ['D1', 'D2', 'D3', 'D4']
    assert all(not c['name'].count('.bak') for c in cfgs)
    assert [d['marker'] for d in cfgs[0]['drones']] == [2, 1, 3, 4]
    solo = next(c for c in cfgs if c['name'] == 'hardware_m0_alone.yaml')   # every file lists all 4, order differs
    assert solo['drones'][0]['marker'] == 4


FAKE_CFGS = [{'name': 'hardware.yaml', 'path': '/cfg/hardware.yaml', 'n': 4,
              'drones': [{'id': f'D{i}', 'marker': m} for i, m in zip(range(1, 5), (2, 1, 3, 0))]},
             {'name': 'hardware_m0_alone.yaml', 'path': '/cfg/hardware_m0_alone.yaml', 'n': 1,
              'drones': [{'id': 'D1', 'marker': 0}]}]


def test_parse_hw_launch_and_command():
    ok = {'drones': 2, 'task': 'line', 'config': 'hardware.yaml', 'confirm': True}
    cfg = dn.parse_hw_launch(ok, FAKE_CFGS)
    assert cfg['ids'] == ['D1', 'D2'] and cfg['markers'] == [2, 1] and cfg['dry_run'] is False
    assert cfg['wave_seconds'] == 15.0 and cfg['max_seconds'] == 110.0 and cfg['camera_mode'] == 'rgbd'
    cmd = dn.build_hw_launch_cmd(cfg, '/cfg/drone_params_d1_1m.yaml')
    assert cmd == ['ros2', 'launch', 'swarm_v4', 'hardware_mission.launch.py', 'drones:=D1,D2', 'vision:=d455',
                   'd455_port:=0', 'dry_run:=false', 'task:=line', 'wave_seconds:=15', 'max_seconds:=110',
                   'hardware_config:=/cfg/hardware.yaml', 'params_file:=/cfg/drone_params_d1_1m.yaml']
    assert 'dry_run:=true' in dn.build_hw_launch_cmd(dn.parse_hw_launch({**ok, 'dry_run': True}, FAKE_CFGS), '')
    bad = [{**ok, 'confirm': False}, {k: v for k, v in ok.items() if k != 'confirm'}, {**ok, 'drones': 0},
           {**ok, 'drones': 5}, {**ok, 'drones': 1.5}, {**ok, 'task': 'both'},
           {**ok, 'config': 'nope.yaml'}, {**ok, 'config': 'hardware_m0_alone.yaml'}, {**ok, 'dry_run': 'yes'},
           {**ok, 'camera_mode': 'ir'}, {**ok, 'wave_seconds': 1}, {**ok, 'max_seconds': 1000}, []]
    for b in bad:
        with pytest.raises(dn.HwRequestError):
            dn.parse_hw_launch(b, FAKE_CFGS)
    hv = dn.parse_hw_launch({**ok, 'task': 'hover'}, FAKE_CFGS)       # hover allowed since tag dashparams
    assert hv['task'] == 'hover' and hv['params_path'] is None        # no params list -> caller's default file
    pfs = [{'name': n, 'path': '/cfg/' + n} for n in set(dn.HW_TASK_PARAMS.values())]
    assert dn.parse_hw_launch({**ok, 'task': 'hover'}, FAKE_CFGS, pfs)['params_path'] == '/cfg/drone_params_d1_1m.yaml'
    assert dn.parse_hw_launch(ok, FAKE_CFGS, pfs)['params'] == 'drone_params_linex_1m.yaml'
    assert dn.parse_hw_launch({**ok, 'params': 'drone_params_circle_1m.yaml'}, FAKE_CFGS, pfs)['params'] == \
        'drone_params_circle_1m.yaml'
    with pytest.raises(dn.HwRequestError):
        dn.parse_hw_launch({**ok, 'params': 'x.yaml'}, FAKE_CFGS, pfs)


@pytest.fixture
def hw_app(served, monkeypatch, tmp_path):
    monkeypatch.setattr(dn, 'hardware_stack_running', lambda: [])
    monkeypatch.setattr(dn, 'tracker_running', lambda: ['99 tracker_node'])
    monkeypatch.setenv('ROS_DOMAIN_ID', dn.FLIGHT_DOMAIN_ID)
    app, port = served('hardware', control=True, hw_log_dir=str(tmp_path), camera_jpeg=str(tmp_path / 'cam.jpg'))
    calls = []
    app.hw.publish_land = lambda: calls.append('land')
    app.hw.publish_kill = lambda: calls.append('kill')
    app.hw.disarm_script = None
    monkeypatch.setattr(app.hw.mission, 'start', lambda cmd, cfg=None, env=None, cwd=None: calls.append(cmd) or 4242)
    return app, port, calls


def test_hw_battery_check(hw_app, monkeypatch):
    """CHECK BATTERY (tag dashbatt): every drone of the chosen config, verdicts as ./battery.sh, refused in a mission."""
    app, port, _ = hw_app
    seen = []
    ips = sorted({str(d['ip']) for d in (__import__('yaml').safe_load(
        (dn.find_dir('config') / 'hardware.yaml').read_text())['drones']).values()})
    volts = dict(zip(ips, (4.12, 3.70, 3.55, None)))                 # threads: keyed by ip, not call order

    def fake_read(ip):
        seen.append(ip)
        v = volts[ip]
        return (v, False, 'ok') if v is not None else (None, None, 'not reachable (timeout)')
    real = dn.read_batteries
    monkeypatch.setattr(dn, 'read_batteries', lambda path: real(path, read_drone=fake_read))
    code, data = request(port, 'POST', '/api/hw/battery', {'config': 'hardware.yaml'})
    assert code == 200, data
    j = json.loads(data)
    assert [d['id'] for d in j['drones']] == ['D1', 'D2', 'D3', 'D4'] and [d['marker'] for d in j['drones']] == [2, 1, 3, 4]
    assert sorted(d['verdict'] for d in j['drones']) == sorted(['OK', 'LOW', 'CHARGE', 'NO REPLY'])
    assert all(d['ip'] for d in j['drones']) and len(seen) == 4
    assert request(port, 'POST', '/api/hw/battery', {'config': 'nope.yaml'})[0] == 400
    monkeypatch.setattr(dn, 'hardware_stack_running', lambda: ['123 pluto_bridge_node'])
    assert request(port, 'POST', '/api/hw/battery', {'config': 'hardware.yaml'})[0] == 409
    assert dn.battery_verdict(3.75) == 'OK' and dn.battery_verdict(3.6) == 'LOW' and dn.battery_verdict(3.59) == 'CHARGE'
    assert callable(dn._battery_tool().read_drone)                    # the real ./battery.sh module loads


def test_hw_launch_land_kill_stop(hw_app, monkeypatch):
    app, port, calls = hw_app
    cfg = json.loads(request(port, 'GET', '/api/config')[1])
    assert cfg['hw_controls'] is True and cfg['hw_configs'][0]['name'] == 'hardware.yaml'
    body = {'drones': 3, 'task': 'circle', 'config': 'hardware.yaml', 'confirm': True}
    code, data = request(port, 'POST', '/api/hw/launch', body)
    assert code == 200, data
    cmd = calls.pop()
    assert 'drones:=D1,D2,D3' in cmd and 'task:=circle' in cmd and 'dry_run:=false' in cmd
    assert any(a.startswith('params_file:=') and a.endswith('drone_params_circle_1m.yaml') for a in cmd)  # auto
    # params per launch (tag dashparams): auto follows the task, an explicit pick wins, unknown file -> 400
    assert cfg['hw_tasks'] == ['circle', 'line', 'hover']
    assert {p['name'] for p in cfg['hw_params_files']} >= set(dn.HW_TASK_PARAMS.values())
    for task, name in dn.HW_TASK_PARAMS.items():
        assert request(port, 'POST', '/api/hw/launch', {**body, 'task': task})[0] == 200
        cmd = calls.pop()
        assert f'task:={task}' in cmd and cmd[-1].startswith('params_file:=') and cmd[-1].endswith('/' + name)
    assert request(port, 'POST', '/api/hw/launch', {**body, 'params': 'drone_params_d1_1m.yaml'})[0] == 200
    assert calls.pop()[-1].endswith('/drone_params_d1_1m.yaml')
    for bad_p in ('nope.yaml', 'drone_params.yaml', '../hardware.yaml'):
        assert request(port, 'POST', '/api/hw/launch', {**body, 'params': bad_p})[0] == 400
    assert request(port, 'POST', '/api/hw/launch', {**body, 'confirm': False})[0] == 400
    assert request(port, 'POST', '/api/hw/launch', body, ctype='text/plain')[0] == 415
    # preflight refusals: tracker, flight domain (dry run allowed elsewhere), mission already running
    monkeypatch.setattr(dn, 'tracker_running', lambda: [])
    code, data = request(port, 'POST', '/api/hw/launch', body)
    assert code == 409 and 'tracker' in json.loads(data)['error']
    monkeypatch.setattr(dn, 'tracker_running', lambda: ['99 tracker_node'])
    monkeypatch.setenv('ROS_DOMAIN_ID', '77')
    assert request(port, 'POST', '/api/hw/launch', body)[0] == 409
    assert request(port, 'POST', '/api/hw/launch', {**body, 'dry_run': True})[0] == 200
    monkeypatch.setattr(dn, 'hardware_stack_running', lambda: ['123 pluto_bridge_node'])
    assert request(port, 'POST', '/api/hw/launch', {**body, 'dry_run': True})[0] == 409
    assert request(port, 'POST', '/api/hw/land', {})[0] == 200 and request(port, 'POST', '/api/hw/kill', {})[0] == 200
    assert calls[-2:] == ['land', 'kill']
    # stop: refused while a drone reports armed
    monkeypatch.setattr(app.hw.mission, 'running', lambda: True)
    monkeypatch.setattr(app.hw.mission, 'stop', lambda *a, **k: calls.append('stop') or True)
    app.state.on_odom('D1', (0, 0, 0.7), (0, 0, 0), 0.01)
    app.state.on_raw('tel/D1', json.dumps({'armed': True}))
    code, data = request(port, 'POST', '/api/hw/stop', {})
    assert code == 409 and json.loads(data)['armed'] == ['D1'] and 'stop' not in calls
    app.state.on_raw('tel/D1', json.dumps({'armed': False}))
    assert request(port, 'POST', '/api/hw/stop', {})[0] == 200 and calls[-1] == 'stop'
    snap = json.loads(request(port, 'GET', '/api/snapshot')[1])
    assert snap['hw']['tracker_running'] is True and snap['hw']['last_action']['action'] == 'stop'


def test_kill_verdict_from_disarm_log(tmp_path):
    hc = dn.HardwareControl(None, log_dir=str(tmp_path))
    assert hc.kill_status() is None
    log = tmp_path / 'k.log'
    hc.kill_log = str(log)
    log.write_text('*** EMERGENCY DISARM ***  D1=1.2.3.4\n')
    assert hc.kill_status()['verdict'] == 'sending'
    log.write_text('*** EMERGENCY DISARM ***\n  D1 1.2.3.4: DISARMED (confirmed)  after 2.1s\nALL DISARMED\n')
    k = hc.kill_status()
    assert k['verdict'] == 'confirmed' and k['drones'] == ['D1 1.2.3.4: DISARMED (confirmed)  after 2.1s']
    log.write_text('  D1 1.2.3.4: NO REPLY - check it!\n!!! NOT ALL CONFIRMED: check the drones above\n')
    assert hc.kill_status()['verdict'] == 'unconfirmed'


def test_hw_cross_origin_refused(hw_app):
    app, port, calls = hw_app
    c = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
    c.request('POST', '/api/hw/kill', body='{}', headers={'Content-Type': 'application/json',
                                                           'Origin': 'http://evil.example'})
    r = c.getresponse()
    r.read()
    c.close()
    assert r.status == 403 and calls == []


def test_camera_jpeg_fresh_and_stale(hw_app, tmp_path):
    app, port, _ = hw_app
    code, data = request(port, 'GET', '/camera.jpg')
    assert code == 404 and 'no tracker preview' in json.loads(data)['error']
    jpg = b'\xff\xd8fakejpeg\xff\xd9'
    (tmp_path / 'cam.jpg').write_bytes(jpg)
    assert request(port, 'GET', '/camera.jpg') == (200, jpg)
    old = time.time() - 60
    os.utime(tmp_path / 'cam.jpg', (old, old))
    code, data = request(port, 'GET', '/camera.jpg')
    assert code == 404 and 'old' in json.loads(data)['error']


@pytest.mark.skipif(not hasattr(os, 'killpg'), reason='POSIX process groups')
def test_hw_mission_process_own_session_and_sigint_stop(tmp_path):
    m = dn.HwMissionProcess(str(tmp_path))
    pid = m.start([sys.executable, '-c', CHILD])
    assert os.getpgid(pid) == pid != os.getpgrp()
    for _ in range(100):
        lines = dn._tail(m.log_path)
        if lines and lines[-1].strip().isdigit():
            break
        time.sleep(0.05)
    assert lines[0].startswith('$ ')                # command header, then the child's output
    child = int(lines[-1])
    assert m.status()['running'] and _alive(child)
    t0 = time.monotonic()
    assert m.stop(grace_s=3.0) is True
    assert time.monotonic() - t0 < 3.0          # SIGINT was enough (KeyboardInterrupt)
    time.sleep(0.2)
    assert not _alive(pid) and not _alive(child) and m.status()['running'] is False


def test_node_entry_point_registered():
    here = os.path.dirname(os.path.abspath(__file__))
    setup = open(os.path.join(here, '..', '..', 'src', 'swarm_v4', 'setup.py')).read()
    assert "'dashboard_node = swarm_v4.nodes.dashboard_node:main'" in setup
    assert "dashboard/vendor/*" in setup


def test_sim_circle_radius_validation_and_hw_isolation(served, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '77')
    monkeypatch.setattr(dn, 'hardware_stack_running', lambda: [])
    base = load_params('')
    cam = {'x': 0.0, 'y': 0.0, 'height_m': 5.01, 'hfov_deg': 100.0, 'aspect': 4 / 3}

    # parse_sim_request validation & YAML/cmd propagation
    cfg_auto = dn.parse_sim_request({'drones': 4, 'task': 'circle', 'circle_radius_m': ''}, base, None)
    assert cfg_auto['circle_radius_m'] is None
    assert not any(a.startswith('circle_radius:=') for a in dn.build_launch_cmd(cfg_auto, '/tmp/p.yaml'))

    cfg_ok = dn.parse_sim_request({'drones': 4, 'task': 'circle', 'circle_radius_m': 0.95}, base, None)
    assert cfg_ok['circle_radius_m'] == pytest.approx(0.95)
    params_ok = dn.build_params_override(base, cfg_ok, camera=cam)
    assert params_ok['formation']['circle_radius_m'] == pytest.approx(0.95)
    assert 'circle_radius:=0.95' in dn.build_launch_cmd(cfg_ok, '/tmp/p.yaml')

    with pytest.raises(dn.SimRequestError, match='circle'):
        dn.parse_sim_request({'task': 'line', 'circle_radius_m': 0.95}, base, None)

    for bad_r in (0.0, -0.5, 25.0, True, 'bad'):
        with pytest.raises(dn.SimRequestError):
            dn.parse_sim_request({'task': 'circle', 'circle_radius_m': bad_r}, base, None)

    # Feasibility checks through /api/sim/start
    app, port = served('sim')
    seen = {}
    monkeypatch.setattr(app.sim, 'start', lambda cmd, cfg=None, env=None: seen.update(cmd=cmd) or 5151)

    sim_cfg = json.loads(request(port, 'GET', '/api/config')[1])
    assert sim_cfg['sim_defaults']['circle_radius_m'] is None
    assert 'default_bounds' in sim_cfg['sim_circle_limits']

    code, data = request(port, 'POST', '/api/sim/start',
                         {'drones': 4, 'task': 'circle', 'circle_radius_m': 0.95})
    assert code == 200, data
    assert 'circle_radius:=0.95' in seen['cmd']

    # Too small for N=4 chord
    code, data = request(port, 'POST', '/api/sim/start',
                         {'drones': 4, 'task': 'circle', 'circle_radius_m': 0.25})
    assert code == 400 and 'too small' in json.loads(data)['error']

    # Outside arena
    code, data = request(port, 'POST', '/api/sim/start',
                         {'drones': 4, 'task': 'circle', 'circle_radius_m': 2.70})
    assert code == 400 and 'arena' in json.loads(data)['error']

    # Exceeds rotation+wave kinematics (faster rotation makes 1.2 m impossible unless radius is smaller)
    code, data = request(port, 'POST', '/api/sim/start',
                         {'drones': 4, 'task': 'circle', 'rotation_period_s': 8.0, 'circle_radius_m': 1.20})
    assert code == 400 and 'speed/accel' in json.loads(data)['error']

    # Hardware mode must NOT expose sim circle radius controls or launch args
    hw_app, hw_port = served('hardware', control=True)
    hw_cfg = json.loads(request(hw_port, 'GET', '/api/config')[1])
    assert 'sim_circle_limits' not in hw_cfg and 'sim_defaults' not in hw_cfg
    hw_launch = (dn.package_root() / 'launch' / 'hardware_mission.launch.py').read_text()
    assert 'circle_radius' not in hw_launch
    hw_ok = dn.parse_hw_launch({'drones': 2, 'task': 'circle', 'config': hw_cfg['hw_configs'][0]['name'],
                                'confirm': True, 'circle_radius_m': 1.2}, hw_app.hw.configs())
    assert 'circle_radius_m' not in hw_ok
    assert not any('circle_radius' in a for a in dn.build_hw_launch_cmd(hw_ok, ''))
    html = (dn.package_root() / 'dashboard' / 'index.html').read_text()
    assert 'id="circleRadiusRow"' in html
    assert 'circleRadius' not in html.split('function initHwDrawer()', 1)[1].split('function boot()', 1)[0]
