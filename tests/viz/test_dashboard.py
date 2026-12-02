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


def test_node_entry_point_registered():
    here = os.path.dirname(os.path.abspath(__file__))
    setup = open(os.path.join(here, '..', '..', 'src', 'swarm_v4', 'setup.py')).read()
    assert "'dashboard_node = swarm_v4.nodes.dashboard_node:main'" in setup
    assert "dashboard/vendor/*" in setup
