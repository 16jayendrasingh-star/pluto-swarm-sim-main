"""Mission Setup parameter overrides (tag dashparams): only the dashboard's own file is written, values are checked
with the repo's loaders, Default deletes the file, and simulation runs get the overrides through a per-run file."""
import os

import pytest

from pluto_dashboard_adapter import launch_inputs as li
from pluto_dashboard_adapter import overrides as ov
from swarm_v4.params import load_params


@pytest.fixture
def ovfile(tmp_path, monkeypatch):
    f = tmp_path / 'dashboard_overrides.yaml'
    monkeypatch.setattr(ov, 'OVERRIDE_FILE', str(f))
    return f


def test_defaults_come_from_mission_yaml(ovfile):
    st = ov.state()
    assert not st['active'] and not ovfile.exists()
    d = {f['key']: f['default'] for f in st['fields']}
    p = load_params(ov.MISSION_FILE)
    assert d['wave.amplitude_m'] == p['wave']['amplitude_m']
    assert d['formation.line.start_gate.tol_m'] == p['formation']['line']['start_gate']['tol_m']


@pytest.mark.parametrize('bad', [{'wave.amplitude_m': 0.9}, {'wave.wavelengths_across_formation': 1.5},
                                 {'wave.amplitude_m': 0.40, 'wave.period_s': 3}, {'pid.z.kp': 1.0},
                                 {'flight.hover_height_m': 'high'}])
def test_bad_values_refused_and_nothing_written(ovfile, bad):
    with pytest.raises(ov.OverrideError):
        ov.save(bad)
    assert not ovfile.exists()


def test_save_writes_only_changed_keys_then_default_deletes(ovfile):
    mission_before = open(ov.MISSION_FILE).read()
    st = ov.save({'wave.amplitude_m': 0.25, 'flight.hover_height_m': 1.0, 'formation.line.start_gate.tol_m': 0.15})
    assert st['active'] and ovfile.exists()
    vals = ov.read_values()
    assert vals == {'wave.amplitude_m': 0.25, 'formation.line.start_gate.tol_m': 0.15}   # 1.0 = default, not stored
    p = load_params(str(ovfile))
    assert p['wave']['amplitude_m'] == 0.25 and p['wave']['period_s'] == 6.0             # rest from mission.yaml
    assert open(ov.MISSION_FILE).read() == mission_before                                 # mission.yaml untouched
    st = ov.reset()
    assert not st['active'] and not ovfile.exists()


def test_simulation_run_gets_the_overrides(ovfile, tmp_path):
    plan = li.build_plan({'formation': 'line', 'drones': 4}, run_root=str(tmp_path), gazebo_available=False)
    assert plan.params_text is None and not any(a.startswith('params_file:=') for a in plan.argv)
    ov.save({'wave.amplitude_m': 0.25})
    plan = li.build_plan({'formation': 'line', 'drones': 4}, run_root=str(tmp_path), gazebo_available=False)
    arg = [a for a in plan.argv if a.startswith('params_file:=')]
    assert arg and arg[0].endswith('sim_params_dashboard.yaml')
    assert plan.effective['wave']['amplitudeM'] == 0.25
    f = tmp_path / 'run.yaml'
    f.write_text(plan.params_text)
    p = load_params(str(f))
    assert p['wave']['amplitude_m'] == 0.25 and os.path.basename(p['_base_paths'][0]) == 'sim_mission.yaml'


def test_gazebo_scaled_run_keeps_the_scaled_arena(ovfile, tmp_path):
    ov.save({'wave.amplitude_m': 0.25})
    plan = li.build_plan({'formation': 'circle', 'drones': 6}, run_root=str(tmp_path), gazebo_available=True)
    f = tmp_path / 'run.yaml'
    f.write_text(plan.params_text)
    p = load_params(str(f))
    assert p['arena']['size_x_m'] == 4.5 and p['wave']['amplitude_m'] == 0.25
    assert os.path.basename(p['_base_paths'][0]) == 'sim_mission_gazebo.yaml'
