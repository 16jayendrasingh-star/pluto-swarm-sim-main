"""SWARM_HARDWARE_DRONES / drones:= : fly a subset (e.g. ONE drone) of the drones listed in hardware.yaml."""
import os

import pytest
import yaml

from swarm_v4.hardware import preflight
from swarm_v4.hardware.config import (DRONES_ENV, SKIP_CALIBRATION_ENV, HardwareConfigError, load_hardware_config,
                                      marker_table, selected_drones)

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'launch', 'hardware_mission.launch.py'))
COMPOSE = os.path.normpath(os.path.join(HERE, '..', '..', 'docker-compose.yml'))


@pytest.fixture(autouse=True)
def _env(monkeypatch):
    monkeypatch.delenv(DRONES_ENV, raising=False)
    monkeypatch.setenv(SKIP_CALIBRATION_ENV, '1')          # no calibration file in these synthetic configs


def write_cfg(tmp_path, drones=None):
    drones = drones if drones is not None else {f'D{i}': {'ip': f'10.0.0.{i}', 'marker_id': i - 1} for i in range(1, 5)}
    p = tmp_path / 'hw.yaml'
    p.write_text(yaml.safe_dump({'drones': drones}))
    return str(p)


@pytest.mark.parametrize('raw, ids', [('', []), ('D1', ['D1']), ('d1', ['D1']), ('1', ['D1']), (' D1 , D3 ', ['D1', 'D3']),
                                      ('D2,D2', ['D2']), ('D1;D4', ['D1', 'D4'])])
def test_parse_selection(raw, ids):
    assert selected_drones(raw) == ids


def test_no_selection_keeps_every_drone(tmp_path):
    cfg = load_hardware_config(write_cfg(tmp_path), require_complete=True)
    assert list(cfg['drones']) == ['D1', 'D2', 'D3', 'D4']
    assert cfg['_drone_selection'] == []


def test_one_drone_selected(tmp_path, monkeypatch):
    monkeypatch.setenv(DRONES_ENV, 'D1')
    cfg = load_hardware_config(write_cfg(tmp_path), require_complete=True)
    assert list(cfg['drones']) == ['D1']
    assert marker_table(cfg) == {0: 'D1'}                 # other drones' markers are then ignored as unknown ids
    assert cfg['_drone_selection'] == ['D1']


def test_two_drones_keep_their_settings(tmp_path, monkeypatch):
    monkeypatch.setenv(DRONES_ENV, 'D2,D1')
    cfg = load_hardware_config(write_cfg(tmp_path), require_complete=True)
    assert list(cfg['drones']) == ['D1', 'D2']
    assert cfg['drones']['D2']['ip'] == '10.0.0.2' and cfg['drones']['D2']['marker_id'] == 1


@pytest.mark.parametrize('sel', ['D3', 'D1,D3', 'D2'])
def test_selection_must_start_at_d1_and_stay_consecutive(tmp_path, monkeypatch, sel):
    monkeypatch.setenv(DRONES_ENV, sel)
    with pytest.raises(HardwareConfigError, match='consecutive'):
        load_hardware_config(write_cfg(tmp_path), require_complete=True)


def test_unselected_drones_need_no_ip(tmp_path, monkeypatch):
    path = write_cfg(tmp_path, {'D1': {'ip': '10.0.0.1'}, 'D2': {'ip': None}, 'D3': {'ip': None}})
    with pytest.raises(HardwareConfigError, match='ip'):
        load_hardware_config(path, require_complete=True)
    monkeypatch.setenv(DRONES_ENV, 'D1')
    assert list(load_hardware_config(path, require_complete=True)['drones']) == ['D1']


def test_unknown_drone_is_an_error(tmp_path, monkeypatch):
    monkeypatch.setenv(DRONES_ENV, 'D1,D7')
    with pytest.raises(HardwareConfigError, match='D7 not in'):
        load_hardware_config(write_cfg(tmp_path), require_complete=True)


def test_preflight_cli_flag_sets_the_switch(tmp_path, monkeypatch):
    seen = {}
    monkeypatch.setattr(preflight, 'check', lambda cfg, seconds, watch: seen.setdefault('cfg', cfg) is not None)
    assert preflight.main(['--config', write_cfg(tmp_path), '--drones', 'd1']) == 0
    assert list(seen['cfg']['drones']) == ['D1']


def test_launch_and_compose_declare_the_switch():
    src = open(LAUNCH, encoding='utf-8').read()
    assert "A('drones'" in src and 'SWARM_HARDWARE_DRONES' in src and 'SetEnvironmentVariable(DRONES_ENV' in src
    assert 'SWARM_HARDWARE_DRONES=${HARDWARE_DRONES:-}' in open(COMPOSE, encoding='utf-8').read()
