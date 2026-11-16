"""skip_calibration flag: SWARM_SKIP_CAMERA_CALIBRATION lets a hardware config without a calibration file start."""
import os

import pytest
import yaml

from swarm_v4.hardware import preflight
from swarm_v4.hardware.config import (SKIP_CALIBRATION_ENV, HardwareConfigError, calibration_bypassed,
                                      load_hardware_config)

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'launch', 'hardware_mission.launch.py'))


def write_cfg(tmp_path, camera=None):
    data = {'drones': {f'D{i}': {'ip': f'10.0.0.{i}'} for i in range(1, 5)}}
    if camera is not None:
        data['camera'] = camera
    p = tmp_path / 'hw.yaml'
    p.write_text(yaml.safe_dump(data))
    return str(p)


def test_without_flag_a_missing_calibration_is_refused(tmp_path, monkeypatch):
    monkeypatch.delenv(SKIP_CALIBRATION_ENV, raising=False)
    with pytest.raises(HardwareConfigError, match='calibration_file'):
        load_hardware_config(write_cfg(tmp_path), require_complete=True)


@pytest.mark.parametrize('value', ['1', 'true', 'TRUE', 'yes', 'on'])
def test_flag_allows_nominal_intrinsics(tmp_path, monkeypatch, value):
    monkeypatch.setenv(SKIP_CALIBRATION_ENV, value)
    assert calibration_bypassed()
    cfg = load_hardware_config(write_cfg(tmp_path), require_complete=True)
    assert cfg['camera']['allow_nominal_intrinsics'] is True
    assert cfg['camera']['calibration_file'] in (None, '')
    assert cfg['_calibration_bypassed'] is True


@pytest.mark.parametrize('value', ['', '0', 'false', 'no', 'off'])
def test_flag_off_values(tmp_path, monkeypatch, value):
    monkeypatch.setenv(SKIP_CALIBRATION_ENV, value)
    assert not calibration_bypassed()
    with pytest.raises(HardwareConfigError):
        load_hardware_config(write_cfg(tmp_path), require_complete=True)


def test_flag_keeps_a_configured_calibration_file(tmp_path, monkeypatch):
    monkeypatch.setenv(SKIP_CALIBRATION_ENV, '1')
    cfg = load_hardware_config(write_cfg(tmp_path, {'calibration_file': 'cam.yaml'}), require_complete=True)
    assert cfg['camera']['calibration_file'].endswith('cam.yaml')
    assert cfg['_calibration_bypassed'] is False          # a file that is set is still used


def test_flag_does_not_hide_other_problems(tmp_path, monkeypatch):
    monkeypatch.setenv(SKIP_CALIBRATION_ENV, '1')
    p = tmp_path / 'hw.yaml'
    p.write_text(yaml.safe_dump({'drones': {'D1': {'ip': None}}}))
    with pytest.raises(HardwareConfigError, match='ip'):
        load_hardware_config(str(p), require_complete=True)


def test_hw_preflight_cli_flag_sets_the_switch(tmp_path, monkeypatch):
    monkeypatch.delenv(SKIP_CALIBRATION_ENV, raising=False)
    seen = {}
    monkeypatch.setattr(preflight, 'check', lambda cfg, seconds, watch: seen.setdefault('cfg', cfg) is not None)
    assert preflight.main(['--config', write_cfg(tmp_path), '--skip-calibration']) == 0
    assert seen['cfg']['camera']['allow_nominal_intrinsics'] is True


def test_launch_declares_skip_calibration():
    src = open(LAUNCH, encoding='utf-8').read()
    assert "A('skip_calibration'" in src and 'SWARM_SKIP_CAMERA_CALIBRATION' in src
