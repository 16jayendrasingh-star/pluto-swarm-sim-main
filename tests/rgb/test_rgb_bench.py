"""Regression guards on the synthetic benchmark (rgb.bench): the RGB estimator must stay better than the legacy one."""
import pytest

from swarm_v4.rgb.bench import compare
from swarm_v4.rgb.scenarios import SCENARIOS
from swarm_v4.rgb.synth import C920_ARENA, SIM_RGB, Faults


@pytest.fixture(scope='module')
def nominal():
    return compare(SIM_RGB, 4, 11, Faults(), duration=45.0, which=('rgb', 'legacy'))


def test_rgb_height_is_more_accurate_and_honest_than_legacy(nominal):
    r, l = nominal['rgb'], nominal['legacy']
    assert r['z']['rms_cm'] < l['z']['rms_cm']
    assert r['z']['rms_cm'] < 0.6 * l['z']['rms_cm']          # about 3x better on the simulator camera geometry
    assert 0.1 < r['z']['nees'] < 1.5                         # sigma is honest or mildly conservative; legacy is overconfident
    assert l['z']['nees'] > 3 * r['z']['nees']


def test_rgb_horizontal_is_at_least_as_accurate(nominal):
    r, l = nominal['rgb'], nominal['legacy']
    for a in 'xy':
        assert r[a]['rms_cm'] <= l[a]['rms_cm'] * 1.05
        assert r[a]['max_cm'] < 5.0


def test_estimator_is_cheap(nominal):
    assert nominal['rgb']['ms_mean'] < 2.0                   # per estimate call, python


@pytest.mark.parametrize('name', ['baro_jump_and_dropout', 'camera_noise_latency'])
def test_robust_to_baro_and_camera_faults(name):
    sc = SCENARIOS[name]
    res = compare(SIM_RGB, 4, 12, sc['faults'], duration=60.0, which=('rgb',), truth_kwargs=sc.get('truth'))
    m = res['rgb']
    assert m['z']['rms_cm'] < 6.0 and m['x']['rms_cm'] < 3.0 and m['y']['rms_cm'] < 3.0
    assert m['frac_lost'] < 0.02


def test_c920_arena_profile_runs():
    res = compare(C920_ARENA, 4, 13, Faults(), duration=45.0, which=('rgb',))
    m = res['rgb']
    assert m['z']['rms_cm'] < 5.0 and m['x']['rms_cm'] < 2.0
