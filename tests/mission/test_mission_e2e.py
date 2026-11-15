"""End-to-end standalone mission tests (RGB-D render -> estimate -> plan -> control -> 6-DoF plant)."""
import pytest
from swarm_v4.mission.executive import Mission, MissionConfig

slow = pytest.mark.slow


def test_anti_leak_blind_camera_must_refuse_to_arm():
    """If the estimator could secretly use truth, a dark camera would still fly. It must not."""
    r = Mission(MissionConfig(n=4, seed=3, tasks=('circle',), hide_camera=True, max_seconds=20.0, save_images=False)).run()
    assert r['outcome'] == 'PREFLIGHT_REJECTED'
    assert r['sim_seconds'] < 10.0


@slow
def test_nominal_mission_completes_with_zero_contact():
    r = Mission(MissionConfig(n=4, seed=3, tasks=('circle',), wave_s=6.0, max_seconds=90.0, save_images=False)).run()
    assert r['outcome'] == 'COMPLETED', (r['outcome'], r['stop_reason'])
    assert r['body_contact_ticks_lt_0p20m'] == 0
    assert r['clearance_violation_ticks_lt_0p36m'] == 0
    assert r['controller_emergency_ticks'] == 0
    assert not r['hard_landings']
    assert r['mean_estimation_error_m'] < 0.03


@slow
def test_long_camera_blackout_gives_controlled_landing_not_motor_kill():
    r = Mission(MissionConfig(n=4, seed=3, tasks=('circle',), wave_s=8.0, max_seconds=90.0, save_images=False,
                              faults=({'kind': 'camera_blackout', 't0': 26.0, 't1': 29.0},))).run()
    assert r['outcome'] in ('COMPLETED', 'FAULT_LANDING_COMPLETED')
    assert r['body_contact_ticks_lt_0p20m'] == 0 and not r['hard_landings']
    assert not any(e[1] == 'ABORT_ALL_MOTORS' for e in r['events'])
