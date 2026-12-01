"""2026-12-01 22h (group1, on request): breathing space for multi-drone flights.

- tracking_pause_dwell_s: the worst drone's tracking error must stay above tracking_pause_m that long before RECOVERY.
- settle_timeout_s / settle_timeout_tol_m: start the wave after the timeout once every drone is near its slot.
- yaml `mission` section -> PlannerConfig and the executive resume budget. Simulator defaults unchanged.
"""
import os

import numpy as np
import pytest

from swarm_v4 import params as P
from swarm_v4.planner import DroneState, PlannerConfig, SwarmPlanner
from swarm_v4.planner.simulate import initial_poses

HERE = os.path.dirname(os.path.abspath(__file__))
YAML = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config', 'drone_params_d1_1m.yaml')
DT = 0.02


def test_defaults_keep_old_behaviour():
    c = PlannerConfig()
    assert c.tracking_pause_dwell_s == 0.0 and c.settle_timeout_s is None
    assert (c.settle_tol_m, c.settle_speed_m_s, c.settle_dwell_s) == (0.09, 0.10, 0.5)
    assert P.resume_budget({}) == (3, None)


def test_flight_yaml_values():
    p = P.load_params(YAML)
    pc = PlannerConfig(**P.mission_planner_kwargs(p, control_lead_s=0.06))
    assert pc.tracking_pause_m == 0.24 and pc.tracking_pause_dwell_s == 0.4
    assert (pc.settle_tol_m, pc.settle_speed_m_s, pc.settle_dwell_s) == (0.12, 0.15, 0.5)
    assert pc.settle_timeout_s == 8.0 and pc.settle_timeout_tol_m == 0.20
    assert P.resume_budget(p) == (3, 40.0)


def test_unknown_mission_key_rejected(tmp_path):
    f = tmp_path / 'p.yaml'
    f.write_text('mission:\n  settle_forever: 1\n')
    with pytest.raises(ValueError):
        P.load_params(str(f))


def _engine(cfg, n=3):
    eng = SwarmPlanner(cfg)
    poses = initial_poses(n, cfg, seed=8)
    for d, p in poses.items():
        eng.update(DroneState(d, p, [0, 0, 0], 0.0))
    eng.request('line')
    out = eng.step(0.0)
    assert out.status == 'ACQUIRE'
    return eng, out


def _fly(eng, out, t_end, offset_for, t0=0.0):
    """Drones sit exactly on their last reference + offset_for(d); returns (status history, last output)."""
    t, hist = t0, []
    while t < t_end - 1e-9:
        t += DT
        for d, sp in out.setpoints.items():
            eng.update(DroneState(d, sp.position + offset_for(d), [0, 0, 0], t))
        nxt = eng.step(t)
        hist.append((round(t, 3), nxt.status))
        if not nxt.setpoints:
            return hist, nxt
        out = nxt
    return hist, out


@pytest.mark.parametrize('dwell,expect_recovery_by', [(0.0, 0.05), (0.4, 0.50)])
def test_tracking_pause_dwell(dwell, expect_recovery_by):
    eng, out = _engine(PlannerConfig(tracking_pause_dwell_s=dwell))
    bad = eng.ids[0]
    shift = np.array([0.0, 0.0, 0.30])           # above pause 0.24, below abort 0.52
    hist, _ = _fly(eng, out, 0.7, lambda d: shift if d == bad else np.zeros(3))
    first = next(t for t, s in hist if s == 'RECOVERY')
    assert first <= expect_recovery_by + 1e-6
    if dwell:
        assert first >= dwell - 1e-6               # not before the dwell


def test_short_spike_does_not_trigger_recovery_with_dwell():
    eng, out = _engine(PlannerConfig(tracking_pause_dwell_s=0.4))
    bad = eng.ids[0]
    clock = {'t': 0.0}

    def off(d):
        clock['t'] += DT / len(eng.ids)
        return np.array([0, 0, 0.30]) if d == bad and clock['t'] < 0.2 else np.zeros(3)
    hist, _ = _fly(eng, out, 1.0, off)
    assert all(s == 'ACQUIRE' for _, s in hist)


def _wave_start_time(cfg, offset, t_end=60.0):
    eng, out = _engine(cfg)
    hist, _ = _fly(eng, out, t_end, lambda d: offset)
    return next((t for t, s in hist if s == 'WAVE'), None), eng


def test_settle_gate_never_met_without_timeout():
    t, _ = _wave_start_time(PlannerConfig(), np.array([0.15, 0.0, 0.0]), t_end=40.0)
    assert t is None


def test_settle_timeout_starts_the_wave():
    cfg = PlannerConfig(settle_timeout_s=3.0, settle_timeout_tol_m=0.20)
    t, eng = _wave_start_time(cfg, np.array([0.15, 0.0, 0.0]), t_end=40.0)
    assert t is not None
    assert eng.wave_start_reason.startswith('settle_timeout')


def test_settle_timeout_waits_if_a_drone_is_too_far():
    cfg = PlannerConfig(settle_timeout_s=3.0, settle_timeout_tol_m=0.10)
    t, _ = _wave_start_time(cfg, np.array([0.15, 0.0, 0.0]), t_end=40.0)
    assert t is None
