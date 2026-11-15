"""Regression tests for faults found in the verification review of the cascaded PID."""

import math
import numpy as np
import pytest
from swarm_v4.controller.core import Config, State, Reference, Heading, SwarmController

T = 10.0


def mk(states_pos, vel=None, sigma=0.006, refs=None, now=T):
    s, r, h = {}, {}, {}
    for d, p in states_pos.items():
        p = np.asarray(p, float)
        v = np.zeros(3) if vel is None else np.asarray(vel.get(d, np.zeros(3)))
        s[d] = State(d, p, v, now + 0.03, now, sigma)
        g = p if refs is None or d not in refs else np.asarray(refs[d], float)
        r[d] = Reference(d, g, np.zeros(3), np.zeros(3), now + 0.03, now)
        h[d] = Heading(0.0, now, now)
    return s, r, h


# ---- F-C: RC quantization must not invalidate a safe projection --------------------
def test_safety_intervention_never_fails_post_quantization_check():
    rng = np.random.default_rng(5)
    bad = 0
    modified = 0
    for _ in range(300):
        gap = rng.uniform(0.50, 0.62)
        ang = rng.uniform(0, math.pi)
        u = np.array([math.cos(ang), math.sin(ang), 0.0])
        z = np.array([0, 0, 0.9])
        cl = rng.uniform(0, 0.22)
        pos = {'D1': -u * gap / 2 + z, 'D2': u * gap / 2 + z, 'D3': [0, 1.8, 0.9], 'D4': [0, -1.8, 0.9]}
        vel = {'D1': u * cl, 'D2': -u * cl}
        refs = {'D1': pos['D1'] + u * 0.8, 'D2': pos['D2'] - u * 0.8}
        out = SwarmController().step(T, *mk(pos, vel, refs=refs))
        bad += out.reason.startswith('POST_MAPPING')
        modified += bool(out.diagnostics.get('modified_by_safety'))
    assert bad == 0 and modified > 100


def test_persistent_conflict_is_not_blocked_every_tick():
    core = SwarmController()
    res = []
    for k in range(50):
        now = T + 0.02 * k
        pos = {'D1': [-1.8, 0, 0.95], 'D2': [-1.2, 0, 0.95], 'D3': [0.5, 0, 0.95], 'D4': [1.5, 0, 0.95]}
        refs = {'D1': [-1.2, 0, 0.95], 'D2': [-1.8, 0, 0.95]}
        res.append(core.step(now, *mk(pos, refs=refs, now=now)))
    assert all(x.status == 'SAFE_CANDIDATE' for x in res) and all(x.diagnostics['modified_by_safety'] for x in res)


# ---- F-D: safety clearance must be consistent with planner formations --------------
@pytest.mark.parametrize('sigma', [0.006, 0.012, 0.02, 0.03])
def test_planner_nominal_formations_not_blocked_at_realistic_sigma(sigma):
    line = {f'D{i+1}': [(i - 4.5) * 0.56, 0, 0.9] for i in range(10)}
    circ = {
        f'D{i+1}': [0.936 * math.cos(2 * math.pi * i / 10), 0.936 * math.sin(2 * math.pi * i / 10), 0.9]
        for i in range(10)
    }
    for pos in (line, circ):
        out = SwarmController().step(T, *mk(pos, sigma=sigma))
        assert out.status == 'SAFE_CANDIDATE', out.reason


def test_estimator_gate_consistent_with_clearance():
    cfg = Config()
    # at the largest accepted sigma the 0.56 m planner spacing must still clear the safety separation
    req = (
        cfg.nominal_sep
        + cfg.command_quantization_margin_m
        + cfg.uncertainty_k * math.hypot(cfg.max_sigma_m, cfg.max_sigma_m)
    )
    assert req < 0.56
    line = {f'D{i+1}': [(i - 4.5) * 0.56, 0, 0.9] for i in range(10)}
    assert SwarmController().step(T, *mk(line, sigma=cfg.max_sigma_m * 1.5)).reason == 'ESTIMATOR_UNCERTAIN'


# ---- F-A: integrator authority --------------------------------------------------------
def test_integrator_can_supply_realistic_trim():
    cfg = Config()
    # +/-20 RC counts of hover-throttle error = 0.27 m/s^2 must be within integrator authority
    assert cfg.int_accel_limit_z >= 20 / cfg.rc_per_mps2_thrust
    core = SwarmController(cfg)
    for k in range(400):  # sustained 6 cm low error
        now = T + 0.02 * k
        s, r, h = mk({f'D{i+1}': [(i - 1.5) * 0.9, 0, 0.95] for i in range(4)}, now=now, refs={'D1': [-1.35, 0, 1.01]})
        assert core.step(now, s, r, h).status == 'SAFE_CANDIDATE'
    assert cfg.vel_ki[2] * core.int_v['D1'][2] > 0.036 * 2  # old hard ceiling was 0.036 m/s^2


def test_closed_loop_hover_with_throttle_and_trim_mismatch():
    from examples.closed_loop_bench import run

    r = run(n=4, seconds=30.0, thrust_bias_counts=20.0, trim_counts=6.0)
    assert set(r['statuses']) == {'SAFE_CANDIDATE'}
    assert r['rms_err_last10s'] < 0.012 and r['max_abs_z_err'] < 0.02  # original: 0.067 / 0.095 (60 s)


def test_closed_loop_wave_tracking_with_mismatch():
    from examples.closed_loop_bench import run

    r = run(n=4, seconds=30.0, wave=True)
    assert set(r['statuses']) == {'SAFE_CANDIDATE'}
    assert r['rms_err_last10s'] < 0.02 and r['min_sep'] > 0.5


# ---- F-B: per-drone anti-windup -----------------------------------------------------------
def test_other_drones_safety_intervention_does_not_erase_integrator():
    core = SwarmController()
    base = {'D1': [-1.8, 0, 0.95], 'D2': [-1.2, 0, 0.95], 'D3': [0.5, 0, 0.95], 'D4': [1.5, 0, 0.95]}
    for k in range(50):
        now = T + 0.02 * k
        assert core.step(now, *mk(base, now=now, refs={'D3': [0.5, 0, 1.0]})).status == 'SAFE_CANDIDATE'
    before = core.int_v['D3'][2]
    for k in range(50, 100):
        now = T + 0.02 * k
        out = core.step(
            now, *mk(base, now=now, refs={'D3': [0.5, 0, 1.0], 'D1': [-1.2, 0, 0.95], 'D2': [-1.8, 0, 0.95]})
        )
        assert out.diagnostics['modified_by_safety']
    assert core.int_v['D3'][2] >= before  # old: decayed 10%/tick swarm-wide


# ---- F-G: trim survives short interruptions, is discarded after long ones --------------
def test_trim_survives_late_tick_and_phase_change_but_not_long_idle():
    core = SwarmController()
    base = {f'D{i+1}': [(i - 1.5) * 0.9, 0, 0.95] for i in range(4)}
    for k in range(50):
        now = T + 0.02 * k
        core.step(now, *mk(base, now=now, refs={'D3': [base['D3'][0], 0, 1.0]}))
    before = core.int_v['D3'].copy()
    now = T + 0.02 * 52
    assert core.step(now, *mk(base, now=now)).reason == 'CONTROL_LOOP_GAP'
    assert not core.held_position_correction
    np.testing.assert_allclose(core.int_v['D3'], before)
    now = T + 0.02 * 53
    out = core.step(now, *mk(base, now=now), 'ACQUIRE')  # phase change: held output reset, trim kept
    assert out.status == 'SAFE_CANDIDATE' and core.int_v['D3'][2] != 0.0
    now += 3.0  # idle far beyond integral_keep_s
    core.step(now, *mk(base, now=now), 'ACQUIRE')
    assert core.int_v.get('D3') is None or abs(core.int_v['D3'][2]) < 1e-12 or core.last_t is None


def test_yaw_hold_reference_kept_across_phase_change():
    core = SwarmController()
    base = {f'D{i+1}': [(i - 1.5) * 0.9, 0, 0.95] for i in range(4)}
    s, r, h = mk(base)
    for d in h:
        h[d] = Heading(0.2, T, T)
    core.step(T, s, r, h, 'ACQUIRE')
    ref0 = dict(core.held_yaw)
    now = T + 0.02
    s, r, h = mk(base, now=now)
    for d in h:
        h[d] = Heading(0.35, now, now)  # yaw drifted
    core.step(now, s, r, h, 'WAVE')
    assert core.held_yaw == ref0  # old: reference silently re-captured at drifted yaw
