"""Regression tests for the verification fixes (planning stall, runtime gate, radius, stop/chain)."""

import math
import numpy as np
import pytest
from swarm_v4.planner import DroneState, PlannerConfig, SwarmPlanner
from swarm_v4.planner.simulate import initial_poses


def planner(n=4, task='line', **req):
    cfg = PlannerConfig()
    p = initial_poses(n, cfg, 8)
    eng = SwarmPlanner(cfg)
    for d, x in p.items():
        eng.update(DroneState(d, x, np.zeros(3), 0.0))
    eng.request(task, **req)
    return eng, p


def refresh(eng, t):
    for d, s in list(eng.states.items()):
        eng.update(DroneState(d, s.position, s.velocity, t, sigma_m=s.sigma_m))


# ---- planning stall --------------------------------------------------------------
def test_blocking_plan_does_not_trip_gap_watchdog():
    eng, _ = planner(4, 'line')
    assert eng.step(0.0).status == 'ACQUIRE'  # plans here
    refresh(eng, 9.0)  # pretend planning stalled 9 s of wall time
    out = eng.step(9.0)
    assert out.status == 'ACQUIRE', out.info
    assert eng.motion_tau == pytest.approx(0.0)  # stall is not mission time


def test_gap_watchdog_still_trips_after_first_step():
    eng, _ = planner(4, 'line')
    eng.step(0.0)
    refresh(eng, 0.02)
    eng.step(0.02)
    refresh(eng, 1.0)
    assert eng.step(1.0).status == 'BLOCKED'


def test_plan_now_outside_loop():
    eng, _ = planner(6, 'circle')
    out = eng.plan_now(0.0)
    assert out.status == 'ACQUIRE' and out.info['planned']
    refresh(eng, 5.0)
    o = eng.step(5.0)
    assert o.status == 'ACQUIRE' and eng.motion_tau == pytest.approx(0.0)


# ---- runtime separation gate ------------------------------------------------------
def gate_planner(pair_sep):
    cfg = PlannerConfig()
    eng = SwarmPlanner(cfg)
    pos = {'A': [-1, 0, 0.9], 'B': [-1 + pair_sep, 0, 0.9], 'C': [1, 1.5, 0.9], 'D': [1, -1.5, 0.9]}
    eng.pos = pos
    for d, x in pos.items():
        eng.update(DroneState(d, x, np.zeros(3), 0.0))
    eng.ids = sorted(pos)
    return eng, pos


def feed(eng, t):
    for d, x in eng.pos.items():
        eng.update(DroneState(d, x, np.zeros(3), t))


def test_gate_tolerates_noise_level_dips_below_planned_clearance():
    eng, _ = gate_planner(0.49)  # < 0.50 planned clearance (old gate) but a normal noisy dip
    for k in range(4):
        feed(eng, 0.02 * k)
        assert eng._health(0.02 * k) is None


def test_gate_trips_on_persistent_soft_violation():
    # v4: the HARD threshold already includes 3-sigma uncertainty (0.376 + ~0.051 = 0.427 at sigma 0.012), so
    # the old literal 0.42 is now a HARD (immediate) violation. A *soft* violation lies between hard and
    # hard+runtime_gate_pad; derive it from the config instead of a stale constant. The assertion is unchanged.
    cfg = PlannerConfig()
    hard = cfg.structural_sep() + cfg.safety_sigma_factor * math.sqrt(2) * 0.012
    eng, _ = gate_planner(hard + 0.5 * cfg.runtime_gate_pad_m)
    res = None
    for k in range(12):
        feed(eng, 0.02 * k)
        res = eng._health(0.02 * k)
        if res:
            break
    assert res and 'Unsafe actual separation' in res and k >= 5  # ~0.10 s debounce


def test_gate_trips_immediately_on_hard_violation():
    eng, _ = gate_planner(0.36)
    feed(eng, 0.0)
    assert 'hard' in eng._health(0.0)


# ---- radius / spacing override ----------------------------------------------------
@pytest.mark.parametrize('n,R', [(4, 0.8), (6, 1.0), (10, 1.3)])
def test_user_radius_is_used(n, R):
    eng, _ = planner(n, 'circle', radius=R)
    assert eng.step(0.0).status == 'ACQUIRE'
    assert eng.formation.radius == pytest.approx(R)
    d = np.linalg.norm(eng.formation.slots[:, :2] - eng.formation.center_xy, axis=1)
    np.testing.assert_allclose(d, R)


def test_radius_too_small_rejected():
    cfg = PlannerConfig()
    eng = SwarmPlanner(cfg)
    for d, x in initial_poses(10, cfg, 8).items():
        eng.update(DroneState(d, x, np.zeros(3), 0.0))
    with pytest.raises(ValueError):
        eng.request('circle', radius=0.6)
    with pytest.raises(ValueError):
        eng.request('line', radius=1.0)


def test_line_spacing_override():
    eng, _ = planner(5, 'line', spacing=0.70)
    eng.step(0.0)
    g = np.linalg.norm(np.diff(eng.formation.slots[:, :2], axis=0), axis=1)
    np.testing.assert_allclose(g, 0.70)


# ---- stop ramp kinematics ---------------------------------------------------------
@pytest.mark.parametrize('task', ['line', 'circle'])
@pytest.mark.parametrize('n', [4, 10])
def test_stop_ramp_is_kinematically_consistent_and_ends_at_rest(task, n):
    eng, _ = planner(n, task)
    eng.step(0.0)
    eng._begin_wave()
    eng.wave_tau = 12.0
    eng.stop()
    ts = eng.stop_tau
    c = eng.cfg
    h = 1e-4
    prev = None
    for t in np.arange(ts - 1.0, ts + 9.0, 0.05):
        for d in eng.ids:
            r = eng._wave_reference(d, t, 0.0)
            rp = eng._wave_reference(d, t + h, 0.0)
            rm = eng._wave_reference(d, t - h, 0.0)
            assert np.linalg.norm((rp.position - rm.position) / (2 * h) - r.velocity) < 1e-6
            assert np.linalg.norm((rp.velocity - rm.velocity) / (2 * h) - r.acceleration) < 5e-4
            assert np.linalg.norm(r.velocity) <= c.velocity_max and np.linalg.norm(r.acceleration) <= c.accel_max
    for d in eng.ids:  # at rest at hover altitude, identical for any later time
        a = eng._wave_reference(d, ts + 8.0, 0.0)
        b = eng._wave_reference(d, ts + 30.0, 0.0)
        assert np.linalg.norm(a.velocity) < 1e-9 and np.linalg.norm(a.acceleration) < 1e-9
        assert a.position[2] == pytest.approx(c.hover_z, abs=1e-9)
        np.testing.assert_allclose(a.position, b.position, atol=1e-9)


def test_stop_only_valid_in_wave():
    eng, _ = planner(4, 'line')
    with pytest.raises(RuntimeError):
        eng.stop()


# ---- chained assignments ------------------------------------------------------------
@pytest.mark.parametrize('n,seq', [(4, ('line', 'circle')), (5, ('circle', 'line'))])
def test_sequence_chain_completes_with_noise_and_no_seam(n, seq):
    from swarm_v4.planner.simulate import run_sequence

    r = run_sequence(n, seq, wave_s=8.0, noise=0.012)
    states = [(l[0], l[1]) for l in r['log']]
    assert states.count((seq[0], 'COMPLETE')) == 1 and states[-1] == (seq[1], 'COMPLETE'), r['log']
    assert all(l[1] not in ('BLOCKED', 'REPLAN_REQUIRED') for l in r['log'])
    assert r['min_sep_m'] >= 0.5
    assert r['max_setpoint_jump_m'] <= 0.011 + 1e-3  # <= velocity_max * dt (no seam at hand-over)
