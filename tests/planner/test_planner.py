import math
import itertools
import numpy as np
import pytest
from scipy.optimize import linear_sum_assignment
from swarm_v4.planner import DroneState, PlannerConfig, SwarmPlanner
from swarm_v4.planner.geometry import choose_formation, hungarian
from swarm_v4.planner.paths import (
    PiecewisePath,
    ScheduledPath,
    clear_segment,
    valid_pair,
    plan_transition,
    plan_transition_adaptive,
    paths_clear_over_time,
)
from swarm_v4.planner.simulate import initial_poses, run


def make_planner(n=4, task='line', seed=8):
    cfg = PlannerConfig()
    p = initial_poses(n, cfg, seed)
    eng = SwarmPlanner(cfg)
    for d, x in p.items():
        eng.update(DroneState(d, x, np.zeros(3), 0.0))
    eng.request(task)
    return eng, p


@pytest.mark.parametrize('n', [4, 5, 6, 7, 8, 9, 10])
@pytest.mark.parametrize('task', ['line', 'circle'])
def test_slot_layout(n, task):
    cfg = PlannerConfig()
    start = np.array(list(initial_poses(n, cfg, 8).values()))
    form, perm = choose_formation(start, task, cfg)
    assert sorted(perm) == list(range(n))
    assert all(cfg.inside(x) for x in form.slots)
    gaps = np.linalg.norm(form.slots[:, None, :2] - form.slots[None, :, :2], axis=-1)
    np.fill_diagonal(gaps, np.inf)
    assert np.min(gaps) >= cfg.planning_clearance_m
    if task == 'circle':
        np.testing.assert_allclose(np.linalg.norm(form.slots[:, :2] - form.center_xy, axis=1), form.radius)
    else:
        line = form.slots[-1] - form.slots[0]
        assert math.isclose(np.linalg.norm(line), (n - 1) * cfg.nominal_spacing, rel_tol=1e-6)


def test_hungarian_global_minimum():
    a = np.array([[0, 0, 1], [1, 0, 1], [2, 0, 1], [3, 0, 1]], float)
    b = a[[2, 0, 3, 1]]
    assignment, cost = hungarian(a, b)
    assert cost == 0
    assert len(set(assignment)) == 4


def test_quintic_boundaries_and_derivatives():
    cfg = PlannerConfig()
    path = PiecewisePath([np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 1.0])], cfg)
    p0, v0, a0 = path.sample(0)
    pf, vf, af = path.sample(path.finish)
    assert np.allclose(p0, [0, 0, 1]) and np.allclose(pf, [1, 0, 1])
    assert np.linalg.norm(v0) < 1e-8 and np.linalg.norm(vf) < 1e-8
    assert np.linalg.norm(a0) < 1e-8 and np.linalg.norm(af) < 1e-8
    for t in np.linspace(0, path.finish, 30):
        _, v, a = path.sample(t)
        assert np.linalg.norm(v) <= cfg.velocity_max + 1e-6
        assert np.linalg.norm(a) <= cfg.accel_max + 1e-6


def test_blocked_initial_separation():
    cfg = PlannerConfig()
    pos = {f'D{i}': np.array([float(i) * 0.7, 0.0, 0.9]) for i in range(4)}
    pos['D1'] = pos['D0'] + np.array([0.1, 0, 0])
    with pytest.raises(ValueError, match='Initial'):
        plan_transition_adaptive(pos, {k: v.copy() for k, v in pos.items()}, cfg)


def test_no_setpoints_when_estimator_stale():
    eng, pos = make_planner()
    result = eng.step(2.0)
    assert result.status == 'BLOCKED'
    assert not result.setpoints


def test_no_setpoints_when_state_covariance_bad():
    eng, pos = make_planner()
    eng.update(DroneState('D1', pos['D1'], np.zeros(3), 0, 0.5))
    result = eng.step(0)
    assert result.status == 'BLOCKED' and not result.setpoints


def test_no_setpoints_when_actual_drones_too_close():
    eng, pos = make_planner()
    eng.update(DroneState('D2', pos['D1'] + np.array([0.10, 0, 0]), np.zeros(3), 0))
    result = eng.step(0)
    assert result.status == 'BLOCKED' and not result.setpoints


def test_n_bounds():
    # The stack supports 1..10 drones (swarm_size.py); only an empty or oversized swarm is rejected.
    cfg = PlannerConfig()
    eng = SwarmPlanner(cfg)
    with pytest.raises(ValueError):
        eng.request('line')  # no drones at all
    for i in range(cfg.n_max + 1):
        eng.update(DroneState(f'D{i:02d}', [i * 0.5 - 2.5, 0, 1], [0, 0, 0], 0))
    with pytest.raises(ValueError):
        eng.request('line')  # one more than the maximum
    # the competition minimum is enforced through the config, not hard-coded
    strict = SwarmPlanner(PlannerConfig(n_min=4))
    for i in range(3):
        strict.update(DroneState(f'D{i}', [i * 0.8, 0, 1], [0, 0, 0], 0))
    with pytest.raises(ValueError):
        strict.request('line')


def test_reference_execution_time_and_kinematics():
    eng, p = make_planner(4, 'line')
    out = eng.step(0)
    assert out.status == 'ACQUIRE'
    assert len(out.setpoints) == 4
    for r in out.setpoints.values():
        assert r.stamp == pytest.approx(eng.cfg.control_lead_s)
        assert r.position.shape == (3,) and np.isfinite(r.acceleration).all()


def test_formation_geometry_rejects_tiny_arena():
    cfg = PlannerConfig(x_min=-0.5, x_max=0.5, y_min=-0.5, y_max=0.5)
    starts = np.zeros((4, 3))
    starts[:, 2] = 0.9
    with pytest.raises(ValueError, match='No safe'):
        choose_formation(starts, 'circle', cfg)


def force_nominal_wave(eng, base_t=8.0, stamp=0.02):
    eng.step(0.0)
    eng._begin_wave()
    eng.wave_tau = base_t
    for d in eng.ids:
        r = eng._wave_reference(d, base_t + stamp + eng.cfg.control_lead_s, stamp + eng.cfg.control_lead_s)
        eng.update(DroneState(d, r.position, r.velocity, stamp))


def test_line_wave_formula_and_phase_offsets():
    eng, p = make_planner(4, 'line')
    force_nominal_wave(eng)
    o = eng.step(0.02)
    assert o.status == 'WAVE'
    for d in eng.ids:
        ref = o.setpoints[d]
        expected = eng.cfg.hover_z + eng.cfg.wave_amplitude * math.sin(ref.phase)
        assert ref.position[2] == pytest.approx(expected, abs=1e-7)
        j = eng.drone_slot[d]
        np.testing.assert_allclose(ref.position[:2], eng.formation.slots[j, :2])
    assert o.info['nominal_wave_speed_fraction'] == 1.0


def test_circle_angular_spacing_and_velocity_formula():
    eng, p = make_planner(4, 'circle')
    force_nominal_wave(eng)
    out = eng.step(0.02)
    assert out.status == 'WAVE'
    f = eng.formation
    for d, r in out.setpoints.items():
        assert abs(np.linalg.norm(r.position[:2] - f.center_xy) - f.radius) < 1e-8
        assert np.linalg.norm(r.velocity[:2]) < eng.cfg.velocity_max
        theta = math.atan2(r.position[1] - f.center_xy[1], r.position[0] - f.center_xy[0])
        assert np.dot(r.velocity[:2], [math.cos(theta), math.sin(theta)]) == pytest.approx(0.0, abs=1e-8)
    a = [out.setpoints[d].position for d in eng.ids]
    mind = min(np.linalg.norm(x - y) for k, x in enumerate(a) for y in a[:k])
    assert mind >= eng.cfg.planning_clearance_m


def test_single_acquisition_error_does_not_globally_slow_clock():
    eng, p = make_planner(4, 'line')
    o = eng.step(0)
    d = 'D1'
    orig = eng.states[d]
    eng.update(DroneState(d, orig.position + np.array([0, 0, 0.14]), np.zeros(3), 0.02))
    for e in eng.ids:
        if e != 'D1':
            eng.update(DroneState(e, eng.states[e].position, np.zeros(3), 0.02))
    o2 = eng.step(0.02)
    assert o2.status == 'ACQUIRE'
    assert eng.motion_tau == pytest.approx(0.02)
    assert o2.info['nominal_wave_speed_fraction'] == 1.0


def test_different_task_rejected_while_running():
    eng, p = make_planner()
    eng.step(0)
    with pytest.raises(RuntimeError):
        eng.request('circle')


def test_paths_safe_4_drones():
    cfg = PlannerConfig()
    starts = initial_poses(4, cfg)
    ids = sorted(starts)
    form, a = choose_formation(np.array([starts[d] for d in ids]), 'line', cfg)
    goal = {d: form.slots[a[i]] for i, d in enumerate(ids)}
    route = plan_transition(starts, goal, cfg)
    assert set(route) == set(starts)
    for i, d in enumerate(ids):
        for e in ids[:i]:
            assert paths_clear_over_time(route[d], route[e], cfg)


def test_ten_drone_adaptive_line():
    cfg = PlannerConfig()
    starts = initial_poses(10, cfg)
    ids = sorted(starts)
    f, a = choose_formation(np.array([starts[d] for d in ids]), 'line', cfg)
    goal = {d: f.slots[a[i]] for i, d in enumerate(ids)}
    paths = plan_transition_adaptive(starts, goal, cfg)
    assert set(paths) == set(starts)
    for d in ids:
        np.testing.assert_allclose(paths[d].sample(paths[d].finish)[0], goal[d])


def test_idealized_line_and_circle_smoke():
    for task in ('line', 'circle'):
        result = run(4, task, duration=18, seed=8)
        assert 'WAVE' in result['visited']
        assert result['minimum_observed_sep_m'] >= 0.5
