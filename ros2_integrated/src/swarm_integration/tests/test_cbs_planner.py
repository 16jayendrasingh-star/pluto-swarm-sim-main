import numpy as np
import pytest
import swarm_planner.cbs as cbs_module
from swarm_planner.cbs import CBSValidationError, _conflict, plan_transition_cbs
from swarm_planner.models import PlannerConfig
from swarm_planner.paths import paths_clear_over_time


def test_swapping_drones_get_safe_coordinated_trajectories():
    c = PlannerConfig()
    starts = {'A': np.array([-.9, 0., .9]), 'B': np.array([.9, 0., .9])}
    goals = {'A': starts['B'].copy(), 'B': starts['A'].copy()}
    routes = plan_transition_cbs(starts, goals, c)
    assert paths_clear_over_time(routes['A'], routes['B'], c)
    for drone in starts:
        np.testing.assert_allclose(routes[drone].sample(0)[0], starts[drone])
        np.testing.assert_allclose(routes[drone].sample(routes[drone].finish + 1)[0], goals[drone])
        for left, right in zip(routes[drone].moves, routes[drone].moves[1:]):
            if abs(left.finish-right.start_time) < 1e-8:
                np.testing.assert_allclose(left.sample(left.finish)[1], right.sample(right.start_time)[1], atol=1e-8)
        for t in np.linspace(0, routes[drone].finish, 500):
            _, velocity, acceleration = routes[drone].sample(t)
            assert np.linalg.norm(velocity) <= c.velocity_max + 1e-8
            assert np.linalg.norm(acceleration) <= c.accel_max + 1e-8
    assert any(np.linalg.norm(m.sample(m.finish)[1]) > .01
               for route in routes.values() for m in route.moves[:-1])
    assert max(route.finish for route in routes.values()) < 10.61


def test_cbs_rejects_unsafe_goal_configuration():
    starts = {'A': np.array([-1., 0., .9]), 'B': np.array([1., 0., .9])}
    goals = {'A': np.array([0., 0., .9]), 'B': np.array([0., 0., 1.3])}
    with pytest.raises(ValueError, match='separation'):
        plan_transition_cbs(starts, goals, PlannerConfig())


def test_rejected_continuous_candidate_is_retained_for_draw_only_debug(monkeypatch):
    starts = {'A': np.array([-.9, -.4, .9]), 'B': np.array([.9, .4, .9])}
    goals = {'A': np.array([-.2, -.4, .9]), 'B': np.array([.2, .4, .9])}
    monkeypatch.setattr(cbs_module, 'paths_clear_over_time', lambda *_args, **_kwargs: False)
    with pytest.raises(CBSValidationError) as caught:
        plan_transition_cbs(starts, goals, PlannerConfig())
    debug = caught.value.debug_candidate
    assert debug['validated'] is False and debug['execute'] is False
    assert debug['conflicts']
    assert set(debug['paths']) == {'A', 'B'}
    assert all({'start_time', 'duration', 'from', 'to'} <= set(move)
               for moves in debug['paths'].values() for move in moves)


def test_cbs_conflict_check_includes_final_validator_sampling_margin():
    cfg = PlannerConfig()
    duration = 1.0
    # Nominal 0.50 m clearance passes, but the final validator requires a
    # small additional motion/sampling certificate margin.
    assert _conflict(np.array([0., 0., .9]), np.array([0., 0., .9]),
                     np.array([.5001, 0., .9]), np.array([.5001, 0., .9]), cfg, duration)
    assert not _conflict(np.array([0., 0., .9]), np.array([0., 0., .9]),
                         np.array([.501, 0., .9]), np.array([.501, 0., .9]), cfg, duration)
