"""Optimized acquisition ladder (planner/acquisition_planner.py + conflict_based_search.py)."""
import numpy as np
import pytest

from swarm_v4.planner import DroneState, PlannerConfig, SwarmPlanner
from swarm_v4.planner import acquisition_planner as ap
from swarm_v4.planner.conflict_based_search import (cell_centre, cell_of_point, conflict_based_search,
                                                    lockstep_positions, planning_grid, scan_conflicts)
from swarm_v4.planner.geometry import choose_formation
from swarm_v4.planner.paths import paths_clear_over_time

Z = PlannerConfig().hover_z


def mission_config():
    """The configuration the mission executive flies with."""
    return PlannerConfig(acquisition_schedule='parallel', nominal_spacing=0.68, safety_early_margin_m=0.12,
                         acquisition_velocity_max=0.22, acquisition_accel_max=0.40, slot_margin_m=0.25).check()


def points(*xy):
    return {f'D{i + 1}': np.array([x, y, Z]) for i, (x, y) in enumerate(xy)}


def assert_safe_and_complete(routes, starts, goals, cfg):
    ids = list(routes)
    for i, a in enumerate(ids):
        for b in ids[:i]:
            assert paths_clear_over_time(routes[a], routes[b], cfg), f'{a}/{b} not clear'
    for d in ids:
        assert np.allclose(routes[d].sample(0.0)[0], starts[d], atol=1e-9)
        assert np.allclose(routes[d].sample(routes[d].finish + 1.0)[0], goals[d], atol=1e-9)


def random_case(cfg, n, task, seed):
    rng = np.random.default_rng(seed)
    placed = []
    while len(placed) < n:
        p = np.array([rng.uniform(cfg.x_min + 0.3, cfg.x_max - 0.3), rng.uniform(cfg.y_min + 0.3, cfg.y_max - 0.3), Z])
        if all(np.linalg.norm(p - q) > cfg.planning_clearance_m + 0.05 for q in placed):
            placed.append(p)
    formation, assignment = choose_formation(np.array(placed), task, cfg)
    ids = [f'D{i + 1}' for i in range(n)]
    return ({d: placed[i] for i, d in enumerate(ids)},
            {d: formation.slots[int(assignment[i])].copy() for i, d in enumerate(ids)})


# --------------------------------------------------------------------------------------- the ladder
def test_parallel_moves_use_the_direct_tier():
    cfg = PlannerConfig()
    starts = points((-2, -1), (-2, 0), (-2, 1), (-2, 2))
    goals = points((2, -1), (2, 0), (2, 1), (2, 2))
    routes, tier = ap.plan_acquisition_with_tier(starts, goals, cfg)
    assert tier == 'direct[margin]'
    assert all(len(r.waypoints) == 2 and r.start_time == 0.0 for r in routes.values())
    assert_safe_and_complete(routes, starts, goals, cfg)


def swap_case():
    """D1/D2 swap places head-on while D3/D4 fly alongside: straight routes would collide."""
    return (points((-1.5, 0), (1.5, 0), (-1.5, 2), (1.5, 2)),
            points((1.5, 0), (-1.5, 0), (1.5, 2), (-1.5, 2)))


def test_head_on_swap_is_not_flown_direct_and_is_certified():
    cfg = PlannerConfig()
    starts, goals = swap_case()
    routes, tier = ap.plan_acquisition_with_tier(starts, goals, cfg)
    assert not tier.startswith('direct')
    assert_safe_and_complete(routes, starts, goals, cfg)


@pytest.mark.parametrize('n,task,seed', [(4, 'circle', 0), (4, 'line', 1), (6, 'circle', 2), (8, 'line', 3),
                                         (10, 'circle', 4)])
def test_mission_config_plans_are_safe_and_within_the_acquisition_envelope(n, task, seed):
    cfg = mission_config()
    starts, goals = random_case(cfg, n, task, seed)
    routes, _ = ap.plan_acquisition_with_tier(starts, goals, cfg)
    assert_safe_and_complete(routes, starts, goals, cfg)
    for route in routes.values():
        for t in np.linspace(0.0, route.finish, 200):
            _, velocity, accel = route.sample(t)
            assert np.linalg.norm(velocity) <= cfg.acquisition_velocity_max + 1e-6
            assert np.linalg.norm(accel) <= cfg.accel_max + 1e-6


@pytest.mark.parametrize('n', [1, 2, 3])
def test_small_swarms(n):
    cfg = mission_config()
    starts, goals = random_case(cfg, n, 'circle', seed=10 + n)
    routes, _ = ap.plan_acquisition_with_tier(starts, goals, cfg)
    assert_safe_and_complete(routes, starts, goals, cfg)


def test_degraded_input_goes_straight_to_the_v4_planners():
    cfg = PlannerConfig()
    starts = points((0, 0), (0.30, 0), (2, 0), (2, 1))                 # D1/D2 already inside the clearance
    goals = points((-1, 0), (1, 0), (2, 0), (2, 1))
    assert ap.is_degraded_input(starts, goals, cfg)
    with pytest.raises(ValueError):                                    # exactly what v4 does with this input
        ap.plan_acquisition_with_tier(starts, goals, cfg)
    outside = points((cfg.x_max + 1, 0), (0, 0))
    assert ap.is_degraded_input(outside, points((0, 1), (1, 1)), cfg)


def test_exhausted_budget_still_returns_a_certified_plan_from_v4():
    cfg = PlannerConfig()
    starts, goals = swap_case()
    routes, tier = ap.plan_acquisition_with_tier(starts, goals, cfg, wall_budget_s=0.0)
    assert tier.startswith('v4_')
    assert_safe_and_complete(routes, starts, goals, cfg)


def test_mismatched_ids_are_rejected():
    with pytest.raises(ValueError):
        ap.plan_acquisition_with_tier(points((0, 0)), {'other': np.array([1.0, 0, Z])}, PlannerConfig())


# ------------------------------------------------------------------------------ derived configurations
def test_reference_speed_is_capped_but_a_slower_mission_envelope_is_kept():
    default = PlannerConfig()
    timing = ap.reference_config(default)
    assert timing.acquisition_velocity_max == pytest.approx(ap.REFERENCE_SPEED_FRACTION * default.velocity_max)
    assert timing.velocity_max == default.velocity_max                 # hard limits untouched
    mission = mission_config()
    assert ap.reference_config(mission).acquisition_velocity_max == mission.acquisition_velocity_max


def test_margin_clearance_never_reaches_the_slot_spacing():
    for cfg in (PlannerConfig(), mission_config()):
        margin = ap.margin_config(cfg)
        assert cfg.planning_clearance_m <= margin.planning_clearance_m < cfg.nominal_spacing


# --------------------------------------------------------------------------------------- grid emission
def test_route_reaches_goal_when_start_and_goal_share_a_grid_cell():
    """Regression: the route used to collapse to [start, start] and the drone never reached its slot."""
    cfg = PlannerConfig()
    step, origin = planning_grid(cfg)
    centre = cell_centre((10, 10), origin, step)
    starts = {'D1': centre + [-0.04, 0.0, 0.0], 'D2': np.array([2.0, 2.0, Z])}
    goals = {'D1': centre + [0.05, 0.03, 0.0], 'D2': np.array([2.0, 1.0, Z])}
    assert cell_of_point(starts['D1'], origin, step) == cell_of_point(goals['D1'], origin, step)
    routes = ap.plan_with_cbs(starts, goals, cfg, ap.reference_config(cfg), cfg.grid_step_m, 4000, 3.0)
    assert_safe_and_complete(routes, starts, goals, cfg)


def test_leading_wait_stays_at_the_exact_start():
    """Regression: a wait in the start cell used to become a hop to the cell centre, losing the wait."""
    cfg = PlannerConfig()
    step, origin = planning_grid(cfg)
    start = cell_centre((5, 5), origin, step) + [0.03, -0.02, 0.0]
    goal = cell_centre((8, 5), origin, step) + [0.01, 0.02, 0.0]
    cell_routes = {'D1': [((5, 5), 0), ((5, 5), 1), ((5, 5), 2), ((6, 5), 3), ((7, 5), 4), ((8, 5), 5), ((8, 5), 6)]}
    positions, count = lockstep_positions(cell_routes, {'D1': start}, {'D1': goal}, ['D1'], origin, step)
    track = positions['D1']
    assert count == 7
    assert all(np.allclose(track[i], start) for i in range(3))         # still waiting at the true start
    assert np.allclose(track[3], cell_centre((6, 5), origin, step))
    assert all(np.allclose(track[i], goal) for i in (5, 6))            # parked on the true goal


def test_grid_solution_has_no_conflicts():
    cfg = PlannerConfig()
    starts, goals = swap_case()
    with pytest.raises(ValueError):                                    # flown straight, each pair would collide
        ap.plan_direct(starts, goals, cfg, ap.reference_config(cfg))
    solution = conflict_based_search(starts, goals, cfg, cruise_speed_m_s=cfg.velocity_max, max_wall_s=20.0)
    conflict, count = scan_conflicts(solution.cell_routes, list(starts), cfg, solution.grid_origin,
                                     solution.grid_step_m, solution.time_step_s, starts, goals)
    assert conflict is None and count == 0


def test_simplify_route_drops_collinear_and_hairline_points():
    p = lambda x, y: np.array([x, y, Z])
    route = ap.simplify_route([p(0, 0), p(0, 0), p(1, 0), p(2, 0), p(2, 1), p(2, 1.001)], min_segment_m=0.05)
    assert [tuple(q[:2]) for q in route] == [(0, 0), (2, 0), (2, 1.001)]


# ----------------------------------------------------------------------------------- mission integration
def test_swarm_planner_reports_the_tier_and_reaches_acquire():
    planner = SwarmPlanner(PlannerConfig())
    for i in range(4):
        planner.update(DroneState(f'D{i + 1}', [i * 0.9 - 1.35, -1.5, Z], [0, 0, 0], 0.0))
    planner.request('circle')
    result = planner.plan_now(0.0)
    assert result.status == 'ACQUIRE'
    assert result.info['planner_tier'] == planner.plan_tier and planner.plan_tier
    assert_safe_and_complete(planner.paths, {d: planner.states[d].position for d in planner.ids},
                             {d: planner.formation.slots[planner.drone_slot[d]] for d in planner.ids}, planner.cfg)
