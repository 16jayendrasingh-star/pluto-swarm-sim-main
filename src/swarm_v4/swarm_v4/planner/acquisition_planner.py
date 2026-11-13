"""Formation-acquisition planner: the best certified way to fly every drone to its slot.

WHAT THIS FILE DOES:
  Given where each drone is and which slot it was assigned, returns one timed route per drone.
  It tries several planning strategies, cheapest and lowest-delay first, and falls back to the
  original v4 planners (paths.plan_transition / plan_transition_adaptive) if none succeeds.

  NOTHING is returned unless every pair of routes passes paths.paths_clear_over_time, the same
  continuous-time certificate the rest of the stack trusts. The runtime safety layers
  (AcquisitionSafety, the controller's safety filter, the supervisor) are untouched and still
  watch the flight.

HOW IT WORKS (the ladder, see plan_acquisition_with_tier):
  0. degraded input  - drones already too close or outside the arena: hand over to v4's planners,
                       which are the ones built to recover from that.
  1. direct          - everyone flies a straight line at once. Optimal when it certifies.
  2. CBS+ portfolio  - conflict_based_search at several grid resolutions with a short budget
                       each, first with extra clearance, then with the plain clearance.
  3. CBS+ deep       - two resolutions with a longer budget.
  4. prioritized     - one drone at a time around the others, many priority orders, keeping the
                       solution with the smallest start delay.
  5. v4 strict, then v4 adaptive - unchanged.

  A grid solution is not flown as-is: grid_solution_to_routes() simplifies it, emits quintic
  PiecewisePath references (the shape the controller is tuned for), certifies them, and then
  removes every waypoint whose removal still certifies.
"""
from __future__ import annotations

import random
import time
from dataclasses import replace

import numpy as np

from .conflict_based_search import (SAME_POINT_TOL_M, GridSolution, SearchFailed,
                                    conflict_based_search, lockstep_positions)
from .models import PlannerConfig
from .paths import (PiecewisePath, paths_clear_over_time, plan_transition,
                    plan_transition_adaptive, spatial_astar, valid_pair)

# Routes are emitted at no more than this fraction of velocity_max / accel_max. A plan that is
# merely feasible at the limit leaves the tracking controller no headroom to catch up after noise.
# This never relaxes a separation requirement: certification still uses the real configuration.
REFERENCE_SPEED_FRACTION = 0.8
# The goal formation must stay feasible when planning with extra clearance: neighbouring slots are
# nominal_spacing apart, so the inflated clearance is capped this far below it.
CLEARANCE_CAP_BELOW_SPACING_M = 0.02
# Total wall-clock time the ladder may spend before conceding to the v4 planners.
DEFAULT_WALL_BUDGET_S = 9.0
# CBS+ either solves a resolution quickly or thrashes, and which resolution works is not monotonic,
# so many resolutions get a short budget each (multipliers of cfg.grid_step_m, most useful first).
PORTFOLIO_GRID_MULTIPLIERS = (1.0, 0.6, 0.5, 0.3, 0.4, 0.75, 0.45, 0.35, 0.25)
PORTFOLIO_BUDGET_S = 0.35
PORTFOLIO_MAX_NODES = 4000
DEEP_GRID_MULTIPLIERS = (0.6, 0.3)
DEEP_BUDGET_S = 1.0
DEEP_MAX_NODES = 20000
# Waypoints closer together than this fraction of a grid step are merged (see simplify_route).
MIN_SEGMENT_GRID_FRACTION = 0.6
# Prioritized tier: number of random priority orders, and how many successes to compare.
RANDOM_PRIORITY_ORDERS = 80
PRIORITY_ORDER_SEED = 17
PRIORITIZED_SUCCESSES_TO_COMPARE = 6
# A drone counts as "boxed in" by neighbours within this many planning clearances.
CONGESTION_RADIUS_CLEARANCES = 2.2
# Below this remaining budget a tier is not started.
MIN_TIER_BUDGET_S = 0.05


# ----------------------------------------------------------------------------------------------
# Configurations derived from the mission configuration
# ----------------------------------------------------------------------------------------------
def acquisition_speed_limits(cfg: PlannerConfig) -> tuple[float, float]:
    """(velocity, acceleration) limits that paths.segment_duration applies to acquisition routes."""
    return (cfg.acquisition_velocity_max or cfg.velocity_max,
            cfg.acquisition_accel_max or cfg.accel_max)


def reference_config(cfg: PlannerConfig) -> PlannerConfig:
    """Configuration used to TIME the emitted routes (never to certify them).

    The acquisition envelope is capped at REFERENCE_SPEED_FRACTION of the hard limits. A mission
    that already asks for a slower acquisition keeps its own, more conservative, envelope.
    """
    velocity, accel = acquisition_speed_limits(cfg)
    return replace(cfg,
                   acquisition_velocity_max=min(velocity, REFERENCE_SPEED_FRACTION * cfg.velocity_max),
                   acquisition_accel_max=min(accel, REFERENCE_SPEED_FRACTION * cfg.accel_max))


def margin_config(cfg: PlannerConfig) -> PlannerConfig:
    """Configuration with the planning clearance raised above the runtime safety layer's band.

    AcquisitionSafety intervenes on any pair that is closing while within its own required
    distance plus safety_early_margin_m. A plan that only just satisfies planning_clearance_m rides
    inside that band, and because these tiers move every drone at once there are many closing
    pairs at once. Planning with the early margin added keeps the plan out of the band.
    """
    wanted = cfg.planning_clearance_m + max(0.0, cfg.safety_early_margin_m)
    cap = max(cfg.planning_clearance_m, cfg.nominal_spacing - CLEARANCE_CAP_BELOW_SPACING_M)
    return replace(cfg, planning_clearance_m=float(min(wanted, cap)))


# ----------------------------------------------------------------------------------------------
# Certification and plan quality
# ----------------------------------------------------------------------------------------------
def all_pairs_clear(routes: dict, cfg: PlannerConfig) -> bool:
    """True if every pair of routes passes the continuous-time separation certificate."""
    ids = list(routes)
    return all(paths_clear_over_time(routes[a], routes[b], cfg)
               for i, a in enumerate(ids) for b in ids[:i])


def clear_of_others(drone: str, route, routes: dict, cfg: PlannerConfig) -> bool:
    """True if `route` (a candidate for `drone`) is clear of every other drone's route."""
    return all(paths_clear_over_time(route, other_route, cfg)
               for other, other_route in routes.items() if other != drone)


def plan_quality(routes: dict) -> tuple[float, float]:
    """Sort key, smaller is better: (time the last drone arrives, latest departure)."""
    return (round(max(route.finish for route in routes.values()), 3),
            round(max(route.start_time for route in routes.values()), 3))


# ----------------------------------------------------------------------------------------------
# Tier 1: everyone flies straight, at once
# ----------------------------------------------------------------------------------------------
def plan_direct(starts: dict, goals: dict, certify_cfg: PlannerConfig,
                timing_cfg: PlannerConfig) -> dict:
    """Straight simultaneous routes, or SearchFailed if any pair would come too close."""
    routes = {drone: PiecewisePath([starts[drone], goals[drone]], timing_cfg) for drone in starts}
    if not all_pairs_clear(routes, certify_cfg):
        raise SearchFailed('direct: straight simultaneous routes are not clear')
    return routes


# ----------------------------------------------------------------------------------------------
# Tiers 2-3: CBS+ grid solution -> smooth certified routes
# ----------------------------------------------------------------------------------------------
def simplify_route(points: list, min_segment_m: float = 0.0) -> list:
    """Remove repeated, collinear and too-close interior points; the endpoints are always kept.

    `min_segment_m` matters because a quintic segment of near-zero length is flown in near-zero
    time, which makes the reference jump further than the controller can follow in one tick.
    """
    distinct = [points[0]]
    for point in points[1:]:
        if float(np.linalg.norm(point - distinct[-1])) > SAME_POINT_TOL_M:
            distinct.append(point)
    if len(distinct) <= 2:
        return distinct

    kept = [distinct[0]]
    for index in range(1, len(distinct) - 1):
        incoming = distinct[index] - kept[-1]
        outgoing = distinct[index + 1] - distinct[index]
        incoming_len = float(np.linalg.norm(incoming))
        outgoing_len = float(np.linalg.norm(outgoing))
        collinear = (incoming_len > SAME_POINT_TOL_M and outgoing_len > SAME_POINT_TOL_M
                     and float(np.dot(incoming / incoming_len, outgoing / outgoing_len)) > 1 - 1e-6)
        too_short = 0.0 < incoming_len < min_segment_m
        if not collinear and not too_short:
            kept.append(distinct[index])

    goal = distinct[-1]
    hairline_final_segment = (len(kept) > 1 and min_segment_m > 0.0
                              and float(np.linalg.norm(goal - kept[-1])) < min_segment_m)
    if hairline_final_segment:
        kept[-1] = goal                   # move the last interior point onto the goal
    else:
        kept.append(goal)
    return kept


def remove_redundant_waypoints(routes: dict, timing_cfg: PlannerConfig,
                               certify_cfg: PlannerConfig) -> dict:
    """Delete interior waypoints one at a time, keeping a deletion only while everything certifies.

    A grid route turns a straight move into a staircase and every waypoint costs an ease-in and
    ease-out. Each accepted deletion is re-certified against every other route, so this can make
    the plan faster but never less safe; a detour that is really needed fails the check and stays.
    """
    routes = dict(routes)
    for drone in routes:
        waypoints = list(routes[drone].waypoints)
        shortened = True
        while shortened and len(waypoints) > 2:
            shortened = False
            for index in range(1, len(waypoints) - 1):
                trial_waypoints = waypoints[:index] + waypoints[index + 1:]
                trial = PiecewisePath(trial_waypoints, timing_cfg,
                                      start_time=routes[drone].start_time)
                if clear_of_others(drone, trial, routes, certify_cfg):
                    routes[drone] = trial
                    waypoints = trial_waypoints
                    shortened = True
                    break
    return routes


def grid_solution_to_routes(solution: GridSolution, starts: dict, goals: dict,
                            certify_cfg: PlannerConfig, timing_cfg: PlannerConfig) -> dict:
    """Turn a discrete CBS+ solution into certified quintic routes (raises SearchFailed if not).

    A drone's leading wait becomes its route's start_time, so the departure order the search
    chose is kept. Re-timing with quintic segments means the discrete proof does not carry over
    automatically, hence the explicit certification here.
    """
    ids = list(starts)
    positions, _ = lockstep_positions(solution.cell_routes, starts, goals, ids,
                                      solution.grid_origin, solution.grid_step_m)
    routes = {}
    for drone in ids:
        points = positions[drone]
        waiting_steps = 0
        while (waiting_steps + 1 < len(points) and float(np.linalg.norm(
                points[waiting_steps + 1] - points[waiting_steps])) < SAME_POINT_TOL_M):
            waiting_steps += 1
        waypoints = simplify_route(points[waiting_steps:],
                                   MIN_SEGMENT_GRID_FRACTION * solution.grid_step_m)
        if len(waypoints) < 2:
            waypoints = [waypoints[0], waypoints[0].copy()]
        routes[drone] = PiecewisePath(waypoints, timing_cfg,
                                      start_time=float(waiting_steps * solution.time_step_s))
    if not all_pairs_clear(routes, certify_cfg):
        raise SearchFailed('CBS+: continuous-time certificate failed')
    return remove_redundant_waypoints(routes, timing_cfg, certify_cfg)


def plan_with_cbs(starts: dict, goals: dict, certify_cfg: PlannerConfig,
                  timing_cfg: PlannerConfig, grid_step_m: float, max_nodes: int,
                  max_wall_s: float) -> dict:
    """One CBS+ attempt at one grid resolution, returned as certified routes."""
    cruise_speed, _ = acquisition_speed_limits(timing_cfg)
    solution = conflict_based_search(starts, goals, certify_cfg, cruise_speed_m_s=cruise_speed,
                                     grid_step_m=grid_step_m, max_nodes=max_nodes,
                                     max_wall_s=max_wall_s)
    return grid_solution_to_routes(solution, starts, goals, certify_cfg, timing_cfg)


# ----------------------------------------------------------------------------------------------
# Tier 4: prioritized planning over many priority orders
# ----------------------------------------------------------------------------------------------
def candidate_start_times(scheduled: dict) -> list:
    """Departure times worth trying for the next drone, earliest first."""
    last_finish = max((route.finish for route in scheduled.values()), default=0.0)
    times = {0.0, last_finish + 0.3}
    for route in scheduled.values():
        for moment in (route.start_time, route.start_time + 0.75, route.finish - 1.0,
                       route.finish, route.finish + 0.3):
            if moment >= 0:
                times.add(round(moment, 2))
    return sorted(times)


def plan_prioritized(starts: dict, goals: dict, cfg: PlannerConfig, priority_order: list) -> dict:
    """Route drones one by one in `priority_order`, each around the others' resting positions,
    then give each the earliest departure that is clear of everything already scheduled."""
    geometric = {}
    for rank, drone in enumerate(priority_order):
        resting_others = ([goals[d] for d in priority_order[:rank]]
                          + [starts[d] for d in priority_order[rank + 1:]])
        waypoints = spatial_astar(starts[drone], goals[drone], resting_others, cfg)
        if waypoints is None:
            raise SearchFailed(f'prioritized: no geometric route for {drone}')
        geometric[drone] = PiecewisePath(waypoints, cfg)

    scheduled = {}
    for drone in priority_order:
        route = geometric[drone]
        for start_time in candidate_start_times(scheduled):
            route.start_time = float(start_time)
            if clear_of_others(drone, route, scheduled, cfg):
                break
        else:
            raise SearchFailed('prioritized: no safe departure time')
        scheduled[drone] = route

    if not all_pairs_clear(scheduled, cfg):
        raise SearchFailed('prioritized: final certificate failed')
    return scheduled


def priority_orders(starts: dict, goals: dict, cfg: PlannerConfig) -> list:
    """Priority orders to try: v4's three, then least/most boxed-in first, then random shuffles."""
    ids = list(starts)
    travel = {d: float(np.linalg.norm(goals[d] - starts[d])) for d in ids}
    congestion_radius = CONGESTION_RADIUS_CLEARANCES * cfg.planning_clearance_m
    neighbours = {d: sum(1 for other in ids if other != d
                         and float(np.linalg.norm(starts[other] - starts[d])) < congestion_radius)
                  for d in ids}
    orders = [sorted(ids, key=lambda d: -travel[d]),
              sorted(ids, key=lambda d: travel[d]),
              list(ids),
              sorted(ids, key=lambda d: neighbours[d]),
              sorted(ids, key=lambda d: -neighbours[d]),
              sorted(ids, key=lambda d: (neighbours[d], -travel[d]))]
    rng = random.Random(PRIORITY_ORDER_SEED)
    for _ in range(RANDOM_PRIORITY_ORDERS):
        shuffled = list(ids)
        rng.shuffle(shuffled)
        orders.append(shuffled)
    return orders


def plan_prioritized_best_order(starts: dict, goals: dict, cfg: PlannerConfig, time_left):
    """Best plan (smallest start delay, then earliest finish) over several priority orders."""
    best_routes = None
    best_key = None
    successes = 0
    for order in priority_orders(starts, goals, cfg):
        if time_left() <= MIN_TIER_BUDGET_S or successes >= PRIORITIZED_SUCCESSES_TO_COMPARE:
            break
        try:
            routes = plan_prioritized(dict(starts), dict(goals), cfg, order)
        except ValueError:
            continue
        successes += 1
        finish, latest_departure = plan_quality(routes)
        key = (latest_departure, finish)
        if best_key is None or key < best_key:
            best_key, best_routes = key, routes
    if best_routes is None:
        raise SearchFailed('prioritized: no priority order produced a safe plan')
    return best_routes


# ----------------------------------------------------------------------------------------------
# The ladder
# ----------------------------------------------------------------------------------------------
def is_degraded_input(starts: dict, goals: dict, cfg: PlannerConfig) -> bool:
    """True if a drone is outside the arena or two drones already violate the planning clearance.

    That happens in real flight (noisy estimates, mid-transition replans). v4's adaptive planner
    is the one designed to recover from it, so such input is not given to the new tiers.
    """
    ids = list(starts)
    for index, drone in enumerate(ids):
        if not cfg.inside(starts[drone]) or not cfg.inside(goals[drone]):
            return True
        if any(not valid_pair(starts[drone], starts[other], cfg) for other in ids[:index]):
            return True
    return False


def plan_with_v4_chain(starts: dict, goals: dict, cfg: PlannerConfig, label: str = ''):
    """The original v4 behaviour: strict planner, then the adaptive one. Returns (routes, tier)."""
    try:
        return plan_transition(dict(starts), dict(goals), cfg), f'v4_strict{label}'
    except ValueError:
        pass
    return plan_transition_adaptive(dict(starts), dict(goals), cfg), f'v4_adaptive{label}'


def plan_acquisition_with_tier(starts: dict, goals: dict, cfg: PlannerConfig,
                               wall_budget_s: float = DEFAULT_WALL_BUDGET_S):
    """Plan certified routes to the slots. Returns (routes, name of the tier that produced them).

    Raises ValueError only if every tier, including both v4 planners, fails.
    """
    if set(starts) != set(goals):
        raise ValueError('Start and goal ID sets differ')
    if is_degraded_input(starts, goals, cfg):
        return plan_with_v4_chain(starts, goals, cfg, '(degraded_input)')

    started = time.perf_counter()

    def time_left():
        return wall_budget_s - (time.perf_counter() - started)

    timing_cfg = reference_config(cfg)
    # Each clearance level: first with extra margin (stays out of the runtime safety band), then
    # the plain clearance (which solves layouts the margin makes infeasible).
    clearance_levels = (('margin', margin_config(cfg)), ('plain', cfg))

    for level, certify_cfg in clearance_levels:
        try:
            return plan_direct(starts, goals, certify_cfg, timing_cfg), f'direct[{level}]'
        except ValueError:
            pass
        for multiplier in PORTFOLIO_GRID_MULTIPLIERS:
            if time_left() <= MIN_TIER_BUDGET_S:
                break
            try:
                routes = plan_with_cbs(starts, goals, certify_cfg, timing_cfg,
                                       cfg.grid_step_m * multiplier, PORTFOLIO_MAX_NODES,
                                       min(PORTFOLIO_BUDGET_S, time_left()))
                return routes, f'cbs[{level}]@{multiplier:g}x'
            except ValueError:
                pass

    for multiplier in DEEP_GRID_MULTIPLIERS:
        if time_left() <= DEEP_BUDGET_S / 2:
            break
        try:
            routes = plan_with_cbs(starts, goals, clearance_levels[0][1], timing_cfg,
                                   cfg.grid_step_m * multiplier, DEEP_MAX_NODES,
                                   min(DEEP_BUDGET_S, time_left()))
            return routes, f'cbs_deep[margin]@{multiplier:g}x'
        except ValueError:
            pass

    try:
        return plan_prioritized_best_order(starts, goals, cfg, time_left), 'prioritized'
    except ValueError:
        pass
    return plan_with_v4_chain(starts, goals, cfg)


def plan_acquisition(starts: dict, goals: dict, cfg: PlannerConfig,
                     wall_budget_s: float = DEFAULT_WALL_BUDGET_S) -> dict:
    """Drop-in replacement for `plan_transition` followed by `plan_transition_adaptive`."""
    routes, _ = plan_acquisition_with_tier(starts, goals, cfg, wall_budget_s)
    return routes
