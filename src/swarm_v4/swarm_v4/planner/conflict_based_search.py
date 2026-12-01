"""Conflict-Based Search (CBS+) for several drones on a shared time-expanded grid.

WHAT THIS FILE DOES:
  Finds one grid route per drone such that no two drones are ever closer than the planner's
  required separation, with every drone allowed to move at the same time. It only produces the
  DISCRETE solution (cells and time steps); acquisition_planner.py turns that into smooth quintic
  references and re-proves safety in continuous time before anything is flown.

HOW IT WORKS:
  1. Low level (find_single_agent_route): A* over (cell, time step) for ONE drone. It may move to
     any of the 8 neighbours or wait, and must respect the constraints handed down to it.
  2. Conflict scan (scan_conflicts): walks all routes in lockstep and reports the first conflict
     (same cell, swapped cells, or simply too close) plus how many conflicts exist in total.
  3. High level (conflict_based_search): best-first search over sets of constraints. A conflict
     between two drones is resolved by branching: forbid it for one drone, or for the other.
     Three standard refinements keep that tree small on a crowded arena:
       - nodes are ordered by (total route length, number of conflicts);
       - ICBS "bypass": a child with equal cost and fewer conflicts replaces its parent without
         committing the new constraint, which stops one stubborn pair consuming the whole budget;
       - "disc" constraints: a too-close conflict forbids the whole disc around the other drone,
         not one cell at a time.

  The required separation mirrors paths.paths_clear_over_time term for term, so a solution found
  here is one the continuous-time certificate is likely to accept.
"""
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass

import numpy as np

from .models import PlannerConfig

# The eight neighbours plus "stay where you are".
GRID_MOVES = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
# Waiting is cheaper than moving, but not free, so a drone does not loiter without a reason.
WAIT_STEP_COST = 0.25
# A single drone's route may not be longer than this many time steps.
MAX_ROUTE_TIME_INDEX = 400
# Counting conflicts is only used to rank search nodes; stop counting beyond this.
CONFLICT_COUNT_CAP = 256
# Two points closer than this are treated as the same point (metres).
SAME_POINT_TOL_M = 1e-9


class SearchFailed(ValueError):
    """The search could not produce a conflict-free grid solution within its budget."""


@dataclass(frozen=True)
class GridConstraint:
    """Something one agent must not do at one time step.

    vertex : `is_edge` False and `radius` None  -> may not be in `cell`
    edge   : `is_edge` True                     -> may not move between `cell` and `other_cell`
    disc   : `radius` set                       -> may not be within `radius` of `region_center`
    """
    agent: str
    cell: tuple
    time_index: int
    is_edge: bool = False
    other_cell: tuple | None = None
    radius: float | None = None
    region_center: tuple | None = None


@dataclass(frozen=True)
class Conflict:
    """Two agents violating separation at `time_index`. kind is 'vertex', 'edge' or 'proximity'."""
    kind: str
    first_agent: str
    second_agent: str
    time_index: int
    cell: tuple | None = None
    other_cell: tuple | None = None
    required_radius_m: float | None = None


@dataclass
class GridSolution:
    """Conflict-free discrete result: for each drone a list of (cell, time_index)."""
    cell_routes: dict
    grid_origin: np.ndarray
    grid_step_m: float
    time_step_s: float
    expanded_nodes: int = 0
    bypasses: int = 0


# ----------------------------------------------------------------------------------------------
# Grid geometry
# ----------------------------------------------------------------------------------------------
def planning_grid(cfg: PlannerConfig, grid_step_m: float | None = None):
    """Return (step, origin). The grid lies in the hover plane, inset by the boundary margin."""
    step = float(cfg.grid_step_m if grid_step_m is None else grid_step_m)
    origin = np.array([cfg.x_min + cfg.xy_margin(),
                       cfg.y_min + cfg.xy_margin(),
                       cfg.hover_z])
    return step, origin


def cell_of_point(point, origin, step) -> tuple:
    """Nearest grid cell (ix, iy) to a world point."""
    return tuple(np.rint((np.asarray(point) - origin)[:2] / step).astype(int))


def cell_centre(cell, origin, step) -> np.ndarray:
    """World position of the centre of a grid cell (at hover height)."""
    return np.array([origin[0] + cell[0] * step, origin[1] + cell[1] * step, origin[2]])


def required_separation(relative_speed: float, cfg: PlannerConfig) -> float:
    """Separation the continuous-time certificate demands at a given relative speed.

    Identical to paths.paths_clear_over_time:
        planning_clearance_m + (relative speed + accel_max * h) * h / 2,   h = path_validation_dt_s
    It is deliberately speed dependent. A flat padded radius would make the goal formation itself
    look like a permanent conflict (slots are only nominal_spacing apart) and the search would
    never finish.
    """
    h = cfg.path_validation_dt_s
    return cfg.planning_clearance_m + (float(relative_speed) + cfg.accel_max * h) * h / 2.0


def lockstep_positions(cell_routes, starts, goals, ids, origin, step):
    """World positions of every drone at every shared time step, as they will really be flown.

    Interior points are cell centres. While a drone is still in its START cell it is at its exact
    start position, and once it has reached its GOAL cell for good it is at its exact goal. Using
    the true endpoints (not the cell centres) keeps the conflict scan and the emitted trajectory in
    agreement, and keeps a leading wait a genuine wait instead of a small hop to the cell centre.

    Returns (positions, step_count); every list in `positions` has exactly `step_count` entries.
    """
    positions = {}
    for drone in ids:
        cells = [cell for cell, _ in cell_routes[drone]]
        start = np.asarray(starts[drone], dtype=float)
        goal = np.asarray(goals[drone], dtype=float)
        points = [cell_centre(cell, origin, step) for cell in cells]

        leading = 0                       # steps spent waiting in the start cell
        while leading < len(cells) and cells[leading] == cells[0]:
            points[leading] = start.copy()
            leading += 1
        arrival = len(cells) - 1          # first step of the final stay in the goal cell
        while arrival > 0 and cells[arrival - 1] == cells[-1]:
            arrival -= 1
        if arrival >= leading:
            for index in range(arrival, len(cells)):
                points[index] = goal.copy()
        else:
            # Start and goal share one cell: the route never leaves it, so add the real move.
            points.append(goal.copy())
        positions[drone] = points

    step_count = max(len(points) for points in positions.values())
    for points in positions.values():
        while len(points) < step_count:
            points.append(points[-1].copy())
    return positions, step_count


# ----------------------------------------------------------------------------------------------
# Low level: one drone, A* in (cell, time)
# ----------------------------------------------------------------------------------------------
def find_single_agent_route(agent, start_cell, goal_cell, constraints, cfg, origin, step,
                            max_time_index=MAX_ROUTE_TIME_INDEX):
    """Shortest (cell, time_index) route for one agent that obeys its constraints, or None."""
    own = [c for c in constraints if c.agent == agent]
    blocked_vertices = {(c.cell, c.time_index) for c in own if not c.is_edge and c.radius is None}
    blocked_edges = {(c.cell, c.other_cell, c.time_index) for c in own if c.is_edge}
    discs_at_time = {}
    for constraint in own:
        if constraint.radius is not None:
            discs_at_time.setdefault(constraint.time_index, []).append(
                (np.asarray(constraint.region_center), constraint.radius))

    def inside_arena(cell):
        return cfg.inside(cell_centre(cell, origin, step))     # x/y xy_margin(), z boundary_margin (2026-12-01)

    def inside_forbidden_disc(cell, time_index):
        discs = discs_at_time.get(time_index)
        if not discs:
            return False
        point = cell_centre(cell, origin, step)
        return any(float(np.linalg.norm(point - centre)) < radius for centre, radius in discs)

    def distance_to_goal(cell):
        return math.hypot(cell[0] - goal_cell[0], cell[1] - goal_cell[1])

    # The agent may only stop at the goal after the last moment the goal is forbidden to it.
    goal_point = cell_centre(goal_cell, origin, step)
    goal_forbidden_times = [t for cell, t in blocked_vertices if cell == goal_cell]
    goal_forbidden_times += [
        t for t, discs in discs_at_time.items()
        if any(float(np.linalg.norm(goal_point - centre)) < radius for centre, radius in discs)]
    earliest_stop_time = max(goal_forbidden_times, default=-1)

    start_node = (start_cell, 0)
    open_heap = [(distance_to_goal(start_cell), 0.0, start_node)]
    came_from = {}
    best_cost = {start_node: 0.0}
    while open_heap:
        _, cost, node = heapq.heappop(open_heap)
        cell, time_index = node
        if cost > best_cost.get(node, math.inf) + 1e-9:
            continue                      # a cheaper way to this node was found meanwhile
        if cell == goal_cell and time_index >= earliest_stop_time:
            route = [node]
            while route[-1] in came_from:
                route.append(came_from[route[-1]])
            route.reverse()
            return route
        if time_index > max_time_index:
            continue
        next_time = time_index + 1
        for dx, dy in GRID_MOVES:
            next_cell = (cell[0] + dx, cell[1] + dy)
            if not inside_arena(next_cell):
                continue
            if (next_cell, next_time) in blocked_vertices:
                continue
            if inside_forbidden_disc(next_cell, next_time):
                continue
            if ((cell, next_cell, next_time) in blocked_edges
                    or (next_cell, cell, next_time) in blocked_edges):
                continue
            move_cost = math.hypot(dx, dy) if (dx, dy) != (0, 0) else WAIT_STEP_COST
            next_cost = cost + move_cost
            next_node = (next_cell, next_time)
            if next_cost + 1e-9 < best_cost.get(next_node, math.inf):
                best_cost[next_node] = next_cost
                came_from[next_node] = node
                heapq.heappush(open_heap,
                               (next_cost + distance_to_goal(next_cell), next_cost, next_node))
    return None


# ----------------------------------------------------------------------------------------------
# Conflict detection
# ----------------------------------------------------------------------------------------------
def _cell_at(route, time_index):
    """Cell of a route at a time step; the drone stays in its last cell after arriving."""
    return route[min(time_index, len(route) - 1)][0]


def scan_conflicts(cell_routes, ids, cfg, origin, step, time_step_s, starts, goals):
    """Walk all routes in lockstep. Returns (first conflict or None, number of conflicts)."""
    positions, step_count = lockstep_positions(cell_routes, starts, goals, ids, origin, step)
    cells = {d: [_cell_at(cell_routes[d], t) for t in range(step_count)] for d in ids}
    zero = np.zeros(3)
    # velocity_in[t] is the velocity on the segment arriving at step t, velocity_out[t] leaving it.
    velocity_in = {d: [zero] + [(positions[d][t] - positions[d][t - 1]) / time_step_s
                                for t in range(1, step_count)] for d in ids}
    velocity_out = {d: velocity_in[d][1:] + [zero] for d in ids}

    first_conflict = None
    conflict_count = 0

    def record(conflict):
        nonlocal first_conflict, conflict_count
        conflict_count += 1
        if first_conflict is None:
            first_conflict = conflict

    for t in range(step_count):
        # Vertex conflict: two drones in the same cell.
        occupant = {}
        for drone in ids:
            cell = cells[drone][t]
            if cell in occupant:
                record(Conflict('vertex', occupant[cell], drone, t, cell=cell))
            else:
                occupant[cell] = drone

        # Proximity at this instant. The radius uses the larger relative speed around step t.
        for i, drone in enumerate(ids):
            for other in ids[:i]:
                if cells[drone][t] == cells[other][t]:
                    continue              # already reported as a vertex conflict
                relative_speed = max(
                    float(np.linalg.norm(velocity_in[drone][t] - velocity_in[other][t])),
                    float(np.linalg.norm(velocity_out[drone][t] - velocity_out[other][t])))
                radius = required_separation(relative_speed, cfg)
                if float(np.linalg.norm(positions[drone][t] - positions[other][t])) < radius:
                    record(Conflict('proximity', other, drone, t, required_radius_m=radius))

        if t > 0:
            # Edge conflict: two drones swap cells during this step.
            edge_user = {}
            for drone in ids:
                edge = (cells[drone][t - 1], cells[drone][t])
                reverse = (edge[1], edge[0])
                if reverse in edge_user:
                    record(Conflict('edge', edge_user[reverse], drone, t,
                                    cell=edge[0], other_cell=edge[1]))
                else:
                    edge_user[edge] = drone

            # Closest approach DURING the step. Both drones move linearly, so the minimum
            # distance has a closed form.
            for i, drone in enumerate(ids):
                for other in ids[:i]:
                    offset_start = positions[drone][t - 1] - positions[other][t - 1]
                    offset_change = (positions[drone][t] - positions[other][t]) - offset_start
                    change_sq = float(np.dot(offset_change, offset_change))
                    fraction = (0.0 if change_sq < 1e-12 else float(
                        np.clip(-np.dot(offset_start, offset_change) / change_sq, 0.0, 1.0)))
                    relative_speed = float(
                        np.linalg.norm(velocity_in[drone][t] - velocity_in[other][t]))
                    radius = required_separation(relative_speed, cfg)
                    if float(np.linalg.norm(offset_start + fraction * offset_change)) < radius:
                        record(Conflict('proximity', other, drone, t, required_radius_m=radius))

        if conflict_count >= CONFLICT_COUNT_CAP:
            break
    return first_conflict, conflict_count


def constraints_resolving(conflict: Conflict, cell_routes, origin, step):
    """The two alternative constraints (one per agent) that each remove `conflict`."""
    a, b, t = conflict.first_agent, conflict.second_agent, conflict.time_index
    if conflict.kind == 'vertex':
        return [(a, GridConstraint(a, conflict.cell, t)),
                (b, GridConstraint(b, conflict.cell, t))]
    if conflict.kind == 'edge':
        # `cell -> other_cell` is the second agent's move; the first agent made the reverse move.
        return [(a, GridConstraint(a, conflict.other_cell, t, True, conflict.cell)),
                (b, GridConstraint(b, conflict.cell, t, True, conflict.other_cell))]
    cell_a = _cell_at(cell_routes[a], t)
    cell_b = _cell_at(cell_routes[b], t)
    point_a = tuple(cell_centre(cell_a, origin, step))
    point_b = tuple(cell_centre(cell_b, origin, step))
    radius = float(conflict.required_radius_m)
    return [(a, GridConstraint(a, cell_a, t, radius=radius, region_center=point_b)),
            (b, GridConstraint(b, cell_b, t, radius=radius, region_center=point_a))]


# ----------------------------------------------------------------------------------------------
# High level
# ----------------------------------------------------------------------------------------------
def lockstep_time_step(starts, goals, start_cells, goal_cells, ids, origin, step,
                       cruise_speed_m_s: float) -> float:
    """Duration of one grid step, shared by every drone.

    It must cover the LONGEST segment a drone can fly in one step: a diagonal move, plus the
    offset between a true start/goal and its cell centre (the first and last segments run from
    the real endpoint to a cell centre, so they can be longer than a diagonal).
    """
    endpoint_offset = 0.0
    for drone in ids:
        endpoint_offset = max(
            endpoint_offset,
            float(np.linalg.norm(np.asarray(starts[drone], dtype=float)
                                 - cell_centre(start_cells[drone], origin, step))),
            float(np.linalg.norm(np.asarray(goals[drone], dtype=float)
                                 - cell_centre(goal_cells[drone], origin, step))))
    return (step * math.sqrt(2) + endpoint_offset) / cruise_speed_m_s


def conflict_based_search(starts: dict, goals: dict, cfg: PlannerConfig, *,
                          cruise_speed_m_s: float, grid_step_m: float | None = None,
                          max_nodes: int = 4000, max_wall_s: float = 3.0) -> GridSolution:
    """Search for a conflict-free grid solution. Raises SearchFailed if none is found in budget.

    cruise_speed_m_s : speed assumed for one grid step. It sets the lockstep time step and thereby
                       the relative speeds the separation rule sees.
    """
    deadline = time.perf_counter() + max_wall_s
    ids = list(starts)
    step, origin = planning_grid(cfg, grid_step_m)
    start_cells = {d: cell_of_point(starts[d], origin, step) for d in ids}
    goal_cells = {d: cell_of_point(goals[d], origin, step) for d in ids}
    if (len(set(start_cells.values())) != len(ids)
            or len(set(goal_cells.values())) != len(ids)):
        raise SearchFailed('CBS+: grid too coarse to separate starts/goals')

    time_step_s = lockstep_time_step(starts, goals, start_cells, goal_cells, ids, origin, step,
                                     cruise_speed_m_s)

    def total_cost(routes):
        return sum(len(route) for route in routes.values())

    def count_conflicts(routes):
        return scan_conflicts(routes, ids, cfg, origin, step, time_step_s, starts, goals)

    root_routes = {}
    for drone in ids:
        route = find_single_agent_route(drone, start_cells[drone], goal_cells[drone], [],
                                        cfg, origin, step)
        if route is None:
            raise SearchFailed(f'CBS+: no low-level route for {drone}')
        root_routes[drone] = route

    # Heap entries: (cost, conflicts, insertion order, constraints, routes).
    insertion = 0
    open_heap = [(total_cost(root_routes), count_conflicts(root_routes)[1], insertion, [],
                  root_routes)]
    expanded = 0
    bypasses = 0
    while open_heap:
        if time.perf_counter() > deadline:
            raise SearchFailed(f'CBS+: wall-clock budget ({max_wall_s}s) exhausted')
        if expanded > max_nodes:
            raise SearchFailed('CBS+: high-level node budget exhausted')
        node_cost, _, _, constraints, routes = heapq.heappop(open_heap)
        expanded += 1

        conflict, conflict_count = count_conflicts(routes)
        if conflict is None:
            return GridSolution(routes, origin, step, time_step_s, expanded, bypasses)

        children = []
        bypass = None
        for agent, constraint in constraints_resolving(conflict, routes, origin, step):
            child_constraints = constraints + [constraint]
            new_route = find_single_agent_route(agent, start_cells[agent], goal_cells[agent],
                                                child_constraints, cfg, origin, step)
            if new_route is None:
                continue
            child_routes = dict(routes)
            child_routes[agent] = new_route
            child_cost = total_cost(child_routes)
            child_conflicts = count_conflicts(child_routes)[1]
            if child_cost == node_cost and child_conflicts < conflict_count:
                # ICBS bypass: same cost, strictly fewer conflicts. Keep the better routes
                # WITHOUT committing the constraint.
                bypass = (child_cost, child_conflicts, constraints, child_routes)
                bypasses += 1
                break
            children.append((child_cost, child_conflicts, child_constraints, child_routes))

        for cost, conflicts, node_constraints, node_routes in ([bypass] if bypass else children):
            insertion += 1
            heapq.heappush(open_heap, (cost, conflicts, insertion, node_constraints, node_routes))

    raise SearchFailed('CBS+: search space exhausted with no conflict-free solution')
