"""Conservative one-moving-drone baseline and time-reserved quintic paths.

Spatial A* routes around drones at their stationary positions. Greedy temporal
packing then allows independent routes to overlap ONLY when validated. If
any route is infeasible, the entire transition is rejected; no setpoints issued.

WHAT THIS FILE DOES:
  Plans how each drone flies from where it is to its formation slot without hitting anyone: a
  geometric route around the other drones, smooth quintic motion along it, and a start-time schedule
  so routes that would cross are separated in time.

HOW IT WORKS:
  1. valid_pair / clear_segment: geometric safety tests (minimum 3-D distance AND the "downwash"
     cylinder under/over another drone) for a point pair or a whole straight segment.
  2. spatial_astar: finds a route avoiding stationary drones - first a direct line, then a visibility
     graph of detour points around each obstacle, finally a bounded grid A* as last resort.
  3. PiecewisePath: turns a waypoint list into a time-parameterised trajectory using quintic
     (zero start/end velocity and acceleration) segments; sample(t) returns position, velocity, accel.
  4. plan_transition: routes drones one at a time, then greedily picks the earliest start time for each
     route such that paths_clear_over_time() holds against all earlier routes. Rejects the whole plan
     if anything is infeasible - no partial setpoints are ever issued.
  5. plan_transition_adaptive: fallback for deadlocked layouts; moves reachable drones first and parks
     blockers at temporary staging points.
"""

from __future__ import annotations
import heapq
import math
from dataclasses import dataclass
import numpy as np
from .models import PlannerConfig


# True if two drone positions satisfy both the 3-D clearance and the downwash-cylinder rule.
def valid_pair(a, b, cfg: PlannerConfig, clearance: float | None = None, downwash_extra: float = 0.0) -> bool:
    dx = float(a[0] - b[0])
    dy = float(a[1] - b[1])
    dz = abs(float(a[2] - b[2]))
    dxy = math.hypot(dx, dy)
    safe = cfg.planning_clearance_m if clearance is None else clearance
    return math.hypot(dxy, dz) + 1e-9 >= safe and (
        dxy + 1e-9 >= cfg.downwash_xy_m + downwash_extra or dz + 1e-9 >= cfg.downwash_dz_m + downwash_extra
    )


# True if a straight flight segment stays clear of every stationary drone (3-D and downwash).
def clear_segment(a, b, stationary, cfg: PlannerConfig, clearance: float | None = None) -> bool:
    """Continuous straight-segment clearance from stationary drones.

    Check the closest point in 3-D and, independently, the closest horizontal
    point of the segment *restricted to the downwash vertical slab*. This
    handles a downwash violation missed by the old two-projection shortcut.
    Scalar arithmetic is intentional: A* calls this function very often.
    """
    if not cfg.inside(a) or not cfg.inside(b):
        return False
    ax, ay, az = map(float, a)
    dx = float(b[0]) - ax
    dy = float(b[1]) - ay
    dz = float(b[2]) - az
    norm = dx * dx + dy * dy + dz * dz
    normxy = dx * dx + dy * dy
    safe = cfg.planning_clearance_m if clearance is None else float(clearance)
    dwr = cfg.downwash_xy_m
    dwh = cfg.downwash_dz_m
    for p in stationary:
        px, py, pz = map(float, p)
        rx = ax - px
        ry = ay - py
        rz = az - pz
        q = max(0.0, min(1.0, -(rx * dx + ry * dy + rz * dz) / norm)) if norm > 1e-14 else 0.0
        if math.sqrt((rx + q * dx) ** 2 + (ry + q * dy) ** 2 + (rz + q * dz) ** 2) + 1e-9 < safe:
            return False
        if abs(dz) < 1e-14:
            if abs(rz) >= dwh - 1e-9:
                continue
            lo, hi = 0.0, 1.0
        else:
            t1 = (-dwh - rz) / dz
            t2 = (dwh - rz) / dz
            lo = max(0.0, min(t1, t2))
            hi = min(1.0, max(t1, t2))
            if lo > hi:
                continue
        q = max(lo, min(hi, -(rx * dx + ry * dy) / normxy)) if normxy > 1e-14 else lo
        if math.hypot(rx + q * dx, ry + q * dy) + 1e-9 < dwr:
            return False
    return True


# Shortest detour through ring points around obstacles (Dijkstra on a visibility graph).
def visibility_route(start, goal, stationary, cfg: PlannerConfig):
    """Efficient candidate detours in an obstacle visibility graph (3D segments)."""
    if abs(float(start[2] - goal[2])) > cfg.grid_step_m * 0.3:
        return None
    pts = [np.asarray(start, dtype=float), np.asarray(goal, dtype=float)]
    # Ring nodes around stationary drone footprints. Candidate radius is
    # larger than the required separation, providing polygonal clearance.
    radius = cfg.planning_clearance_m + 0.13
    for obs in stationary:
        for i in range(12):
            angle = 2 * math.pi * i / 12
            p = np.array([obs[0] + radius * math.cos(angle), obs[1] + radius * math.sin(angle), start[2]], dtype=float)
            if cfg.inside(p) and all(valid_pair(p, z, cfg) for z in stationary):
                pts.append(p)
    heap = [(0.0, 0)]
    dist = {0: 0.0}
    parent = {}
    done = set()
    while heap:
        cost, u = heapq.heappop(heap)
        if u in done:
            continue
        if u == 1:
            path = []
            while u in parent:
                path.append(pts[u])
                u = parent[u]
            path.append(pts[0])
            path.reverse()
            return path
        done.add(u)
        for v in range(len(pts)):
            if v == u or v in done:
                continue
            d = math.dist(pts[u], pts[v])
            nc = cost + d
            if nc >= dist.get(v, float('inf')):
                continue
            if clear_segment(pts[u], pts[v], stationary, cfg, cfg.planning_clearance_m + 0.022):
                dist[v] = nc
                parent[v] = u
                heapq.heappush(heap, (nc, v))
    return None


# Collision-free waypoint route: direct, then visibility graph, then bounded grid A*.
def spatial_astar(start, goal, stationary, cfg: PlannerConfig):
    start = np.asarray(start, dtype=float)
    goal = np.asarray(goal, dtype=float)
    if np.linalg.norm(start - goal) < 1e-9:
        return [start.copy(), goal.copy()]
    if clear_segment(start, goal, stationary, cfg, cfg.planning_clearance_m + 0.022):
        return [start.copy(), goal.copy()]
    fast = visibility_route(start, goal, stationary, cfg)
    if fast is not None:
        return fast

    # Fall back to a bounded 2D / 3D grid search; reject if exhausted.
    def search(axes):
        step = cfg.grid_step_m
        origin = np.array(
            [cfg.x_min + cfg.boundary_margin, cfg.y_min + cfg.boundary_margin, cfg.z_min + cfg.boundary_margin]
        )

        def to_grid(p):
            return tuple(np.rint((p - origin) / step).astype(int))

        def from_grid(k):
            return origin + step * np.asarray(k, dtype=float)

        s = to_grid(start)
        g = to_grid(goal)
        # preserve starting/ending real point; snapped cells must connect to them.
        offsets = (
            [(-1, 0, 0), (1, 0, 0), (0, -1, 0), (0, 1, 0), (-1, -1, 0), (-1, 1, 0), (1, -1, 0), (1, 1, 0)]
            if axes == 2
            else [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if (i, j, k) != (0, 0, 0)]
        )
        # 2D search on closest altitude to start, provided goal has the same altitude.
        if axes == 2 and abs(start[2] - goal[2]) > step * 0.25:
            return None
        if axes == 2:
            cz = round((start[2] - origin[2]) / step)
            s = (*s[:2], cz)
            g = (*g[:2], cz)
        queue = []
        seen_cost = {}
        parent = {}
        candidates = [s]
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                for k in (0,) if axes == 2 else (-1, 0, 1):
                    loc = (s[0] + i, s[1] + j, s[2] + k)
                    if cfg.inside(from_grid(loc)) and clear_segment(start, from_grid(loc), stationary, cfg):
                        candidates.append(loc)
        for c in candidates:
            p = from_grid(c)
            if not cfg.inside(p):
                continue
            if not clear_segment(start, p, stationary, cfg):
                continue
            cost = float(np.linalg.norm(start - p))
            seen_cost[c] = cost
            heapq.heappush(queue, (cost + float(np.linalg.norm(goal - p)), cost, c))
        count = 0
        while queue and count < cfg.max_astar_nodes:
            _, gc, node = heapq.heappop(queue)
            if gc > seen_cost.get(node, float('inf')) + 1e-9:
                continue
            count += 1
            p = from_grid(node)
            if clear_segment(p, goal, stationary, cfg):
                keys = [node]
                while keys[-1] in parent:
                    keys.append(parent[keys[-1]])
                keys.reverse()
                pts = [start.copy()] + [from_grid(v) for v in keys] + [goal.copy()]
                # Remove redundant points with line-of-sight shortcutting.
                cleaned = [pts[0]]
                i = 0
                while i < len(pts) - 1:
                    j = len(pts) - 1
                    while j > i + 1 and not clear_segment(pts[i], pts[j], stationary, cfg):
                        j -= 1
                    cleaned.append(pts[j])
                    i = j
                return cleaned
            for delta in offsets:
                nxt = tuple(node[j] + delta[j] for j in range(3))
                npnt = from_grid(nxt)
                if not cfg.inside(npnt) or not clear_segment(p, npnt, stationary, cfg):
                    continue
                cost = gc + float(np.linalg.norm(npnt - p))
                if cost + 1e-9 < seen_cost.get(nxt, float('inf')):
                    parent[nxt] = node
                    seen_cost[nxt] = cost
                    heapq.heappush(queue, (cost + float(np.linalg.norm(npnt - goal)), cost, nxt))
        return None

    return search(2) or search(3)


# Minimum-jerk blend s(t) (and its 1st/2nd derivatives): zero velocity/accel at both ends.
def quintic(s):
    s = np.clip(s, 0, 1)
    return 10 * s**3 - 15 * s**4 + 6 * s**5, 30 * s**2 - 60 * s**3 + 30 * s**4, 60 * s - 180 * s**2 + 120 * s**3


# Time needed for a segment, limited by the velocity and acceleration caps.
def segment_duration(distance, cfg: PlannerConfig):
    # Quintic maximum |s'|=1.875, max |s''| ~=5.7735.
    vmax = cfg.acquisition_velocity_max or cfg.velocity_max
    amax = cfg.acquisition_accel_max or cfg.accel_max
    return max(0.65, 1.875 * distance / vmax, math.sqrt(5.774 * distance / (0.60 * amax)))


@dataclass
class PiecewisePath:
    waypoints: list
    cfg: PlannerConfig
    start_time: float = 0.0

    def __post_init__(self):
        self.waypoints = [np.asarray(x, dtype=float) for x in self.waypoints]
        self.durations = [
            segment_duration(float(np.linalg.norm(b - a)), self.cfg)
            for a, b in zip(self.waypoints[:-1], self.waypoints[1:])
        ]
        self.duration = sum(self.durations)

    @property
    def finish(self):
        return self.start_time + self.duration

    # Position, velocity and acceleration of the path at absolute time t.
    def sample(self, t):
        if t <= self.start_time:
            return self.waypoints[0].copy(), np.zeros(3), np.zeros(3)
        tau = t - self.start_time
        for idx, dur in enumerate(self.durations):
            if tau <= dur:
                a = self.waypoints[idx]
                u = self.waypoints[idx + 1] - a
                h, h1, h2 = quintic(tau / dur)
                return a + u * h, u * h1 / dur, u * h2 / (dur * dur)
            tau -= dur
        return self.waypoints[-1].copy(), np.zeros(3), np.zeros(3)

    def sample_tau(self, tau):
        return self.sample(self.start_time + tau)


# Sample two timed paths densely and confirm they never get closer than clearance (with Lipschitz margin).
def paths_clear_over_time(a: PiecewisePath, b: PiecewisePath, cfg: PlannerConfig):
    # Continuous-time certificate for modelled trajectories: sample at dt and
    # add maximum relative speed * dt/2 to separation threshold. This is
    # conservative because position is Lipschitz with bounded speed.
    low = min(a.start_time, b.start_time)
    high = max(a.finish, b.finish)
    dt = cfg.path_validation_dt_s
    count = max(1, math.ceil((high - low) / dt))
    # Using an independent uniform spacing <=dt and conservative speed bound.
    h = (high - low) / count
    for k in range(count + 1):
        t = low + k * h
        pa, va, _ = a.sample(t)
        pb, vb, _ = b.sample(t)
        margin = (float(np.linalg.norm(va - vb)) + cfg.accel_max * h) * h / 2
        if not valid_pair(pa, pb, cfg, cfg.planning_clearance_m + margin, margin):
            return False
    return True


# Plan and time-schedule collision-free routes for all drones (all-or-nothing).
def plan_transition(
    starts: dict[str, np.ndarray], goals: dict[str, np.ndarray], cfg: PlannerConfig
) -> dict[str, PiecewisePath]:
    ids = list(starts)
    if set(starts) != set(goals):
        raise ValueError('Start and goal ID sets differ')
    for i, d in enumerate(ids):
        if not cfg.inside(starts[d]) or not cfg.inside(goals[d]):
            raise ValueError('Start or goal outside the operating boundary')
        for od in ids[:i]:
            if not valid_pair(starts[d], starts[od], cfg):
                raise ValueError('Initial drones already violate separation; cannot pre-validate mission')
    # Order by largest direct travel first (simple heuristic). Next try reverse,
    # and stable ID order if spatial deadlocks arise.
    orders = [
        sorted(ids, key=lambda d: -np.linalg.norm(goals[d] - starts[d])),
        sorted(ids, key=lambda d: np.linalg.norm(goals[d] - starts[d])),
        ids,
    ]
    reason = ''
    for order in orders:
        routes = {}
        try:
            for ix, d in enumerate(order):
                stationary = [goals[j] for j in order[:ix]] + [starts[j] for j in order[ix + 1 :]]
                p = spatial_astar(starts[d], goals[d], stationary, cfg)
                if p is None:
                    raise ValueError(f'No collision-free geometric route for {d}')
                routes[d] = PiecewisePath(p, cfg)
            # Greedy time reservations. Each new path is shifted as early as
            # feasible; stop positions exist before and after a route.
            scheduled = {}
            for d in order:
                path = routes[d]
                duration = path.duration
                # Try start times in 0.2 sec intervals up to sequential schedule.
                upper = max([p.finish for p in scheduled.values()], default=0.0)
                event_times = {0.0, upper + 0.3}
                for prev in scheduled.values():
                    for v in (
                        prev.start_time,
                        prev.start_time + 0.75,
                        prev.finish - 1.0,
                        prev.finish,
                        prev.finish + 0.3,
                    ):
                        if v >= 0:
                            event_times.add(round(v, 2))
                # Conservative baseline: only one moving drone at a time, with
                # a verified temporal gap. Unlike a simple fixed delay, the
                # preceding route has completely finished before the next starts.
                if cfg.acquisition_schedule == 'sequential':
                    event_times = {upper + cfg.transition_gap_s if scheduled else 0.0}
                candidates = sorted(event_times)
                good = None
                for start in candidates:
                    path.start_time = float(start)
                    if all(paths_clear_over_time(path, p, cfg) for p in scheduled.values()):
                        good = start
                        break
                if good is None:
                    raise ValueError('No safe temporal reservation')
                path.start_time = float(good)
                scheduled[d] = path
            # Final all-pair check with planned asynchronous schedules.
            for i, d in enumerate(ids):
                for e in ids[:i]:
                    if not paths_clear_over_time(scheduled[d], scheduled[e], cfg):
                        raise ValueError(f'Time conflict {d}/{e}')
            return scheduled
        except ValueError as ex:
            reason = str(ex)
    raise ValueError(f'Formation acquisition is infeasible: {reason}')


@dataclass
class ScheduledPath:
    """A drone may have multiple safe moves, separated by stationary holds."""

    origin: np.ndarray
    moves: list[PiecewisePath]

    @property
    def start_time(self):
        return 0.0

    @property
    def finish(self):
        return max((x.finish for x in self.moves), default=0.0)

    @property
    def duration(self):
        return self.finish

    @property
    def waypoints(self):
        return [np.asarray(self.origin)] + [m.waypoints[-1] for m in self.moves]

    # Sample a multi-move path (holds between moves) at time t.
    def sample(self, t):
        pos = np.asarray(self.origin).copy()
        for move in self.moves:
            if t < move.start_time:
                return pos, np.zeros(3), np.zeros(3)
            if t <= move.finish:
                return move.sample(t)
            pos = move.waypoints[-1]
        return pos.copy(), np.zeros(3), np.zeros(3)


# Deadlock-breaking planner: move free drones first, stage blockers at temporary spots.
def plan_transition_adaptive(
    starts: dict[str, np.ndarray], goals: dict[str, np.ndarray], cfg: PlannerConfig
) -> dict[str, ScheduledPath]:
    """Prioritized coordination that moves currently reachable goals first.

    If all remaining goals are blocked, one blocker can be temporarily moved
    to an available staging waypoint. Spatially independent moves are packed
    into the same time window only after pairwise space-time validation.
    It addresses deadlocks from independently assigned target slots; not
    guaranteed optimal and may still stage/serialize dense configurations.
    """
    ids = list(starts)
    if set(starts) != set(goals):
        raise ValueError('Start/goal mismatch')
    for i, d in enumerate(ids):
        if not cfg.inside(starts[d]) or not cfg.inside(goals[d]):
            raise ValueError('Waypoint outside arena')
        for e in ids[:i]:
            if not valid_pair(starts[d], starts[e], cfg):
                raise ValueError('Initial separation violated')
    pos = {d: np.asarray(v, dtype=float).copy() for d, v in starts.items()}
    moves = {d: [] for d in ids}
    remaining = {d for d in ids if np.linalg.norm(pos[d] - goals[d]) > 0.015}
    done = {d for d in ids if d not in remaining}
    stage_used = {d: 0 for d in ids}
    clk = 0.0
    for it in range(5 * len(ids)):
        if not remaining:
            break
        candidates = []
        for d in sorted(remaining):
            obs = [pos[e] for e in ids if e != d]
            # Cheap exact direct or visibility route; avoid expensive grid search
            # until no inexpensive goal routes remain.
            route = visibility_route(pos[d], goals[d], obs, cfg)
            if route is None and clear_segment(pos[d], goals[d], obs, cfg, cfg.planning_clearance_m + 0.022):
                route = [pos[d].copy(), np.asarray(goals[d]).copy()]
            if route is None:
                continue
            blocking = sum(not valid_pair(pos[d], goals[e], cfg) for e in remaining if e != d)
            length = sum(np.linalg.norm(b - a) for a, b in zip(route[:-1], route[1:]))
            candidates.append((float(length) - 1.1 * blocking, len(route), d, route))
        if not candidates:
            # Try bounded grid for a goal. Potentially necessary if visibility
            # candidates are blocked by arena geometry and close obstacles.
            for d in sorted(remaining):
                obs = [pos[e] for e in ids if e != d]
                route = spatial_astar(pos[d], goals[d], obs, cfg)
                if route is not None:
                    candidates = [(999.0, len(route), d, route)]
                    break
        if candidates:
            # Parallelize independent moves identified from the same snapshot.
            # Every candidate route was built avoiding ALL other current poses;
            # pairwise space-time validation below protects simultaneous movers.
            # No planner assumes Hungarian alone avoids crossings.
            group = []
            for _, _, d, route in sorted(candidates, key=lambda z: (z[0], z[1], z[2])):
                path = PiecewisePath(route, cfg, start_time=clk)
                if all(paths_clear_over_time(path, other_path, cfg) for _, other_path in group):
                    group.append((d, path))
                    if cfg.acquisition_schedule == 'sequential':
                        break
            if not group:
                raise ValueError('No independent transition movement')
            for d, path in group:
                moves[d].append(path)
                pos[d] = np.asarray(goals[d], dtype=float).copy()
                remaining.remove(d)
                done.add(d)
            clk = max(path.finish for _, path in group) + 0.10
            continue
        # Temporary staging locations; change one blocker at a time.
        places = []
        cx = (cfg.x_min + cfg.x_max) / 2
        cy = (cfg.y_min + cfg.y_max) / 2
        for r in (1.85, 2.25, 2.55):
            for k in range(20):
                angle = 2 * math.pi * k / 20
                p = np.array([cx + r * math.cos(angle), cy + r * math.sin(angle), cfg.hover_z])
                if cfg.inside(p):
                    places.append(p)
        for d in sorted(
            remaining, key=lambda d: -sum(not valid_pair(pos[d], goals[e], cfg) for e in remaining if e != d)
        ):
            if stage_used[d] >= 2:
                continue
            obs = [pos[e] for e in ids if e != d]
            for candidate in places:
                if any(
                    not valid_pair(candidate, v, cfg, cfg.planning_clearance_m + 0.03) for v in list(goals.values())
                ):
                    continue
                if not all(valid_pair(candidate, x, cfg, cfg.planning_clearance_m + 0.03) for x in obs):
                    continue
                route = visibility_route(pos[d], candidate, obs, cfg)
                if route is None:
                    continue
                block = sum(not valid_pair(pos[d], goals[e], cfg) for e in remaining if e != d)
                length = sum(float(np.linalg.norm(b - a)) for a, b in zip(route[:-1], route[1:]))
                candidates.append((length - 1.7 * block, len(route), d, route))
            if candidates:
                break
        if not candidates:
            raise ValueError('No reachable goal or temporary staging site')
        _, _, d, route = min(candidates, key=lambda z: (z[0], z[1], z[2]))
        path = PiecewisePath(route, cfg, start_time=clk)
        moves[d].append(path)
        clk = path.finish + 0.10
        pos[d] = route[-1].copy()
        stage_used[d] += 1
    if remaining:
        raise ValueError('Exceeded bounded staging attempts')
    planned = {d: ScheduledPath(starts[d], moves[d]) for d in ids}
    # All actions were routed against the *current* stationary positions of
    # every other drone and scheduled strictly serially. Verify it anyway.
    for i, d in enumerate(ids):
        for e in ids[:i]:
            if not paths_clear_over_time(planned[d], planned[e], cfg):
                raise ValueError(f'Post-planning conflict for {d}/{e}')
    return planned
