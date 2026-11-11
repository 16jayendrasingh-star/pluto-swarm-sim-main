"""Slot geometry and constrained centre / orientation selection.

WHAT THIS FILE DOES:
  Chooses WHERE the swarm should end up: the slot positions of a line or circle formation, which
  drone goes to which slot, and where in the arena the formation is centred / rotated.

HOW IT WORKS:
  1. line_slots / circle_slots generate N evenly spaced slot positions for a given centre, angle
     and spacing (line) or radius (circle) at hover height.
  2. choose_formation tries several candidate centres (swarm centroid and arena centre, with small
     offsets) and rotation angles. A candidate is rejected if any slot (or the whole circular orbit)
     leaves the arena / camera-visible region, or if neighbours are closer than the planning clearance.
  3. Surviving candidates are scored by total travel (Hungarian assignment cost) plus a small
     preference for the arena centre; the cheapest one wins.
  4. hungarian() solves the one-to-one drone->slot assignment minimising total squared distance.
"""
from __future__ import annotations
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from .models import PlannerConfig, Formation


# Optimal one-to-one drone->slot assignment minimising total squared travel distance.
def hungarian(starts: np.ndarray, slots: np.ndarray) -> tuple[np.ndarray, float]:
    """One-to-one global minimum squared-distance assignment, deterministic ID order."""
    cost = np.sum((starts[:,None,:]-slots[None,:,:])**2,axis=2)
    rows,cols = linear_sum_assignment(cost)
    mapping=np.empty(len(starts), dtype=int)
    mapping[rows]=cols
    return mapping,float(cost[rows,cols].sum())


# N evenly spaced slots along a straight line through `center` at heading `angle`.
def line_slots(center,angle,n,spacing,z):
    offs=(np.arange(n)-(n-1)/2.0)*spacing
    return np.stack([center[0]+offs*np.cos(angle),center[1]+offs*np.sin(angle),
                     np.full(n,z)],axis=-1)


# N evenly spaced slots on a circle of given radius around `center`.
def circle_slots(center,angle,n,radius,z):
    theta=angle+2*np.pi*np.arange(n)/n
    return np.stack([center[0]+radius*np.cos(theta),center[1]+radius*np.sin(theta),
                     np.full(n,z)],axis=-1)


# Radius at which neighbouring circle slots are exactly `spacing` apart (chord length).
def min_circle_radius(n:int, spacing:float)->float:
    """Radius whose neighbouring-slot chord equals `spacing`.

    A single drone has no neighbour, so the chord formula (sin(pi/1) = 0) does not apply: it orbits a circle of
    diameter `spacing` instead, which keeps the rotating circle formation meaningful and inside the arena."""
    if n<2:return spacing/2
    return spacing/(2*math.sin(math.pi/n))


# Search centres/angles for the lowest-cost safe formation; returns (Formation, drone->slot assignment).
def choose_formation(starts: np.ndarray, task: str, cfg: PlannerConfig,
                     preferred_angle: float|None=None, radius: float|None=None,
                     spacing: float|None=None) -> tuple[Formation,np.ndarray]:
    """`radius` (circle) and `spacing` (line, or circle minimum chord) are optional
    user overrides; defaults are cfg.nominal_spacing and the auto-selected radius."""
    n=len(starts)
    spacing=cfg.nominal_spacing if spacing is None else float(spacing)
    if not cfg.n_min <= n <= cfg.n_max:
        raise ValueError(f'n must be {cfg.n_min} to {cfg.n_max}')
    if spacing < cfg.planning_clearance_m+0.02:
        raise ValueError(f'spacing {spacing:.3f} m must be >= planning clearance + 2 cm ({cfg.planning_clearance_m+0.02:.3f} m)')
    if radius is not None:
        if task!='circle':raise ValueError('radius only applies to circle')
        chord=2*radius*math.sin(math.pi/n) if n>1 else math.inf     # one drone: no neighbour
        if chord < cfg.planning_clearance_m+0.02:
            raise ValueError(f'radius {radius:.3f} m too small for N={n}: neighbour chord {chord:.3f} m; '
                             f'need R >= {min_circle_radius(n,cfg.planning_clearance_m+0.02):.3f} m')
    if task not in ('line','circle'):
        raise ValueError('task must be line or circle')
    centroid=np.mean(starts[:,:2],axis=0)
    arena_center=np.array([(cfg.x_min+cfg.x_max)/2,(cfg.y_min+cfg.y_max)/2])
    centers=[]
    for c in (centroid,arena_center):
        for dx,dy in [(0,0),(-0.4,0),(0.4,0),(0,-0.4),(0,0.4),
                      (-0.4,-0.4),(0.4,0.4)]:
            centers.append(np.asarray(c)+[dx,dy])
    angles=np.array([preferred_angle]) if preferred_angle is not None else np.linspace(0,
                    math.pi if task=='line' else 2*math.pi/n, 12,endpoint=False)
    # For circle: choreographic radius must increase as N increases.
    min_rad = min_circle_radius(n,spacing)
    radii=[0.0] if task=='line' else ([float(radius)] if radius is not None else
            [min_rad+0.03])   # deterministic: radius depends only on N (and spacing)
    best=None
    for c in centers:
        for theta in angles:
            for r in radii:
                slots=(line_slots(c,float(theta),n,spacing,cfg.hover_z)
                       if task=='line' else circle_slots(c,float(theta),n,r,cfg.hover_z))
                if not all(cfg.inside(p,cfg.boundary_margin+cfg.slot_margin_m) for p in slots):continue
                if task=='circle':
                    # Entire revolution must stay inside arena (not just sampled slots).
                    m=cfg.boundary_margin+cfg.slot_margin_m
                    if not (cfg.x_min+m<=c[0]-r and c[0]+r<=cfg.x_max-m and
                            cfg.y_min+m<=c[1]-r and c[1]+r<=cfg.y_max-m):continue
                # When calibrated camera limits are available, never plan a wave
                # that will leave the image at its highest altitude. For a rotating
                # circle, check the entire orbit, not only the sampled N slots.
                if cfg.camera_wave_bounds_xy is not None:
                    xmin,xmax,ymin,ymax=cfg.camera_wave_bounds_xy
                    if task=='circle':
                        if not (xmin<=c[0]-r and c[0]+r<=xmax and
                                ymin<=c[1]-r and c[1]+r<=ymax):continue
                    elif not all(xmin<=p[0]<=xmax and ymin<=p[1]<=ymax for p in slots):
                        continue
                # Pairwise chord or line-slot spacing must be safe independent of Z.
                distances=np.linalg.norm(slots[:,None,:2]-slots[None,:,:2],axis=-1)
                np.fill_diagonal(distances,np.inf)
                if np.min(distances)<cfg.planning_clearance_m+1e-6:continue
                perm,cost=hungarian(starts,slots)
                # Mild preference for central operating area, while optimizing travel.
                score=cost+0.08*float(np.sum((c-arena_center)**2))+0.04*r*r
                if best is None or score<best[0]:
                    best=(score,Formation(task,slots,np.array(c),float(r),float(theta),score),perm)
    if best is None:
        raise ValueError('No safe line/circle geometry fits the configured arena'
                         +(f' (requested radius {radius:.3f} m)' if radius is not None else ''))
    return best[1],best[2]
