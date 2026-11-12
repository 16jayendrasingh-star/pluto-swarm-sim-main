"""Bounded conflict-based search with safety-checked retiming and waypoint blending.

The discrete stage minimizes makespan on its finite graph when it finishes.
Retiming and smoothing are heuristics, not global continuous-space optimization.
"""
import heapq
import itertools
import math
import numpy as np
from .paths import PiecewisePath, ScheduledPath, segment_duration, paths_clear_over_time, valid_pair


class CBSValidationError(ValueError):
    """Unsafe CBS candidate retained for draw-only debugging, never execution."""
    def __init__(self, candidate, conflicts):
        super().__init__('CBS trajectory failed continuous safety validation')
        self.debug_candidate = {
            'paths': {
                drone: [
                    {'start_time': float(move.start_time), 'duration': float(move.duration),
                     'from': [float(x) for x in move.waypoints[0]],
                     'to': [float(x) for x in move.waypoints[-1]]}
                    for move in path.moves]
                for drone, path in candidate.items()},
            'conflicts': [list(pair) for pair in conflicts],
            'validated': False,
            'execute': False,
        }


def _conflict(a,b,c,d,cfg,duration):
    """Conservative clearance of simultaneous quintic segments.

    CBS previously checked only the nominal geometric limits while the final
    continuous validator added a Lipschitz sampling margin.  That allowed a
    borderline candidate through CBS only to reject the whole mission later.
    Equal-duration quintics share the same progress scalar, so their relative
    path is ``r + s*q``.  Inflate all geometric limits by the largest margin
    the final validator can request over this interval.
    """
    r=np.asarray(a)-np.asarray(c); q=(np.asarray(b)-a)-(np.asarray(d)-c)
    samples=max(1,math.ceil(duration/cfg.path_validation_dt_s))
    sample_dt=duration/samples
    # max quintic progress derivative is 1.875; this is the exact relative
    # speed upper bound for two equal-duration straight segments.
    relative_speed_max=1.875*float(np.linalg.norm(q))/duration
    margin=(relative_speed_max+cfg.accel_max*sample_dt)*sample_dt/2
    clearance=cfg.planning_clearance_m+margin
    downwash_xy=cfg.downwash_xy_m+margin
    downwash_dz=cfg.downwash_dz_m+margin
    q2=float(q@q)
    u=max(0.,min(1.,-float(r@q)/q2)) if q2>1e-14 else 0.
    if np.linalg.norm(r+u*q)+1e-9<clearance:return True
    if abs(q[2])<1e-14:
        if abs(r[2])>=downwash_dz-1e-9:return False
        lo,hi=0.,1.
    else:
        p=(-downwash_dz-r[2])/q[2];z=(downwash_dz-r[2])/q[2]
        lo=max(0.,min(p,z));hi=min(1.,max(p,z))
        if lo>hi:return False
    xy=float(q[:2]@q[:2]);u=max(lo,min(hi,-float(r[:2]@q[:2])/xy)) if xy>1e-14 else lo
    return np.linalg.norm(r[:2]+u*q[:2])+1e-9<downwash_xy




class _SmoothSegment:
    """Cubic Hermite segment with shared endpoint velocity."""
    def __init__(self, move, v0, v1):
        self.start_time=move.start_time;self.duration=move.duration
        self.waypoints=move.waypoints
        p0,p1=self.waypoints;t=self.duration
        self.coeffs=np.array([p0,t*v0,-3*p0+3*p1-t*(2*v0+v1),2*p0-2*p1+t*(v0+v1)])
    @property
    def finish(self):return self.start_time+self.duration
    def sample(self,t):
        u=float(np.clip((t-self.start_time)/self.duration,0,1));a=self.coeffs
        return (a[0]+u*(a[1]+u*(a[2]+u*a[3])),
                (a[1]+2*u*a[2]+3*u*u*a[3])/self.duration,
                (2*a[2]+6*u*a[3])/self.duration**2)
    def respects_limits(self,cfg):
        a=self.coeffs;t=self.duration
        controls=[a[0],a[0]+a[1]/3,a[0]+2*a[1]/3+a[2]/3,sum(a)]
        if not all(cfg.inside(p) for p in controls):return False
        vmax=cfg.acquisition_velocity_max or cfg.velocity_max
        amax=cfg.acquisition_accel_max or cfg.accel_max
        # Stationary points of squared speed are roots of v(s) dot a(s).
        v=[a[1],2*a[2],3*a[3]];acc=[2*a[2],6*a[3]]
        poly=np.zeros(4)
        for i,x in enumerate(v):
            for j,y in enumerate(acc):poly[i+j]+=float(x@y)
        candidates=[0.,1.]
        if np.any(np.abs(poly)>1e-12):
            candidates += [float(r.real) for r in np.polynomial.polynomial.polyroots(poly)
                           if abs(r.imag)<1e-8 and 0<r.real<1]
        speed=max(np.linalg.norm((v[0]+u*v[1]+u*u*v[2])/t) for u in candidates)
        acceleration=max(np.linalg.norm((acc[0]+u*acc[1])/t**2) for u in (0.,1.))
        return speed<=vmax+1e-9 and acceleration<=amax+1e-9


def _smooth_routes(routes,cfg):
    # Blend only moves that touch in both space and time. Any scheduled hold
    # retains zero velocity; all other drones keep their already safe routes.
    for d in sorted(routes):
        old=routes[d];moves=old.moves
        if len(moves)<2:continue
        velocities=[np.zeros(3) for _ in range(len(moves)+1)]
        vmax=cfg.acquisition_velocity_max or cfg.velocity_max
        for i in range(1,len(moves)):
            a,b=moves[i-1],moves[i]
            if abs(a.finish-b.start_time)>1e-7:continue
            u=a.waypoints[-1]-a.waypoints[0];v=b.waypoints[-1]-b.waypoints[0]
            if np.linalg.norm(u)<1e-9 or np.linalg.norm(v)<1e-9:continue
            direction=u/np.linalg.norm(u)+v/np.linalg.norm(v)
            if np.linalg.norm(direction)>1e-9:
                velocities[i]=direction/np.linalg.norm(direction)*min(.3*vmax,np.linalg.norm(u)/a.duration,np.linalg.norm(v)/b.duration)
        if not any(np.linalg.norm(v)>0 for v in velocities):continue
        smooth=[_SmoothSegment(m,velocities[i],velocities[i+1]) for i,m in enumerate(moves)]
        trial=ScheduledPath(old.origin,smooth)
        if all(m.respects_limits(cfg) for m in smooth) and all(paths_clear_over_time(trial,routes[e],cfg) for e in routes if e!=d):
            routes[d]=trial
    return routes


def _refine_schedule(routes, cfg):
    """Shorten routes and retime against fixed other paths; retain safe fallback."""
    ids=sorted(routes)
    for _ in range(2):
        changed=False
        for d in sorted(ids,key=lambda x:-routes[x].finish):
            old=routes[d]
            if not old.moves:continue
            points=[np.asarray(p,dtype=float) for p in old.waypoints]
            choices=[[points[0],points[-1]],points]
            candidates=[]
            for route in choices:
                if not all(cfg.inside(p) for p in route):continue
                base=[segment_duration(float(np.linalg.norm(b-a)),cfg) for a,b in zip(route[:-1],route[1:])]
                total=sum(base)
                if total>=old.finish-1e-7:continue
                for scale in np.linspace(1.,min(1.5,old.finish/total),4):
                    duration=total*scale;latest=max(0.,old.finish-duration)
                    for start in sorted(set([0.,latest]+list(np.arange(.4,latest,.4)))):
                        if start+duration<old.finish-1e-7:
                            candidates.append((start+duration,start,float(scale),route,base))
            for finish,start,scale,route,base in sorted(candidates,key=lambda x:(x[0],x[1])):
                moves=[];clock=start
                for a,b,duration in zip(route[:-1],route[1:],base):
                    move=PiecewisePath([a,b],cfg,start_time=clock)
                    move.duration=duration*scale;move.durations=[move.duration]
                    moves.append(move);clock=move.finish
                trial=ScheduledPath(route[0],moves)
                if all(paths_clear_over_time(trial,routes[e],cfg) for e in ids if e!=d):
                    routes[d]=trial;changed=True;break
        if not changed:break
    return routes


def plan_transition_cbs(starts,goals,cfg):
    ids=sorted(starts)
    if set(ids)!=set(goals) or not ids:raise ValueError('CBS start/goal IDs differ or are empty')
    for i,d in enumerate(ids):
        if not cfg.inside(starts[d]) or not cfg.inside(goals[d]):raise ValueError('CBS waypoint outside arena')
        for e in ids[:i]:
            if not valid_pair(starts[d],starts[e],cfg) or not valid_pair(goals[d],goals[e],cfg):
                raise ValueError('CBS start or goal separation violated')
    # Fixed finite roadmap: exact start/goal positions plus a level lattice.
    points=[np.asarray(starts[d],float).copy() for d in ids]+[np.asarray(goals[d],float).copy() for d in ids]
    step=.60; reach=.91
    for x in np.arange(cfg.x_min+cfg.boundary_margin,cfg.x_max-cfg.boundary_margin+1e-6,step):
        for y in np.arange(cfg.y_min+cfg.boundary_margin,cfg.y_max-cfg.boundary_margin+1e-6,step):
            p=np.array([x,y,cfg.hover_z])
            if cfg.inside(p):points.append(p)
    neighbors=[]
    for i,p in enumerate(points):
        neighbors.append([j for j,q in enumerate(points) if i!=j and np.linalg.norm(p-q)<=reach])
    duration=segment_duration(reach,cfg)
    horizon=cfg.cbs_horizon_steps
    serial=itertools.count()
    def lowlevel(agent,constraints):
        start=ids.index(agent);goal=start+len(ids)
        h=lambda node:math.ceil(max(0.,float(np.linalg.norm(points[node]-points[goal]))-1e-9)/reach)
        queue=[(h(start),0,next(serial),start)];parents={(start,0):None};visited=set()
        while queue:
            _,t,_,u=heapq.heappop(queue)
            if (u,t) in visited:continue
            visited.add((u,t))
            if u==goal and not any(k>=t and a==goal and b==goal for k,a,b in constraints):
                out=[];state=(u,t)
                while state is not None:
                    out.append(state[0]);state=parents[state]
                return tuple(reversed(out))
            if t>=horizon:continue
            for v in [u,*neighbors[u]]:
                if (t,u,v) in constraints or (v,t+1) in parents:continue
                parents[(v,t+1)]=(u,t)
                heapq.heappush(queue,(t+1+h(v),t+1,next(serial),v))
        return None
    def edge(path,t):return path[min(t,len(path)-1)],path[min(t+1,len(path)-1)]
    def first_conflict(paths):
        for t in range(max(len(p) for p in paths.values())-1):
            for i,a in enumerate(ids):
                u,v=edge(paths[a],t)
                for b in ids[:i]:
                    x,y=edge(paths[b],t)
                    if _conflict(points[u],points[v],points[x],points[y],cfg,duration):return t,a,(u,v),b,(x,y)
        return None
    constraints={d:frozenset() for d in ids}
    paths={d:lowlevel(d,constraints[d]) for d in ids}
    if any(p is None for p in paths.values()):raise ValueError('CBS roadmap cannot connect all starts and goals')
    queue=[(max(len(p) for p in paths.values()),sum(len(p) for p in paths.values()),next(serial),constraints,paths)]
    visited=set()
    for _ in range(cfg.cbs_max_nodes):
        if not queue:break
        _,_,_,cons,plans=heapq.heappop(queue)
        key=tuple((d,tuple(sorted(cons[d]))) for d in ids)
        if key in visited:continue
        visited.add(key)
        conflict=first_conflict(plans)
        if conflict is None:
            result={}
            for d in ids:
                moves=[]
                for t,(u,v) in enumerate(zip(plans[d],plans[d][1:])):
                    if np.linalg.norm(points[u]-points[v])<1e-8:continue
                    path=PiecewisePath([points[u],points[v]],cfg,start_time=t*duration)
                    path.durations=[duration];path.duration=duration
                    moves.append(path)
                result[d]=ScheduledPath(points[ids.index(d)],moves)
            continuous_conflicts=[]
            for i,d in enumerate(ids):
                for e in ids[:i]:
                    if not paths_clear_over_time(result[d],result[e],cfg):
                        continuous_conflicts.append((d,e))
            if continuous_conflicts:
                raise CBSValidationError(result, continuous_conflicts)
            return _smooth_routes(_refine_schedule(result,cfg),cfg)
        t,a,ab,b,cd=conflict
        for d,(u,v) in ((a,ab),(b,cd)):
            newcons=dict(cons);newcons[d]=cons[d]|{(t,u,v)}
            candidate=lowlevel(d,newcons[d])
            if candidate is None:continue
            newplans=dict(plans);newplans[d]=candidate
            heapq.heappush(queue,(max(len(p) for p in newplans.values()),sum(len(p) for p in newplans.values()),next(serial),newcons,newplans))
    raise ValueError('CBS search budget exhausted or no solution in finite roadmap')
