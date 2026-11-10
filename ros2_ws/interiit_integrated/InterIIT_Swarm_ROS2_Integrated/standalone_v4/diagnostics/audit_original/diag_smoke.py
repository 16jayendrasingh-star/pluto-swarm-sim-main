"""AUDIT DIAGNOSTIC (auditor's addition). Trace planner-only noise-free smoke test failure."""
import sys, math
import numpy as np
sys.path.insert(0, sys.argv[1])
from swarm_planner.models import DroneState, PlannerConfig
from swarm_planner.mission import SwarmPlanner
from swarm_planner.simulate import initial_poses
n=4; task=sys.argv[2] if len(sys.argv)>2 else 'line'; seed=8; dt=0.02
cfg=PlannerConfig(); simpos=initial_poses(n,cfg,seed); vel={d:np.zeros(3) for d in simpos}
pl=SwarmPlanner(cfg)
for d,p in simpos.items(): pl.update(DroneState(d,p,np.zeros(3),0))
pl.request(task); t=0.0; last_status=None
for k in range(int(18/dt)+1):
    for d,p in simpos.items(): pl.update(DroneState(d,p,vel[d],t,sigma_m=0.012))
    out=pl.step(t)
    if out.status!=last_status:
        print(f"t={t:6.2f} status {last_status} -> {out.status}  {str(out.info.get('reason',''))[:160]}")
        if out.status=='RECOVERY':
            for r in pl.safety.assess(pl.states,pl.ids):
                if r.warning: print(f"     warn {r.a}/{r.b} d={r.distance_m:.3f} closing={r.closing_m_s:.3f} dreq={r.required_m:.3f} viab={r.viability_warning}")
        last_status=out.status
    if out.status in ('BLOCKED','REPLAN_REQUIRED'):
        print("   max|v| =",max(float(np.linalg.norm(v)) for v in vel.values()))
        break
    for d,r in out.setpoints.items():
        old=simpos[d].copy(); simpos[d]=old+0.80*(r.position-old); vel[d]=(simpos[d]-old)/dt
    t+=dt
print("final",out.status,"t=",round(t,2))
