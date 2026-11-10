"""AUDIT DIAGNOSTIC (auditor's addition). Which drone has a 2+ m/s velocity and why?"""
import sys
import numpy as np
sys.path.insert(0, sys.argv[1])
from swarm_planner.models import DroneState, PlannerConfig
from swarm_planner.mission import SwarmPlanner
from swarm_planner.simulate import initial_poses
n=4; seed=8; dt=0.02
cfg=PlannerConfig(); simpos=initial_poses(n,cfg,seed); vel={d:np.zeros(3) for d in simpos}
pl=SwarmPlanner(cfg)
for d,p in simpos.items(): pl.update(DroneState(d,p,np.zeros(3),0))
pl.request('line'); t=0.0
hist=[]
for k in range(int(2/dt)):
    for d,p in simpos.items(): pl.update(DroneState(d,p,vel[d],t,sigma_m=0.012))
    out=pl.step(t)
    row=[t,out.status]
    for d,r in out.setpoints.items():
        row.append((d, round(float(np.linalg.norm(r.velocity)),3), round(float(np.linalg.norm(r.position-simpos[d])),4)))
    hist.append((row, {d:round(float(np.linalg.norm(v)),3) for d,v in vel.items()}))
    if out.status in ('BLOCKED','REPLAN_REQUIRED'): break
    for d,r in out.setpoints.items():
        old=simpos[d].copy(); simpos[d]=old+0.80*(r.position-old); vel[d]=(simpos[d]-old)/dt
    t+=dt
print("planned path durations / finish per drone:", {d:(round(p.start_time,2),round(p.finish,2)) for d,p in pl.paths.items()})
print("last 6 steps: (t,status,(drone, |ref v|, |ref - pos|)...) | follower speeds")
for row,sp in hist[-6:]: print(row, '|', sp)
