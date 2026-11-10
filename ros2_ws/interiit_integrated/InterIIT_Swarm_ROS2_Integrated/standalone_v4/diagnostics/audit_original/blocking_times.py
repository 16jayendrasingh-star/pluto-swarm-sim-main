"""AUDIT DIAGNOSTIC (auditor's addition): wall-time of the single blocking planner calls that p99 tick statistics hide."""
import sys, time, json, collections
sys.path.insert(0,'/home/claude/audit_src/InterIIT_Swarm_Integrated')
import swarm_simulation.integrated_flight as IF
from swarm_planner.mission import SwarmPlanner
T=collections.defaultdict(list)
for nm in ('plan_now','replan_after_recovery','_plan'):
    f=getattr(SwarmPlanner,nm)
    def mk(f,nm):
        def w(self,*a,**k):
            t=time.perf_counter(); r=f(self,*a,**k); T[nm].append((time.perf_counter()-t)*1e3); return r
        return w
    setattr(SwarmPlanner,nm,mk(f,nm))
out={}
for n,seed in ((4,22),(7,22),(10,22),(10,2),(10,42)):
    T.clear()
    r=IF.run(n=n,task='circle',seconds=30,seed=seed,output_dir=None)
    out[f'N{n}_s{seed}']=dict(phase=r['phase'],calls={k:[round(x,1) for x in v] for k,v in T.items()})
print(json.dumps(out,indent=1))
