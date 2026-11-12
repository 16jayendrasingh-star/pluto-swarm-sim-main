"""Minimum no-ROS interface example with safe synthetic distinct starting positions."""
import json
import numpy as np
from swarm_planner import SwarmPlanner,DroneState,PlannerConfig
from swarm_planner.simulate import initial_poses

cfg=PlannerConfig()
p=SwarmPlanner(cfg)
for d,xyz in initial_poses(4,cfg).items():
    p.update(DroneState(d,xyz,np.zeros(3),0.0,sigma_m=0.012,status='TRACKING'))
p.request('circle')
r=p.step(0.0)
print(json.dumps(r.as_dict(),indent=2))
