"""ROS-independent planner construction helper; original ROS planner_node.make_plan logic."""
from swarm_planner.mission import SwarmPlanner
from swarm_planner.models import PlannerConfig


def make_plan(states, ids, task, at_time, control_lead, previous_hold=None, planner_options=None):
    planner = SwarmPlanner(PlannerConfig(control_lead_s=control_lead, **(planner_options or {})))
    for d in ids:
        planner.update(states[d])
    planner.request(task, ids=ids)
    if previous_hold:
        planner.prev_hold = {d: p.copy() for d, p in previous_hold.items() if d in ids}
    result = planner.plan_now(at_time)
    return planner, result
