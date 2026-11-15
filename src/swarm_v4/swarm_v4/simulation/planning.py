"""ROS-independent planner construction helper; the original make_plan logic.

WHAT THIS FILE DOES:
  One small helper, make_plan(), that builds a SwarmPlanner, loads the drone states, requests a task and
  runs the (slow) planning step once, outside the real-time loop.
"""
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import PlannerConfig


def make_plan(states, ids, task, at_time, control_lead, previous_hold=None, planner_options=None):
    planner = SwarmPlanner(PlannerConfig(control_lead_s=control_lead, **(planner_options or {})))
    for d in ids:
        planner.update(states[d])
    planner.request(task, ids=ids)
    if previous_hold:
        planner.prev_hold = {d: p.copy() for d, p in previous_hold.items() if d in ids}
    result = planner.plan_now(at_time)
    return planner, result
