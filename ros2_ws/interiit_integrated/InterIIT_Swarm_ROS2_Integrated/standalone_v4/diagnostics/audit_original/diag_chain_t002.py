"""AUDIT DIAGNOSTIC (auditor's addition, not part of the project).
Re-run the planner-only chain scenario that fails in the project's own test-suite
(tests/planner/test_v2_fixes.py::test_sequence_chain_completes_with_noise_and_no_seam)
and print what the planner sees on the step that produces REPLAN_REQUIRED.
"""
import sys, math
import numpy as np
sys.path.insert(0, sys.argv[1])
from swarm_planner.models import DroneState, PlannerConfig
from swarm_planner.mission import SwarmPlanner
from swarm_planner.simulate import initial_poses

def trace(n, task, noise, seed=8, dt=0.02, max_steps=40):
    cfg = PlannerConfig(); nrng = np.random.default_rng(seed + 1)
    simpos = initial_poses(n, cfg, seed); vel = {d: np.zeros(3) for d in simpos}
    pl = SwarmPlanner(cfg)
    for d, p in simpos.items(): pl.update(DroneState(d, p, np.zeros(3), 0))
    pl.request(task)
    t = 0.0
    for k in range(max_steps):
        for d, p in simpos.items():
            pl.update(DroneState(d, p + (nrng.normal(0, noise, 3) if noise > 0 else 0.0), vel[d], t, sigma_m=0.012))
        out = pl.step(t)
        speeds = {d: round(float(np.linalg.norm(vel[d])), 3) for d in vel}
        print(f"k={k:2d} t={t:.2f} status={out.status:15s} max|v|={max(speeds.values()):.3f}  info={str(out.info.get('reason',''))[:110]}")
        if out.status in ('BLOCKED', 'REPLAN_REQUIRED'):
            risks = pl.safety.assess(pl.states, pl.ids)
            for r in risks:
                if r.warning:
                    print("   WARN pair", r.a, r.b, f"d={r.distance_m:.3f} closing={r.closing_m_s:.3f} dreq={r.required_m:.3f} crit={r.critical} viab={r.viability_warning}")
            print("   recovery_detail:", {k2: v for k2, v in pl.recovery_detail.items() if k2 in ('safety_mode','solver','warning_pairs','yield_ids')})
            return
        for d, r in out.setpoints.items():
            old = simpos[d].copy(); simpos[d] = old + 0.80 * (r.position - old); vel[d] = (simpos[d] - old) / dt
        t += dt

if __name__ == '__main__':
    for (n, task) in [(4, 'line'), (5, 'circle')]:
        print(f"=== N={n} task={task} noise=0.012 seed=8 (project default harness) ===")
        trace(n, task, 0.012)
    print("=== same, noise=0.0 ===")
    for (n, task) in [(4, 'line'), (5, 'circle')]:
        print(f"--- N={n} {task}")
        trace(n, task, 0.0)
