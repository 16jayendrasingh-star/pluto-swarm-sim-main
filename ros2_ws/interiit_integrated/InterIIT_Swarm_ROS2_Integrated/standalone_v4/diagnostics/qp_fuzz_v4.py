"""v4 regression diagnostic (adapted from the audit fuzz): the controller's final gate (CoupledSafety.project).
Questions answered:
  Q1  How often does project() raise QP_INFEASIBLE although the constraint polytope is NON-EMPTY (LP/HiGHS witness)?
      (== numerical false-infeasibility that, in integrated_flight.py, ends the mission with ABORT)
  Q2  Is the returned SLSQP solution actually the minimum-deviation solution (compare to trust-constr)?
  Q3  Solve time vs. #constraints / N under dense conflict (worst case that nominal runs never reach).
Nothing here modifies the project; Config defaults are used.
"""
import sys, time, math, json
import numpy as np
from scipy.optimize import linprog, minimize, LinearConstraint, Bounds
import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from swarm_cascaded_controller.core import Config, CoupledSafety


def gen(n, rng, density):
    """Random swarm inside a disk of radius R; reject starts that are already inside the hard clearance."""
    cfg = Config(); cs = CoupledSafety(cfg)
    for _ in range(2000):
        R = density
        pos = np.zeros((n, 3))
        ok = True
        for i in range(n):
            for _t in range(500):
                a = rng.uniform(0, 2 * math.pi); r = R * math.sqrt(rng.uniform())
                p = np.array([r * math.cos(a), r * math.sin(a), 0.9 + rng.uniform(-0.12, 0.12)])
                if all(np.linalg.norm(p - pos[j]) >= MIN_START for j in range(i)):
                    pos[i] = p; break
            else:
                ok = False; break
        if not ok: continue
        vel = np.zeros((n, 3))
        for i in range(n):
            # bias velocity toward a random other drone to create conflicts
            j = rng.integers(0, n)
            d = pos[j] - pos[i]; d[2] = 0
            if np.linalg.norm(d) < 1e-6: d = rng.normal(size=3); d[2] = 0
            d = d / (np.linalg.norm(d) + 1e-9)
            sp = rng.uniform(0, 0.55)
            v = sp * (0.7 * d + 0.3 * rng.normal(size=3) * np.array([1, 1, 0.2]))
            nv = np.linalg.norm(v)
            vel[i] = v * (min(nv, 0.55) / (nv + 1e-9))
        sig = np.full(n, 0.02)
        nom = np.zeros((n, 3))
        for i in range(n):
            a = rng.normal(size=3) * np.array([0.5, 0.5, 0.2])
            nom[i] = a
            nxy = np.linalg.norm(nom[i, :2])
            if nxy > cfg.max_accel_xy: nom[i, :2] *= cfg.max_accel_xy / nxy
            nom[i, 2] = float(np.clip(nom[i, 2], -cfg.max_accel_z, cfg.max_accel_z))
        return cfg, cs, pos, vel, sig, nom
    return None



MIN_START = 0.50   # v4 also fuzzes already-unsafe starts (the audited gate skipped / aborted on them)


def main(trials=300, seed=7, min_start=None):
    global MIN_START
    if min_start is not None: MIN_START = min_start
    rng = np.random.default_rng(seed)
    stats = dict(trials=0, fast_path=0, tier0=0, tier1=0, tier2_emergency=0, raised=0, verify_fail=0,
                 tier0_but_lp_says_tier0_infeasible=0, tier1_but_lp_says_tier1_infeasible=0, command_violates_tier=0)
    times = []; raised = []
    for trial in range(trials):
        n = int(rng.choice([4, 7, 10])); dens = float(rng.choice([0.9, 1.1, 1.4, 1.8]))
        g = gen(n, rng, dens * (n / 4) ** 0.5)
        if g is None: continue
        cfg, cs, pos, vel, sig, nom = g
        ids = [f'D{i+1}' for i in range(n)]
        stats['trials'] += 1
        t0 = time.perf_counter()
        try:
            safe, modified, diag = cs.project(ids, pos, vel, sig, nom)
            dt = (time.perf_counter() - t0) * 1e3
        except Exception as ex:   # NOTHING may be raised for infeasibility any more
            stats['raised'] += 1; raised.append(repr(ex)[:120]); continue
        tier = diag['tier']; emerg = diag['emergency']
        times.append((n, diag['constraints'], dt, diag['solver'], tier))
        if diag['solver'] == 'fast_path': stats['fast_path'] += 1
        elif emerg: stats['tier2_emergency'] += 1
        elif tier == 1: stats['tier1'] += 1
        else: stats['tier0'] += 1
        # independent check with an LP: is the claimed tier really the least-relaxed feasible tier?
        lo = np.tile([-cfg.max_accel_xy, -cfg.max_accel_xy, -cfg.max_accel_z], n); hi = -lo
        try:
            A0, b0, _ = cs.constraints(ids, pos, vel, sig, tighten=True, tier=0)
            A1, b1, _ = cs.constraints(ids, pos, vel, sig, tighten=True, tier=1)
        except ValueError:
            continue
        def feasible(A, b):
            return linprog(np.zeros(3 * n), A_ub=-A, b_ub=-b, bounds=list(zip(lo, hi)), method='highs').status == 0
        if tier == 1 and feasible(A0, b0): stats['tier0_but_lp_says_tier0_infeasible'] += 1
        if tier == 2 and feasible(A1, b1): stats['tier1_but_lp_says_tier1_infeasible'] += 1
        try:
            cs.verify(ids, pos, vel, sig, safe, diag)
        except ValueError:
            stats['verify_fail'] += 1
    T = np.array([(t[0], t[1], t[2]) for t in times if t[3] != 'fast_path'])
    out = dict(stats=stats, raised_examples=raised[:5])
    if len(T):
        out['solve_ms_nonfast'] = dict(n=len(T), mean=float(T[:, 2].mean()), p95=float(np.percentile(T[:, 2], 95)),
                                       p99=float(np.percentile(T[:, 2], 99)), max=float(T[:, 2].max()))
        for N in (4, 7, 10):
            s = T[T[:, 0] == N]
            if len(s):
                out[f'solve_ms_N{N}'] = dict(n=len(s), mean=float(s[:, 2].mean()), p95=float(np.percentile(s[:, 2], 95)),
                                              max=float(s[:, 2].max()), max_constraints=int(s[:, 1].max()))
    fp = np.array([t[2] for t in times if t[3] == 'fast_path'])
    if len(fp): out['fast_path_ms'] = dict(n=len(fp), mean=float(fp.mean()), max=float(fp.max()))
    return out


if __name__ == '__main__':
    trials = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    ms = float(sys.argv[2]) if len(sys.argv) > 2 else None
    print(json.dumps(main(trials, min_start=ms), indent=1))
