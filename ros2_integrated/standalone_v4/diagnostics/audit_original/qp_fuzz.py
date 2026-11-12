"""AUDIT DIAGNOSTIC (auditor's addition): fuzz the controller's final safety QP (CoupledSafety.project).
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
sys.path.insert(0, '/home/claude/audit_src/InterIIT_Swarm_Integrated')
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
                if all(np.linalg.norm(p - pos[j]) >= 0.50 for j in range(i)):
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


def main(trials=300, seed=7):
    rng = np.random.default_rng(seed)
    stats = dict(trials=0, skipped_already_unsafe=0, fast_path=0, slsqp_ok=0, qp_infeasible_raised=0, false_infeasible=0, true_infeasible=0,
                 post_verify_fail=0, suboptimal=0, other_error=0)
    times = []
    worst_cases = []
    for trial in range(trials):
        n = int(rng.choice([4, 7, 10])); dens = float(rng.choice([0.9, 1.1, 1.4, 1.8]))
        g = gen(n, rng, dens * (n / 4) ** 0.5)
        if g is None: continue
        cfg, cs, pos, vel, sig, nom = g
        ids = [f'D{i+1}' for i in range(n)]
        stats['trials'] += 1
        try:
            A, b, tags = cs.constraints(ids, pos, vel, sig, tighten=cfg.quantization_tighten)
        except ValueError as ex:
            stats['skipped_already_unsafe'] += 1; continue
        t0 = time.perf_counter()
        try:
            safe, modified, diag = cs.project(ids, pos, vel, sig, nom)
            dt = (time.perf_counter() - t0) * 1e3
            times.append((n, len(b), dt, diag.get('solver'), diag.get('iterations', 0)))
            if diag.get('solver') == 'fast_path': stats['fast_path'] += 1
            else:
                stats['slsqp_ok'] += 1
                # Q2: compare objective to trust-constr
                d = 3 * n
                lo = np.tile([-cfg.max_accel_xy, -cfg.max_accel_xy, -cfg.max_accel_z], n); hi = -lo
                u0 = nom.reshape(d)
                res = minimize(lambda x: 0.5 * np.dot(x - u0, x - u0), np.clip(u0, lo, hi), jac=lambda x: x - u0,
                               hess=lambda x: np.eye(d), constraints=[LinearConstraint(A, b, np.inf)], bounds=Bounds(lo, hi),
                               method='trust-constr', options=dict(maxiter=400, gtol=1e-9, xtol=1e-10))
                f_slsqp = 0.5 * float(np.sum((safe.reshape(d) - u0) ** 2)); f_tc = res.fun
                viol_tc = float(min(0, np.min(A @ res.x - b)))
                if f_slsqp > f_tc * 1.02 + 1e-6 and viol_tc > -1e-5:
                    stats['suboptimal'] += 1
                    worst_cases.append(('suboptimal', n, len(b), f_slsqp, f_tc))
        except ValueError as ex:
            dt = (time.perf_counter() - t0) * 1e3
            msg = str(ex)
            times.append((n, len(b), dt, 'raised', -1))
            if msg.startswith('QP_INFEASIBLE'):
                stats['qp_infeasible_raised'] += 1
                lo = np.tile([-cfg.max_accel_xy, -cfg.max_accel_xy, -cfg.max_accel_z], n); hi = -lo
                w = linprog(np.zeros(3 * n), A_ub=-A, b_ub=-b, bounds=list(zip(lo, hi)), method='highs')
                if w.success:
                    stats['false_infeasible'] += 1
                    worst_cases.append(('false_infeasible', n, len(b), msg[:90], float(np.min(A @ w.x - b))))
                else:
                    stats['true_infeasible'] += 1
            elif 'POST_MAPPING' in msg:
                stats['post_verify_fail'] += 1
            else:
                stats['other_error'] += 1; worst_cases.append(('other', msg[:100]))
    T = np.array([(t[0], t[1], t[2]) for t in times if t[3] != 'fast_path'])
    out = dict(stats=stats)
    if len(T):
        out['solve_ms_nonfast'] = dict(n=len(T), mean=float(T[:, 2].mean()), p95=float(np.percentile(T[:, 2], 95)), p99=float(np.percentile(T[:, 2], 99)), max=float(T[:, 2].max()))
        for N in (4, 7, 10):
            s = T[T[:, 0] == N]
            if len(s):
                out[f'solve_ms_N{N}'] = dict(n=len(s), mean=float(s[:, 2].mean()), p95=float(np.percentile(s[:, 2], 95)), max=float(s[:, 2].max()),
                                              mean_constraints=float(s[:, 1].mean()), max_constraints=int(s[:, 1].max()))
    fp = np.array([t[2] for t in times if t[3] == 'fast_path'])
    if len(fp): out['fast_path_ms'] = dict(n=len(fp), mean=float(fp.mean()), max=float(fp.max()))
    out['worst_cases'] = worst_cases[:12]
    return out


if __name__ == '__main__':
    trials = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    r = main(trials)
    print(json.dumps(r, indent=1, default=str))
    json.dump(r, open('/home/claude/audit_out/qp_fuzz.json', 'w'), indent=1, default=str)
