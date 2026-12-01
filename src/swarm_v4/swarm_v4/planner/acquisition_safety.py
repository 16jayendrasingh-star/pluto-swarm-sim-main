"""Simulation-stage acquisition collision supervisor.

Implements the user's Layer-1 relative-speed/uncertainty/braking distance and
second-order CBF acceleration projection.  Its mathematical *model* is not a
certificate for a Pluto aircraft: accel bounds, actuation lag, covariance,
separation/downwash and network delay need physical calibration.  The existing
controller's independently checked QP remains the final simulation command gate.

Risk assessment is separated from emergency health failure: a predictive
warning must not silently suppress the very commands needed to brake.

WHAT THIS FILE DOES:
  The planner's "Layer-1" collision watchdog used while drones fly into formation (ACQUIRE). It
  watches real (measured) drone pairs, decides when a pair is getting dangerously close, and
  produces temporary braking references so only the conflicting drones yield.

HOW IT WORKS:
  1. assess(): for every pair computes distance, closing speed, a required stopping distance
     (structural gap + sensor uncertainty + reaction delay + v^2/2a braking) and a second-order
     control-barrier-function (CBF) viability test; flags each pair critical / warning.
  2. unplanned(): subtracts the closing speed already contained in the collision-free plan, so
     normal planned crossings are not mistaken for hazards.
  3. project(): solves a weighted QP that keeps accelerations as close as possible to the nominal
     tracking command while satisfying pair-CBF, geofence and acceleration limits. It relaxes in tiers
     (full stopping distance -> structural clearance only -> best-effort LP that maximises the minimum
     margin and flags EMERGENCY). The result becomes short-horizon RECOVERY setpoints.
  NOTE: a protective heuristic for simulation; its constants are not calibrated on real hardware.
"""

from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np
from scipy.optimize import minimize, linprog
from .models import DroneState, Setpoint, PlannerConfig


@dataclass(frozen=True)
class PairRisk:
    a: str
    b: str
    distance_m: float
    closing_m_s: float
    required_m: float
    predicted_min_m: float
    critical: bool
    warning: bool
    viability_warning: bool = False


class AcquisitionSafety:
    def __init__(self, cfg: PlannerConfig):
        self.c = cfg

    # Rate every drone pair: distance, closing speed, required stopping distance, critical/warning flags.
    def assess(self, states: dict[str, DroneState], ids: list[str]) -> list[PairRisk]:
        c = self.c
        out = []
        for i, a in enumerate(ids):
            for b in ids[i + 1 :]:
                sa, sb = states[a], states[b]
                r = sa.position - sb.position
                v = sa.velocity - sb.velocity
                d = float(np.linalg.norm(r))
                # Relative closing velocity projected on the separating axis,
                # not the norm of relative velocity (sideways motion isn't closing).
                closing = max(0.0, -float(r @ v) / max(d, 1e-9))
                sig = math.hypot(sa.sigma_m, sb.sigma_m)
                hard = c.structural_sep() + c.safety_sigma_factor * sig
                # Dynamic distance: structural clearance + uncertainty + delay
                # + stopping distance (assuming an AVAILABLE relative deceleration).
                tau = c.reaction_time_s + c.control_lead_s + c.safety_extra_delay_s
                braking = closing**2 / (2 * c.safety_relative_brake_m_s2)
                dreq = hard + closing * tau + braking + c.safety_speed_buffer_s * closing
                horizon = c.safety_preview_s
                tstar = float(np.clip(-float(r @ v) / max(float(v @ v), 1e-10), 0.0, horizon))
                closest = float(np.linalg.norm(r + v * tstar))
                dz = abs(float(r[2]))
                xy = float(np.linalg.norm(r[:2]))
                wash = (
                    dz < c.downwash_dz_m + c.safety_sigma_factor * sig
                    and xy < c.downwash_xy_m + c.safety_sigma_factor * sig
                )
                # Once inside the actual structural envelope, model-based
                # reference recovery is NOT a substitute for emergency safety.
                critical = d < hard or wash
                # The safe HOCBF set has an additional derivative condition:
                # psi1=h_dot+k1*h >= 0. Braking based solely on distance can
                # enter psi1<0 while drones still look visibly separated.
                h = d * d - dreq * dreq
                psi1 = -2 * d * closing + c.safety_cbf_k1 * h
                viability_warning = closing > 0.15 and psi1 < 0.8 * closing * d
                warning = (
                    critical
                    or viability_warning
                    or d < dreq + c.safety_early_margin_m
                    or closest < hard + c.safety_early_margin_m
                    or d < c.planning_clearance_m + c.safety_replan_margin_m
                )
                out.append(PairRisk(a, b, d, closing, dreq, closest, critical, warning, viability_warning))
        return out

    # Closing speed (and stopping distance) NOT already explained by the planned reference motion.
    def unplanned(self, r: PairRisk, states, nominal):
        """Closing speed NOT already accounted for by the collision-free reference plan, and the
        stopping-distance requirement computed from only that part.

        The planned references are deconflicted in time (reservations) so a fast planned crossing is not
        a hazard by itself; what the supervisor must cover is the deviation of the ACTUAL relative motion
        from the planned one. Using total closing speed made nominal fast passes 'unsafe' and produced an
        infeasible HOCBF (audit finding B3).
        """
        c = self.c
        sa, sb = states[r.a], states[r.b]
        sep = sa.position - sb.position
        d = max(float(np.linalg.norm(sep)), 1e-9)
        planned_v = nominal[r.a].velocity - nominal[r.b].velocity
        planned_closing = max(0.0, -float(sep @ planned_v) / d)
        cu = max(0.0, r.closing_m_s - planned_closing)
        sig = math.hypot(sa.sigma_m, sb.sigma_m)
        hard = c.structural_sep() + c.safety_sigma_factor * sig
        tau = c.reaction_time_s + c.control_lead_s + c.safety_extra_delay_s
        req = hard + cu * tau + cu * cu / (2 * c.safety_relative_brake_m_s2) + c.safety_speed_buffer_s * cu
        psi1 = -2 * d * cu + c.safety_cbf_k1 * (d * d - req * req)
        viability = cu > 0.15 and psi1 < 0.8 * cu * d
        return cu, req, hard, viability

    # QP that minimally modifies accelerations to satisfy CBF/geofence limits; returns RECOVERY setpoints.
    def project(
        self,
        states: dict[str, DroneState],
        nominal: dict[str, Setpoint],
        ids: list[str],
        risks: list[PairRisk],
        brake_ids: set[str],
    ):
        """QP: min sum weights*||u_i-u_nom_i||^2, s.t. CBF/geofence/accel.

        The same CBF form as the notes: h=||p_i-p_j||^2-d_req^2;
        h_ddot + (k1+k2)*h_dot + k1*k2*h >= 0.
        Dynamic d_req is frozen over this *one* optimization instant, so this
        is a protective heuristic, not a time-varying robust CBF proof.
        """
        c = self.c
        n = len(ids)
        mat = np.zeros((n, 3))
        weights = np.full(n, 5.0, dtype=float)
        involved = {x for risk in risks if risk.warning for x in (risk.a, risk.b)}
        for i, d in enumerate(ids):
            st = states[d]
            if d in brake_ids:
                mat[i] = np.clip(-c.safety_velocity_damping * st.velocity, -c.accel_max, c.accel_max)
                if c.recovery_hold_z and d in nominal:
                    # brake in x/y, but keep (steer back to) the planned height; the CBF constraints still bound it
                    mat[i][2] = (c.safety_track_kp * (nominal[d].position[2] - st.position[2])
                                 - c.safety_velocity_damping * st.velocity[2])
                weights[i] = 1.0 if d in involved else 4.0
            else:
                r = nominal[d]
                u = (
                    r.acceleration
                    + c.safety_track_kp * (r.position - st.position)
                    + c.safety_track_kd * (r.velocity - st.velocity)
                )
                mat[i] = u
                # Prefer preserving unaffected trajectories, always centrally
                # choosing a deterministic lower ID to have higher priority.
                weights[i] = 8.0 if d not in involved else (2.0 if i % 2 else 3.0)
            norm = float(np.linalg.norm(mat[i]))
            if norm > c.accel_max:
                mat[i] *= c.accel_max / norm
        ub = [
            (-c.accel_max, c.accel_max),
            (-c.accel_max, c.accel_max),
            (-c.safety_z_accel_max, c.safety_z_accel_max),
        ] * n
        target = mat.flatten()
        wt = np.repeat(weights, 3)

        def build(tier):
            rows = []
            bs = []
            tags = []
            for risk in risks:
                if not risk.warning:
                    continue
                ia, ib = ids.index(risk.a), ids.index(risk.b)
                a_, b_ = states[risk.a], states[risk.b]
                rel = a_.position - b_.position
                vel = a_.velocity - b_.velocity
                cu, req_u, hard, _ = self.unplanned(risk, states, nominal)
                # tier 0: full stopping-distance requirement; tier>=1: only the structural clearance
                sep = (
                    max(req_u, c.planning_clearance_m + c.safety_replan_margin_m)
                    if tier == 0
                    else max(hard, c.planning_clearance_m)
                )
                sg = math.hypot(a_.sigma_m, b_.sigma_m)
                for axes, dmin in [
                    ((0, 1, 2), sep),
                    ((0, 1), max(c.downwash_xy_m + c.safety_sigma_factor * sg, sep) if tier == 0 else c.downwash_xy_m),
                ]:
                    if len(axes) == 2 and abs(rel[2]) > c.downwash_dz_m + c.safety_sigma_factor * sg:
                        continue
                    p = rel[list(axes)]
                    v = vel[list(axes)]
                    h = float(p @ p) - dmin * dmin
                    hdot = 2 * float(p @ v)
                    rhs = (
                        -2 * float(v @ v)
                        - (c.safety_cbf_k1 + c.safety_cbf_k2) * hdot
                        - c.safety_cbf_k1 * c.safety_cbf_k2 * h
                    )
                    row = np.zeros(3 * n)
                    for j, axis in enumerate(axes):
                        row[3 * ia + axis] = 2 * p[j]
                        row[3 * ib + axis] = -2 * p[j]
                    rows.append(row)
                    bs.append(rhs)
                    tags.append('pair')
            for i, d in enumerate(ids):
                st = states[d]
                for ax, (lo, hi) in enumerate(zip((c.x_min, c.y_min, c.z_min), (c.x_max, c.y_max, c.z_max))):
                    m = c.boundary_margin if ax == 2 else c.xy_margin()     # 2026-12-01: x/y may sit on the arena edge
                    lo += m
                    hi -= m
                    q = np.zeros(3 * n)
                    q[3 * i + ax] = 1.0
                    rows.append(q)
                    bs.append(
                        -c.safety_cbf_k1 * st.velocity[ax] - c.safety_cbf_k1 * c.safety_cbf_k2 * (st.position[ax] - lo)
                    )
                    tags.append('geo')
                    rows.append(-q)
                    bs.append(
                        c.safety_cbf_k1 * st.velocity[ax] - c.safety_cbf_k1 * c.safety_cbf_k2 * (hi - st.position[ax])
                    )
                    tags.append('geo')
                for j in range(12):
                    angle = 2 * math.pi * (j + 0.5) / 12
                    q = np.zeros(3 * n)
                    q[3 * i] = -math.cos(angle)
                    q[3 * i + 1] = -math.sin(angle)
                    rows.append(q)
                    bs.append(-c.accel_max * math.cos(math.pi / 12))
                    tags.append('accel')
            return np.vstack(rows), np.array(bs), tags

        def solve(A, b):
            def feasible(x):
                return (
                    all(low - 1e-5 <= x[k] <= high + 1e-5 for k, (low, high) in enumerate(ub))
                    and float(np.min(A @ x - b)) >= -1e-5
                )

            if feasible(target):
                return target, {'solver': 'nominal', 'iterations': 0}
            opt = minimize(
                lambda x: 0.5 * float(np.dot(wt * (x - target), x - target)),
                target,
                jac=lambda x: wt * (x - target),
                bounds=ub,
                constraints=[{'type': 'ineq', 'fun': lambda x: A @ x - b, 'jac': lambda x: A}],
                method='SLSQP',
                options={'maxiter': 70, 'ftol': 1e-8, 'disp': False},
            )
            if feasible(opt.x):
                return opt.x, {'solver': 'SLSQP', 'iterations': int(opt.nit)}
            witness = linprog(np.zeros(len(target)), A_ub=-A, b_ub=-b, bounds=ub, method='highs')
            if not witness.success or not feasible(witness.x):
                return None, {'lp': str(witness.message)}
            retry = minimize(
                lambda x: 0.5 * float(np.dot(wt * (x - target), x - target)),
                witness.x,
                jac=lambda x: wt * (x - target),
                bounds=ub,
                constraints=[{'type': 'ineq', 'fun': lambda x: A @ x - b, 'jac': lambda x: A}],
                method='SLSQP',
                options={'maxiter': 100, 'ftol': 1e-9, 'disp': False},
            )
            if feasible(retry.x):
                return retry.x, {
                    'solver': 'LP-feasible-plus-SLSQP',
                    'iterations': int(retry.nit),
                    'slsqp_warning': str(opt.message),
                }
            return witness.x, {
                'solver': 'LP-feasible-fallback',
                'iterations': int(retry.nit),
                'slsqp_warning': str(opt.message),
            }

        tier = 0
        emergency = False
        u = None
        detail = {}
        for tier in (0, 1):
            A, b, tags = build(tier)
            u, detail = solve(A, b)
            if u is not None:
                break
        if u is None:
            # TIER 2: no acceleration within the actuator envelope satisfies the pair barriers. Maximise the
            # minimum pair margin subject to the (hard) accel/box limits and the geofence rows; flag EMERGENCY.
            A, b, tags = build(1)
            soft = np.array([t != 'accel' for t in tags])
            m, dim = A.shape
            cost = np.zeros(dim + 1)
            cost[-1] = -1.0
            Aub = np.hstack([-A, np.where(soft, 1.0, 0.0).reshape(-1, 1)])
            bub = -b
            res = linprog(cost, A_ub=Aub, b_ub=bub, bounds=ub + [(-5.0, 5.0)], method='highs')
            if res.status != 0:
                raise ValueError('ACQUISITION_CBF_INFEASIBLE: even best-effort braking LP failed: ' + str(res.message))
            t_star = float(res.x[-1])
            bb = b + np.where(soft, min(t_star, 0.0) - 1e-6, 0.0)
            opt = minimize(
                lambda x: 0.5 * float(np.dot(wt * (x - target), x - target)),
                res.x[:dim],
                jac=lambda x: wt * (x - target),
                bounds=ub,
                constraints=[{'type': 'ineq', 'fun': lambda x: A @ x - bb, 'jac': lambda x: A}],
                method='SLSQP',
                options={'maxiter': 100, 'ftol': 1e-9, 'disp': False},
            )
            okp = (
                all(low - 1e-5 <= opt.x[k] <= high + 1e-5 for k, (low, high) in enumerate(ub))
                and float(np.min(A @ opt.x - bb)) >= -1e-5
            )
            u = opt.x if okp else res.x[:dim]
            detail = {'solver': f'tier2_best_effort(margin={t_star:.4f})', 'iterations': int(opt.nit)}
            tier = 2
            emergency = True
        detail['tier'] = tier
        detail['emergency'] = emergency
        # Reference governor: avoids feeding the controller a far-away nominal
        # waypoint while its acceleration is being safety-projected. A local
        # predicted target is supplied, and a normal reference is resumed only
        # after a fresh coordinated path plan.
        out = {}
        T = c.safety_reference_lead_s
        for i, d in enumerate(ids):
            s = states[d]
            acc = u[3 * i : 3 * i + 3]
            vel = s.velocity + T * acc
            sp = float(np.linalg.norm(vel))
            if sp > c.velocity_max:
                # Reference governor must respect the plan's speed envelope even if the MEASURED speed is
                # already above it (audit B3): command the clipped velocity; acceleration is the (bounded)
                # feed-forward implied by it. Position follows the trapezoidal mean velocity.
                vel = vel * (c.velocity_max / sp)
                acc = (vel - s.velocity) / T
                an = float(np.linalg.norm(acc[:2]))
                if an > c.accel_max:
                    acc[:2] *= c.accel_max / an
                acc[2] = float(np.clip(acc[2], -c.safety_z_accel_max, c.safety_z_accel_max))
            pos = s.position + T * 0.5 * (s.velocity + vel)
            # Infeasible predicted dynamics must not be silently clipped.
            if not c.inside(pos):
                raise ValueError('RECOVERY_REFERENCE_GEOFENCE')
            out[d] = Setpoint(d, pos, vel, acc, nominal[d].stamp, 0.0, 'RECOVERY')
        detail.update(
            {
                'warning_pairs': [f'{r.a}/{r.b}' for r in risks if r.warning],
                'yield_ids': sorted(brake_ids),
                'max_required_m': max((r.required_m for r in risks), default=0.0),
            }
        )
        return out, detail
