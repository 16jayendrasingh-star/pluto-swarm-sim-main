"""Simulation-stage acquisition collision supervisor.

Implements the user's Layer-1 relative-speed/uncertainty/braking distance and
second-order CBF acceleration projection.  Its mathematical *model* is not a
certificate for a Pluto aircraft: accel bounds, actuation lag, covariance,
separation/downwash and network delay need physical calibration.  The existing
controller's independently checked QP remains the final simulation command gate.

Risk assessment is separated from emergency health failure: a predictive
warning must not silently suppress the very commands needed to brake.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np
from scipy.optimize import minimize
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


class AcquisitionSafety:
    def __init__(self, cfg: PlannerConfig):
        self.c = cfg

    def assess(self, states: dict[str, DroneState], ids: list[str]) -> list[PairRisk]:
        c = self.c
        out = []
        for i, a in enumerate(ids):
            for b in ids[i+1:]:
                sa, sb = states[a], states[b]
                r = sa.position - sb.position
                v = sa.velocity - sb.velocity
                d = float(np.linalg.norm(r))
                # Relative closing velocity projected on the separating axis,
                # not the norm of relative velocity (sideways motion isn't closing).
                closing = max(0., -float(r @ v) / max(d, 1e-9))
                sig = math.hypot(sa.sigma_m, sb.sigma_m)
                hard = c.structural_sep() + c.safety_sigma_factor*sig
                # Dynamic distance: structural clearance + uncertainty + delay
                # + stopping distance (assuming an AVAILABLE relative deceleration).
                tau = c.reaction_time_s + c.control_lead_s + c.safety_extra_delay_s
                braking = closing**2/(2*c.safety_relative_brake_m_s2)
                dreq = hard + closing*tau + braking + c.safety_speed_buffer_s*closing
                horizon = c.safety_preview_s
                tstar = float(np.clip(-float(r@v)/max(float(v@v), 1e-10), 0., horizon))
                closest = float(np.linalg.norm(r+v*tstar))
                dz = abs(float(r[2]))
                xy = float(np.linalg.norm(r[:2]))
                wash = (dz < c.downwash_dz_m + c.safety_sigma_factor*sig and
                        xy < c.downwash_xy_m + c.safety_sigma_factor*sig)
                # Once inside the actual structural envelope, model-based
                # reference recovery is NOT a substitute for emergency safety.
                critical = d < hard or wash
                warning = (critical or d < dreq + c.safety_early_margin_m or
                           closest < hard + c.safety_early_margin_m or
                           d < c.planning_clearance_m + c.safety_replan_margin_m)
                out.append(PairRisk(a,b,d,closing,dreq,closest,critical,warning))
        return out

    def project(self, states: dict[str, DroneState], nominal: dict[str,Setpoint],
                ids: list[str], risks: list[PairRisk], brake_ids: set[str]):
        """QP: min sum weights*||u_i-u_nom_i||^2, s.t. CBF/geofence/accel.

        The same CBF form as the notes: h=||p_i-p_j||^2-d_req^2;
        h_ddot + (k1+k2)*h_dot + k1*k2*h >= 0.
        Dynamic d_req is frozen over this *one* optimization instant, so this
        is a protective heuristic, not a time-varying robust CBF proof.
        """
        c=self.c
        n=len(ids); mat=np.zeros((n,3)); weights=np.full(n,5.,dtype=float)
        involved={x for risk in risks if risk.warning for x in (risk.a,risk.b)}
        for i,d in enumerate(ids):
            st=states[d]
            if d in brake_ids:
                mat[i]=np.clip(-c.safety_velocity_damping*st.velocity,
                               -c.accel_max,c.accel_max)
                weights[i]=1. if d in involved else 4.
            else:
                r=nominal[d]
                u=r.acceleration + c.safety_track_kp*(r.position-st.position)+c.safety_track_kd*(r.velocity-st.velocity)
                mat[i]=u
                # Prefer preserving unaffected trajectories, always centrally
                # choosing a deterministic lower ID to have higher priority.
                weights[i]=8. if d not in involved else (2. if i%2 else 3.)
            norm=float(np.linalg.norm(mat[i]))
            if norm>c.accel_max:mat[i]*=c.accel_max/norm
        rows=[]; bs=[]
        for risk in risks:
            if not risk.warning:continue
            ia,ib=ids.index(risk.a),ids.index(risk.b)
            a,b=states[risk.a],states[risk.b]
            rel=a.position-b.position;vel=a.velocity-b.velocity
            # xyz and horizontal downwash constraints (only if vertically close).
            sep=max(risk.required_m,c.planning_clearance_m+c.safety_replan_margin_m)
            for axes,dmin in [((0,1,2),sep),
                ((0,1),max(c.downwash_xy_m+c.safety_sigma_factor*math.hypot(a.sigma_m,b.sigma_m),sep))]:
                if len(axes)==2 and abs(rel[2])>c.downwash_dz_m+c.safety_sigma_factor*math.hypot(a.sigma_m,b.sigma_m):continue
                p=rel[list(axes)];v=vel[list(axes)]
                h=float(p@p)-dmin*dmin
                hdot=2*float(p@v)
                rhs= -2*float(v@v)-(c.safety_cbf_k1+c.safety_cbf_k2)*hdot-c.safety_cbf_k1*c.safety_cbf_k2*h
                row=np.zeros(3*n)
                for j,axis in enumerate(axes):
                    row[3*ia+axis]=2*p[j]
                    row[3*ib+axis]=-2*p[j]
                rows.append(row);bs.append(rhs)
        # Acceleration CBF for geofence, zero-speed tangency not presumed.
        for i,d in enumerate(ids):
            st=states[d]
            for ax,(lo,hi) in enumerate(zip((c.x_min,c.y_min,c.z_min),(c.x_max,c.y_max,c.z_max))):
                lo+=c.boundary_margin;hi-=c.boundary_margin
                q=np.zeros(3*n);q[3*i+ax]=1.
                rows.append(q);bs.append(-c.safety_cbf_k1*st.velocity[ax]-c.safety_cbf_k1*c.safety_cbf_k2*(st.position[ax]-lo))
                rows.append(-q);bs.append(c.safety_cbf_k1*st.velocity[ax]-c.safety_cbf_k1*c.safety_cbf_k2*(hi-st.position[ax]))
            # Inscribed 12-gon in XY acceleration disk (no norm-clipping afterwards).
            for j in range(12):
                angle=2*math.pi*(j+.5)/12
                q=np.zeros(3*n);q[3*i]=-math.cos(angle);q[3*i+1]=-math.sin(angle)
                rows.append(q);bs.append(-c.accel_max*math.cos(math.pi/12))
        A=np.vstack(rows);b=np.array(bs)
        target=mat.flatten();wt=np.repeat(weights,3)
        ub=[(-c.accel_max,c.accel_max),(-c.accel_max,c.accel_max),
            (-c.safety_z_accel_max,c.safety_z_accel_max)]*n
        def feasible(x):
            return all(low-1e-5<=x[k]<=high+1e-5 for k,(low,high) in enumerate(ub)) and float(np.min(A@x-b))>=-1e-5
        if feasible(target):
            u=target;detail={'solver':'nominal','iterations':0}
        else:
            opt=minimize(lambda x: .5*float(np.dot(wt*(x-target),x-target)),
                target,jac=lambda x:wt*(x-target),bounds=ub,
                constraints=[{'type':'ineq','fun':lambda x:A@x-b,'jac':lambda x:A}],
                method='SLSQP',options={'maxiter':70,'ftol':1e-8,'disp':False})
            if not feasible(opt.x):
                raise ValueError('ACQUISITION_CBF_INFEASIBLE: '+str(opt.message))
            u=opt.x;detail={'solver':'SLSQP','iterations':int(opt.nit)}
        # Reference governor: avoids feeding the controller a far-away nominal
        # waypoint while its acceleration is being safety-projected. A local
        # predicted target is supplied, and a normal reference is resumed only
        # after a fresh coordinated path plan.
        out={}
        T=c.safety_reference_lead_s
        for i,d in enumerate(ids):
            s=states[d];acc=u[3*i:3*i+3]
            pos=s.position+T*s.velocity+.5*T*T*acc
            vel=s.velocity+T*acc
            # Infeasible predicted dynamics must not be silently clipped.
            if not c.inside(pos):raise ValueError('RECOVERY_REFERENCE_GEOFENCE')
            out[d]=Setpoint(d,pos,vel,acc,nominal[d].stamp,0.,'RECOVERY')
        detail.update({'warning_pairs':[f'{r.a}/{r.b}' for r in risks if r.warning],
                       'yield_ids':sorted(brake_ids),'max_required_m':max((r.required_m for r in risks),default=0.)})
        return out,detail
