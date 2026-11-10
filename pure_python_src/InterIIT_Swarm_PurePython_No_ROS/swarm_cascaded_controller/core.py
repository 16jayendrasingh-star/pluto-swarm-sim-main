"""Hardware-independent offboard cascaded controller and coupled swarm safety.

Experimental preview only; never connect without validated actuation, onboard failsafe,
latency bounds, independent interlock, and hardware characterization.
All positions, velocities and accelerations are WORLD ENU (map), in SI units.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, Optional
import math
import numpy as np
from scipy.optimize import minimize

G = 9.80665


def v3(x):
    y = np.asarray(x, dtype=float)
    if y.shape != (3,) or not np.isfinite(y).all():
        raise ValueError('Expected finite 3-vector')
    return y


def limit_norm(v, m):
    n = float(np.linalg.norm(v))
    return v.copy() if n <= m else v*(m/max(n, 1e-12))


def wrap(x):
    return (x + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class State:
    drone_id: str
    p: np.ndarray
    v: np.ndarray
    stamp: float  # predicted estimate time; may be in future relative to receive time
    receive_stamp: float
    sigma: float  # maximum POSITION std in XYZ
    flight_ready: bool = True
    status: str = 'TRACKING'
    vel_sigma: float = 0.05  # derived from twist covariance; conservative std in m/s

    def __post_init__(self):
        object.__setattr__(self, 'p', v3(self.p))
        object.__setattr__(self, 'v', v3(self.v))
        if (not math.isfinite(self.stamp) or not math.isfinite(self.receive_stamp)
                or not math.isfinite(self.sigma) or self.sigma < 0
                or not math.isfinite(self.vel_sigma) or self.vel_sigma < 0):
            raise ValueError('Invalid state quality/time')

    def at(self, t, max_forward=0.18):
        dt = t-self.stamp
        if dt < -0.005 or dt > max_forward:
            raise ValueError('Estimator timestamp not aligned with actuation time')
        # Future-dated state already predicted by GCS: do NOT apply second command-delay extrapolation.
        # Reject an estimate substantially LATER than actuation time; never use a later pose as an earlier pose.
        return self.p+max(0., dt)*self.v

    def uncertainty_at(self,t,accel_noise=0.6,clock_sigma=0.005):
        # Conservative bound when pose/twist cross covariance is unavailable in Odometry.
        dt=max(0.,t-self.stamp)
        return self.sigma + dt*self.vel_sigma + .5*accel_noise*dt*dt + clock_sigma*float(np.linalg.norm(self.v))


@dataclass(frozen=True)
class Reference:
    drone_id: str
    p: np.ndarray
    v: np.ndarray
    a: np.ndarray
    stamp: float  # exact intended execution timestamp, ROS MultiDOF header.stamp
    receive_stamp: float

    def __post_init__(self):
        for k in ('p', 'v', 'a'):
            object.__setattr__(self, k, v3(getattr(self,k)))


@dataclass(frozen=True)
class Heading:
    yaw: float
    stamp: float
    receive_stamp: float


@dataclass
class Config:
    pos_kp: np.ndarray = field(default_factory=lambda: np.array([1.25,1.25,1.15]))  # 1/s
    pos_ki: np.ndarray = field(default_factory=lambda: np.zeros(3))
    vel_kp: np.ndarray = field(default_factory=lambda: np.array([2.1,2.1,1.8]))  # 1/s
    # Velocity-loop integral (hover/thrust trim, tilt trim, wind). 1/s^2.
    # NOTE: bench-tuned on a stand-in plant (Ti = kp/ki ~ 4 s); MUST be re-tuned on hardware.
    vel_ki: np.ndarray = field(default_factory=lambda: np.array([0.5,0.5,0.5]))
    vel_kd: np.ndarray = field(default_factory=lambda: np.zeros(3)) # optional measured-accel D; disabled until noise calibrated
    # Independent update cadence: outer 10 Hz / inner 50 Hz (initial design, not tuned).
    outer_hz: float = 10.0
    inner_hz: float = 50.0
    max_inner_gap_s: float = 0.050  # deadline/interruption guard; never silently clip actual dt
    max_outer_gap_s: float = 0.160
    outer_schedule_tolerance_s: float = 0.001
    # Integrator bleed ONLY for a drone that is itself saturated / modified by safety.
    # (was 0.19 s and applied swarm-wide, which erased trim within a second of any intervention)
    integral_decay_tau_s: float = 5.0
    # Authority of the velocity integrator, as an ACCELERATION contribution (m/s^2).
    # The old clip limited the integral STATE (0.30 m) -> only 0.036 m/s^2 = 2.7 RC counts of trim.
    int_accel_limit_xy: float = 0.25
    int_accel_limit_z: float = 0.30
    # Integrators survive short blocks / phase changes (they hold plant trim); cleared if idle longer.
    integral_keep_s: float = 1.0
    derivative_filter_tau_s: float = 0.06
    prediction_accel_sigma: float = 0.6
    prediction_clock_sigma_s: float = 0.005
    integral_limit: float = 0.30
    # Planner V2 limits. Start conservative, tune ONLY after calibration.
    max_vel: float = 0.55
    max_accel_xy: float = 0.70
    max_accel_z: float = 0.55
    min_xyz: tuple = (-2.78,-2.78,0.42)
    max_xyz: tuple = (2.78,2.78,2.18)
    # LAST-RESORT hard separation + margin (planner physical_sep_m=0.35 + 0.07). It must stay well
    # below the planner's slot spacing (line 0.56 m, circle chord >= 0.578 m): with the old 0.50
    # the controller blocked a swarm sitting exactly on the planner's slots once sigma >= 1.5 cm.
    nominal_sep: float = 0.42
    command_quantization_margin_m: float = 0.004
    uncertainty_k: float = 3.0
    delay_uncertainty_s: float = 0.015
    prediction_horizon_s: float = 0.40
    actuator_lag_s: float = 0.025
    max_extrapolation_s: float = 0.18
    max_packet_age_s: float = 0.15
    max_reference_age_s: float = 0.12
    max_heading_age_s: float = 0.15
    # Must be consistent with nominal_sep and formation spacing:
    # spacing - nominal_sep >= uncertainty_k*hypot(sigma,sigma)  ->  sigma <= ~3 cm for 0.56 m spacing.
    max_sigma_m: float = 0.03
    intended_command_delay_s: float = 0.03 # measured/estimated; not a Pluto specification
    dt_min_s: float = 0.003
    dt_max_s: float = 0.050  # retained for compatibility; enforced as a gap limit
    max_tilt_rad: float = math.radians(12.0)
    # NOT hardware calibrations: preview mapping ONLY
    hover_rc: float = 1500.0
    hover_rc_overrides: dict = field(default_factory=dict) # calibrated per-drone values, NOT default assumptions
    rc_per_rad_roll: float = 350.0
    rc_per_rad_pitch: float = 350.0
    rc_per_radps_yaw: float = 100.0
    rc_per_mps2_thrust: float = 75.0
    roll_sign: float = 1.0
    pitch_sign: float = 1.0
    yaw_sign: float = 1.0
    yaw_kp: float = 1.7
    yaw_rate_max: float = 0.7
    rc_min: int = 1150
    rc_max: int = 1850
    # geometric proximity / downwash; enforce XY clearance if vertical paths can overlap
    downwash_vertical_m: float = 0.80
    safe_coast_s: float = 0.0
    qp_max_iter: int = 65
    qp_ftol: float = 1e-7
    constraint_tol: float = 1e-5
    allowed_execution_mismatch_s: float = 0.07
    require_flight_ready: bool = True
    # Half-count of RC rounding. Used to TIGHTEN the safety QP so the post-quantization re-check
    # cannot fail merely because the QP solution sits on a constraint boundary.
    quantization_tighten: bool = True

    def __post_init__(self):
        for k in ('pos_kp','pos_ki','vel_kp','vel_ki','vel_kd'):
            setattr(self,k,v3(getattr(self,k)))
        if (not math.isfinite(self.outer_hz) or not math.isfinite(self.inner_hz)
                or self.outer_hz<=0 or self.inner_hz<self.outer_hz
                or abs(self.inner_hz/self.outer_hz-round(self.inner_hz/self.outer_hz))>1e-6):
            raise ValueError('Outer/inner Hz must form a positive integer rate ratio')
        if (self.max_inner_gap_s<=1/self.inner_hz or self.max_outer_gap_s<=1/self.outer_hz
                or self.dt_min_s<=0 or self.dt_min_s>=1/self.inner_hz
                or self.integral_decay_tau_s<=0 or self.max_extrapolation_s<=0
                or self.intended_command_delay_s<0 or self.max_packet_age_s<=0):
            raise ValueError('Invalid timing or latency limits')


@dataclass
class Command:
    drone_id: str
    accel: np.ndarray
    tilt_roll: float
    tilt_pitch: float
    yaw_rate: float
    thrust_over_mass: float
    rc: tuple[int,int,int,int]  # roll, pitch, yaw, throttle (candidate only)
    predicted_quantized_accel: np.ndarray # inversion of PREVIEW RC mapping (not a measured plant response)


@dataclass
class Result:
    status: str
    commands: dict[str, Command]
    reason: str = ''
    diagnostics: dict = field(default_factory=dict)


class CoupledSafety:
    """Linearized, sampled prospective clearance constraints + SLSQP QP projection.

    This is NOT a proof of physical collision avoidance: uncertainty bounds and
    plant response must be measured; an external safety supervisor is mandatory.
    """
    def __init__(self,cfg:Config):
        self.c=cfg

    def _quant_bound(self,n):
        """Per-component worst-case world-acceleration error from rounding RC to integers
        (half a count): tilt error ~ T*dphi*sqrt(2) in xy, thrust error in z."""
        c=self.c
        dphi=0.5/min(c.rc_per_rad_roll,c.rc_per_rad_pitch)
        qxy=1.05*(G+c.max_accel_z)*math.sqrt(2.0)*dphi
        qz=1.05*0.5/c.rc_per_mps2_thrust
        return np.tile(np.array([qxy,qxy,qz]),n)

    def _constraints(self, ids, pos, vel, sigma):
        c=self.c; n=len(ids); dim=3*n
        rows=[];bs=[];tags=[]
        # Use fixed global execution time for all drones, then sample future positions.
        # Linearized half-space constraints are convex in candidate acceleration.
        ts=(0.10,0.22,c.prediction_horizon_s)
        for i in range(n):
            for j in range(i+1,n):
                r=pos[i]-pos[j]; vrel=vel[i]-vel[j]
                uncertainty=c.uncertainty_k*math.hypot(sigma[i],sigma[j])
                delay_buffer=c.delay_uncertainty_s*(np.linalg.norm(vel[i])+np.linalg.norm(vel[j]))
                clearance=c.nominal_sep+c.command_quantization_margin_m+uncertainty+delay_buffer
                if np.linalg.norm(r) < clearance-1e-7:
                    raise ValueError(f'ALREADY_UNSAFE_PAIR {ids[i]}/{ids[j]} dist={np.linalg.norm(r):.3f}m < required {clearance:.3f}m (sep {c.nominal_sep}+3sigma)')
                for plane in ('xyz','xy'):
                    if plane=='xy':
                        if abs(r[2])-abs(vrel[2])*c.prediction_horizon_s > c.downwash_vertical_m+uncertainty:
                            continue
                        dims=(0,1)
                    else:
                        dims=(0,1,2)
                    rd=r[list(dims)]; vd=vrel[list(dims)]
                    if plane=='xy' and np.linalg.norm(rd)<clearance-1e-7:
                        raise ValueError(f'ALREADY_UNSAFE_DOWNWASH {ids[i]}/{ids[j]} xy={np.linalg.norm(rd):.3f}m < required {clearance:.3f}m')
                    # Broadphase: skip if a collision could not occur within our bounded horizon.
                    if np.linalg.norm(rd) > clearance + np.linalg.norm(vd)*c.prediction_horizon_s + c.max_accel_xy*c.prediction_horizon_s**2 + 0.10:
                        continue
                    nd=rd / max(np.linalg.norm(rd),1e-12)
                    for t in ts:
                        te=max(0.,t-c.actuator_lag_s)
                        coeff=0.5*te*te
                        row=np.zeros(dim)
                        for k,ax in enumerate(dims):
                            row[3*i+ax]=coeff*nd[k]
                            row[3*j+ax]=-coeff*nd[k]
                        rhs=clearance - float(np.dot(nd,rd+vd*t))
                        rows.append(row);bs.append(rhs);tags.append(f'{ids[i]}/{ids[j]}:{plane}:{t}')
        # Geofence inequalities on predicted position at each horizon step.
        for i in range(n):
            for ax in range(3):
                lower=float(c.min_xyz[ax])+c.uncertainty_k*sigma[i]
                upper=float(c.max_xyz[ax])-c.uncertainty_k*sigma[i]
                if not lower<=pos[i,ax]<=upper:
                    raise ValueError(f'GEOFENCE_CURRENT {ids[i]}')
                for t in ts:
                    te=max(0.,t-c.actuator_lag_s)
                    coeff=0.5*te*te
                    if coeff<=0:continue
                    row=np.zeros(dim);row[3*i+ax]=coeff
                    rows.append(row);bs.append(lower-pos[i,ax]-vel[i,ax]*t);tags.append('geofence_low')
                    rows.append(-row);bs.append(pos[i,ax]+vel[i,ax]*t-upper);tags.append('geofence_high')
            # Inscribed polygon approximating XY acceleration disk: prevents downstream norm clipping.
            sides=16
            for k in range(sides):
                angle=2*math.pi*(k+0.5)/sides
                row=np.zeros(dim)
                row[3*i]= -math.cos(angle)
                row[3*i+1]= -math.sin(angle)
                rows.append(row);bs.append(-c.max_accel_xy*math.cos(math.pi/sides));tags.append('accel_xy')
        A=np.vstack(rows) if rows else np.empty((0,dim))
        return A,np.array(bs,dtype=float),tags

    def constraints(self,ids,pos,vel,sigma,tighten=False):
        """A x >= b. With tighten=True each row is shrunk by the worst-case effect of RC
        quantization (sum_j |A_ij| q_j), so a QP solution stays feasible after rounding."""
        A,b,tags=self._constraints(ids,pos,vel,sigma)
        if tighten and len(b):
            b=b+np.abs(A)@self._quant_bound(len(ids))
        return A,b,tags

    def project(self, ids, pos, vel, sigma, nominal):
        c=self.c;n=len(ids); d=3*n
        A,b,tags=self.constraints(ids,pos,vel,sigma,tighten=c.quantization_tighten)
        u0=nominal.reshape(d)
        bounds=[]
        for _ in range(n):
            bounds.extend([(-c.max_accel_xy,c.max_accel_xy),(-c.max_accel_xy,c.max_accel_xy),(-c.max_accel_z,c.max_accel_z)])
        low=np.array([x[0] for x in bounds]);high=np.array([x[1] for x in bounds])
        def feasible(x):
            return np.all(x<=high+c.constraint_tol) and np.all(x>=low-c.constraint_tol) and (not len(b) or np.min(A@x-b)>=-c.constraint_tol)
        if feasible(u0):return nominal.copy(),False,{'constraints':len(b),'solver':'fast_path'}
        start=np.clip(u0,low,high)
        r=minimize(lambda x: 0.5*np.dot(x-u0,x-u0),start,
                   jac=lambda x:x-u0,bounds=bounds,
                   constraints=[{'type':'ineq','fun':lambda x:A@x-b,'jac':lambda x:A}],
                   method='SLSQP',options={'maxiter':c.qp_max_iter,'ftol':c.qp_ftol,'disp':False})
        if not feasible(r.x):
            residual=float(np.min(A@r.x-b)) if len(b) else 0.
            raise ValueError(f'QP_INFEASIBLE status={r.message} residual={residual:.4f}')
        return r.x.reshape((n,3)),True,{'constraints':len(b),'solver':'SLSQP','success':bool(r.success),'iterations':int(r.nit),'max_violation':float(min(0.,np.min(A@r.x-b)))}

    def verify(self, ids, pos, vel, sigma, accel):
        # Small tolerance accounts only for integer RC quantization in the
        # UNCALIBRATED model. Physical motor uncertainty is not included.
        if (np.any(np.linalg.norm(accel[:,:2],axis=1)>self.c.max_accel_xy+0.02)
                or np.any(np.abs(accel[:,2])>self.c.max_accel_z+0.02)):
            raise ValueError('POST_MAPPING_ACCEL_ENVELOPE_VIOLATION')
        A,b,_=self._constraints(ids,pos,vel,sigma)
        if len(b) and float(np.min(A@accel.flatten()-b)) < -self.c.constraint_tol:
            raise ValueError('POST_MAPPING_SAFETY_VIOLATION')


class SwarmController:
    def __init__(self,cfg:Optional[Config]=None):
        self.cfg=cfg or Config()
        self.safety=CoupledSafety(self.cfg)
        self.int_p:Dict[str,np.ndarray]={}
        self.int_v:Dict[str,np.ndarray]={}
        self.last_t:Optional[float]=None
        self.last_outer_t:Optional[float]=None
        self.next_outer_due:Optional[float]=None
        self.held_position_correction:Dict[str,np.ndarray]={}
        self.outer_update_count=0
        self.inner_update_count=0
        self.last_phase:Optional[str]=None
        self.held_yaw:Dict[str,float]={}
        self.last_velocity:Dict[str,np.ndarray]={}
        self.filtered_measured_accel:Dict[str,np.ndarray]={}
        self.last_good_t:Optional[float]=None   # last time the integrators were valid

    def reset(self,keep_trim:bool=False):
        """keep_trim=True: timing/held-output state is dropped but the integrators (plant trim)
        and the yaw hold survive; they are cleared by step() if no good tick for integral_keep_s."""
        self.last_t=None
        self.last_outer_t=None;self.next_outer_due=None
        self.held_position_correction.clear()
        self.last_velocity.clear();self.filtered_measured_accel.clear()
        if not keep_trim:
            self.int_p.clear();self.int_v.clear();self.held_yaw.clear();self.last_good_t=None
        self.last_phase=None

    def _command(self,drone_id,accel,yaw,yaw_ref):
        c=self.cfg
        # R = Rz(yaw) Ry(pitch) Rx(roll), body FLU. The desired thrust vector is m(a + ge_z).
        w=accel+np.array([0.,0.,G]);T=float(np.linalg.norm(w))
        cy=math.cos(yaw);sy=math.sin(yaw)
        bx=cy*w[0]+sy*w[1];by=-sy*w[0]+cy*w[1]
        phi=math.asin(float(np.clip(-by/T,-1.,1.)))
        theta=math.atan2(bx,w[2])
        if max(abs(phi),abs(theta))>c.max_tilt_rad+1e-9:
            raise ValueError('ATTITUDE_LIMIT - command would saturate')
        yawrate=float(np.clip(c.yaw_kp*wrap(yaw_ref-yaw),-c.yaw_rate_max,c.yaw_rate_max))
        raw=np.array([1500+c.roll_sign*c.rc_per_rad_roll*phi,
                      1500+c.pitch_sign*c.rc_per_rad_pitch*theta,
                      1500+c.yaw_sign*c.rc_per_radps_yaw*yawrate,
                      float(c.hover_rc_overrides.get(drone_id,c.hover_rc))+c.rc_per_mps2_thrust*(T-G)],dtype=float)
        if not np.all(np.isfinite(raw)) or np.any(raw<c.rc_min) or np.any(raw>c.rc_max):
            raise ValueError('RC_SATURATION - calibration/flight envelope invalid')
        # Quantize to actual RC integer values, then invert the *nominal* mapping
        # so final safety checks include integer quantization. This is still
        # NOT a validated motor/plant response model.
        rc=tuple(int(round(v)) for v in raw)
        phi_q=(rc[0]-1500)/(c.roll_sign*c.rc_per_rad_roll)
        theta_q=(rc[1]-1500)/(c.pitch_sign*c.rc_per_rad_pitch)
        hover=float(c.hover_rc_overrides.get(drone_id,c.hover_rc))
        Tq=G+(rc[3]-hover)/c.rc_per_mps2_thrust
        vx=Tq*math.sin(theta_q)*math.cos(phi_q)
        vy=-Tq*math.sin(phi_q)
        vz=Tq*math.cos(theta_q)*math.cos(phi_q)
        aq=np.array([cy*vx-sy*vy,sy*vx+cy*vy,vz-G])
        return Command(drone_id,accel.copy(),phi,theta,yawrate,T,rc,aq)

    def step(self,now:float, states:dict[str,State], refs:dict[str,Reference],
             headings:dict[str,Heading], phase:str='WAVE') -> Result:
        c=self.cfg
        def block(msg):
            # A rejected cycle must not leave an old velocity setpoint or a large
            # unintegrated dt to be silently reused after recovery. Trim (integrators) is kept
            # for short interruptions so one late tick does not discard the learned hover trim.
            self.reset(keep_trim=True)
            return Result('BLOCKED',{},msg)
        if not refs:return block('NO_PLANNER_REFERENCES')
        ids=sorted(refs)
        if not all(d in states and d in headings for d in ids):return block('MISSING_STATE_OR_HEADING')
        if not (4<=len(ids)<=10):return block('REQUIRES_4_TO_10_DRONES')
        if self.last_phase is not None and self.last_phase!=phase:
            self.reset(keep_trim=True)  # held position output re-initialises; trim and yaw hold kept
        self.last_phase=phase
        if self.last_good_t is not None and now-self.last_good_t>c.integral_keep_s:
            self.int_p.clear();self.int_v.clear();self.held_yaw.clear();self.last_good_t=None
        t_exec=now+c.intended_command_delay_s
        # V2 planner header stamp is the intended execution time: reject too-early/late refs.
        if max(abs(refs[d].stamp-t_exec) for d in ids)>c.allowed_execution_mismatch_s:
            return block('REFERENCE_EXECUTION_TIME_MISMATCH')
        if any(now-refs[d].receive_stamp>c.max_reference_age_s or now-refs[d].receive_stamp < -0.05 for d in ids):
            return block('REFERENCE_STALE')
        if c.require_flight_ready and any(not states[d].flight_ready for d in ids):
            return block('ESTIMATOR_NOT_FLIGHT_READY')
        if any(states[d].status not in ('TRACKING','PREDICTED') for d in ids):return block('ESTIMATOR_UNHEALTHY')
        if any(states[d].sigma>c.max_sigma_m for d in ids):return block('ESTIMATOR_UNCERTAIN')
        if any(now-states[d].receive_stamp>c.max_packet_age_s or now-headings[d].receive_stamp>c.max_heading_age_s for d in ids):
            return block('STATE_OR_YAW_STALE')
        if any(not math.isfinite(headings[d].yaw) or not math.isfinite(headings[d].stamp) for d in ids):
            return block('INVALID_YAW')
        # No demand to use estimator quaternion: its orientation is a deliberate dummy.
        if any(abs(t_exec-headings[d].stamp)>c.max_heading_age_s+c.intended_command_delay_s for d in ids):
            return block('HEADING_TIME_MISMATCH')
        try:
            pos=np.stack([states[d].at(t_exec,c.max_extrapolation_s) for d in ids])
        except ValueError as ex:return block(str(ex))
        vel=np.stack([states[d].v for d in ids])
        sig=np.array([states[d].uncertainty_at(t_exec,c.prediction_accel_sigma,
                                    c.prediction_clock_sigma_s) for d in ids])
        # The inner loop runs at the caller's 50 Hz cadence. The outer loop is
        # scheduled by the actual clock, not by counting calls, to avoid drift.
        if self.last_t is None:
            dt=0.0
        else:
            dt=now-self.last_t
            if not math.isfinite(dt) or dt<=0:
                return block('CONTROL_CLOCK_NOT_MONOTONIC')
            if dt<c.dt_min_s:
                return block('CONTROL_LOOP_TOO_FAST')
            if dt>min(c.dt_max_s,c.max_inner_gap_s):
                return block('CONTROL_LOOP_GAP')
        outer_due=(self.next_outer_due is None or
                   now+c.outer_schedule_tolerance_s>=self.next_outer_due)
        dt_outer=0.0
        if outer_due and self.last_outer_t is not None:
            dt_outer=now-self.last_outer_t
            if dt_outer>c.max_outer_gap_s or dt_outer<=0:
                return block('OUTER_LOOP_GAP')
        # The setpoint correction is held, but the planner's 50 Hz velocity
        # feedforward is never held: this keeps the traveling-wave reference live.
        if not outer_due and any(d not in self.held_position_correction for d in ids):
            return block('POSITION_HOLD_UNINITIALIZED')
        self.last_t=now
        if outer_due:
            self.last_outer_t=now
            if self.next_outer_due is None:
                self.next_outer_due=now+1/c.outer_hz
            else:
                while self.next_outer_due<=now+c.outer_schedule_tolerance_s:
                    self.next_outer_due+=1/c.outer_hz
            self.outer_update_count+=1
        self.inner_update_count+=1
        nom=[];ep={};ev={};saturated={}
        try:
            for i,d in enumerate(ids):
                r=refs[d]; p=pos[i]; v=vel[i]
                # Predicted execution reference at r.stamp. Small <70ms mismatch
                # adjusted by local Taylor model, without changing phase identity.
                tau=t_exec-r.stamp
                pt=r.p+r.v*tau+.5*r.a*tau*tau
                vt=r.v+r.a*tau
                position_error=pt-p
                if outer_due:
                    self.held_position_correction[d]=(c.pos_kp*position_error +
                        c.pos_ki*self.int_p.get(d,np.zeros(3)))
                vp=vt+self.held_position_correction[d]
                sat_v=bool(np.linalg.norm(vp)>c.max_vel)
                vp=limit_norm(vp,c.max_vel)
                velocity_error=vp-v
                # Optional D on MEASURED velocity, filtered. No derivative kick from reference steps.
                # With D gain at zero (default), this term is disabled in noisy vision tests.
                prev=self.last_velocity.get(d)
                prev_da=self.filtered_measured_accel.get(d,np.zeros(3))
                if prev is None or dt==0:
                    acc_meas_f=np.zeros(3)
                else:
                    alpha=math.exp(-dt/max(c.derivative_filter_tau_s,1e-3))
                    acc_meas_f=alpha*prev_da+(1-alpha)*(v-prev)/dt
                self.filtered_measured_accel[d]=acc_meas_f
                self.last_velocity[d]=v.copy()
                aa=r.a+c.vel_kp*velocity_error+c.vel_ki*self.int_v.get(d,np.zeros(3))-c.vel_kd*acc_meas_f
                sat_a=bool(np.linalg.norm(aa[:2])>c.max_accel_xy or abs(aa[2])>c.max_accel_z)
                aa[:2]=limit_norm(aa[:2],c.max_accel_xy)
                aa[2]=float(np.clip(aa[2],-c.max_accel_z,c.max_accel_z))
                nom.append(aa);ep[d]=position_error;ev[d]=velocity_error
                saturated[d]=sat_v or sat_a
            requested=np.stack(nom)
            safe,modified,diag=self.safety.project(ids,pos,vel,sig,requested)
            # Which drones did safety ACTUALLY change? Only those must stop integrating.
            touched=[bool(np.linalg.norm(safe[i]-requested[i])>1e-6) for i in range(len(ids))]
            # Safety solution must fit actuator envelope BEFORE publishing.
            commands={}
            for i,d in enumerate(ids):
                hd=headings[d];self.held_yaw.setdefault(d,hd.yaw)
                commands[d]=self._command(d,safe[i],hd.yaw,self.held_yaw[d])
            # Recheck prospective constraints using *quantized RC preview* inversion.
            # Actual actuator nonlinearities, delays and tilt tracking are NOT proven.
            self.safety.verify(ids,pos,vel,sig,np.stack([commands[d].predicted_quantized_accel for d in ids]))
            decay=math.exp(-dt/c.integral_decay_tau_s) if dt>0 else 1.0
            # Clip the integral so that its ACCELERATION contribution is bounded (not its raw state).
            ilim_v=np.array([c.int_accel_limit_xy,c.int_accel_limit_xy,c.int_accel_limit_z])/np.maximum(c.vel_ki,1e-9)
            for i,d in enumerate(ids):
                can_integrate=(dt>0 and phase in ('ACQUIRE','WAVE','COMPLETE')
                    and not touched[i] and not saturated[d])
                if can_integrate:
                    if outer_due and dt_outer>0:
                        self.int_p[d]=np.clip(self.int_p.get(d,np.zeros(3))+ep[d]*dt_outer,
                                              -c.integral_limit,c.integral_limit)
                    self.int_v[d]=np.clip(self.int_v.get(d,np.zeros(3))+ev[d]*dt,-ilim_v,ilim_v)
                else:
                    # Only a drone that is itself saturated / altered by safety bleeds slowly.
                    self.int_p[d]=decay*self.int_p.get(d,np.zeros(3))
                    self.int_v[d]=decay*self.int_v.get(d,np.zeros(3))
            self.last_good_t=now
            diag.update({'modified_by_safety':modified,'n':len(ids),'t_exec':t_exec,
                         'min_distance_m':min(float(np.linalg.norm(pos[i]-pos[j]))
                                           for i in range(len(ids)) for j in range(i+1,len(ids))),
                         'max_position_error_m':max(float(np.linalg.norm(ep[d])) for d in ids),
                         'position_outer_updated':outer_due,'outer_hz':c.outer_hz,
                         'inner_hz':c.inner_hz,'dt_inner_s':dt,
                         'dt_outer_s':dt_outer if outer_due else None,
                         'outer_updates_total':self.outer_update_count,
                         'inner_updates_total':self.inner_update_count,
                         'max_state_prediction_s':max(t_exec-states[d].stamp for d in ids),
                         'max_state_uncertainty_m':float(max(sig))})
            return Result('SAFE_CANDIDATE',commands,diagnostics=diag)
        except (ValueError,RuntimeError) as ex:
            return block(str(ex))
