"""v4 RE-RUN of the AUDIT DIAGNOSTIC (auditor's addition, adapted: the v4 controller never raises on an unrecoverable pair, it returns a flagged tier-2 braking command, so the run is NOT stopped at the first 'block' and an optional independent FaultSupervisor can be placed in the loop): head-on conflict through the REAL SwarmController (PID + CoupledSafety QP)
driving the project's REAL 6-DoF RigidBodyQuad, with the planner deliberately blind to the conflict.
Models 'two drones approaching too quickly' / tracking blunder: only the safety filter stands between them.
Sensing model (explicit, auditor-defined): estimate = truth(t-L) extrapolated by its own velocity to t+0.03, + Gaussian noise.
"""
import sys, math, json, collections
import numpy as np
import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from swarm_simulation.rigid_body import RigidBodyQuad, QuadParameters, G
from swarm_cascaded_controller.core import SwarmController, Config, State, Reference, Heading
from swarm_cascaded_controller.supervisor import FaultSupervisor, SupervisorConfig, SupervisorInput
from types import SimpleNamespace


def run(vs=0.3, L=0.0, rc_delay=0.0, pos_sd=0.0, vel_sd=0.0, seed=0, seconds=7.0, sep0=2.6, vertical_offset=0.0, hold_after_block=1.0, verbose=False, use_supervisor=False):
    rng = np.random.default_rng(seed)
    q = QuadParameters().validate()
    cfg = Config(hover_rc=q.assumed_hover_rc, rc_per_rad_roll=q.rc_per_rad, rc_per_rad_pitch=q.rc_per_rad, rc_per_mps2_thrust=q.rc_per_mps2)
    ctl = SwarmController(cfg)
    ids = ['A', 'B', 'C', 'D']
    home = {'A': np.array([-sep0 / 2, 0, 0.9]), 'B': np.array([sep0 / 2, 0, 0.9 + vertical_offset]),
            'C': np.array([0, 2.2, 0.9]), 'D': np.array([0, -2.2, 0.9])}
    bodies = {d: RigidBodyQuad(home[d], q=q) for d in ids}
    w_h = math.sqrt(q.mass_kg * G / 4 / q.k_thrust)
    for b in bodies.values():
        b.motors[:] = w_h; b.armed = True
    dt = 0.01; start = 100.0
    hist = collections.deque(maxlen=400)
    pend = collections.deque()
    stat = collections.Counter(); first_block = None; reasons = collections.Counter()
    mind = 9.0; mind_t = None; qp_calls = 0
    last_rc = {d: (1500, 1500, 1500, 1500) for d in ids}
    steps = int(seconds / dt); blocked_at_step = None
    traj = []
    sup = FaultSupervisor(ids, SupervisorConfig(area=(-9, 9, -9, 9))) if use_supervisor else None
    sup_first = None; ctl_phase = 'WAVE'; last_diag = None
    for k in range(steps):
        t = k * dt; now = start + t
        hist.append((t, {d: bodies[d].p.copy() for d in ids}, {d: bodies[d].v.copy() for d in ids}))
        if k % 2 == 0:
            # reference: A moves +x, B moves -x with smooth start (1.0 s quintic velocity ramp); blind to each other
            refs = {}; states = {}; heads = {}
            t_ex = now + cfg.intended_command_delay_s
            for d in ids:
                p = home[d].copy(); v = np.zeros(3); a = np.zeros(3)
                if d in ('A', 'B'):
                    sign = 1.0 if d == 'A' else -1.0
                    # quintic velocity ramp s(u)=10u^3-15u^4+6u^5 over 1 s; distance integral S(u)=2.5u^4-3u^5+u^6; evaluated at t_ex
                    te = t + cfg.intended_command_delay_s; ue = min(te, 1.0)
                    se = 10 * ue ** 3 - 15 * ue ** 4 + 6 * ue ** 5; sde = 30 * ue ** 2 - 60 * ue ** 3 + 30 * ue ** 4 if te < 1.0 else 0.0
                    v = np.array([sign * vs * se, 0, 0]); a = np.array([sign * vs * sde, 0, 0])
                    Ue = min(te, 1.0); Se = 2.5 * Ue ** 4 - 3 * Ue ** 5 + Ue ** 6
                    p = home[d] + np.array([sign * vs * (Se + max(0.0, te - 1.0)), 0, 0])
                refs[d] = Reference(d, p, v, a, t_ex, now)
                # sensing: truth at (t-L) extrapolated by its velocity to t+0.03, + noise
                tl = t - L
                old = next(((tt, pp, vv) for tt, pp, vv in reversed(hist) if tt <= tl + 1e-9), hist[0])
                pm = old[1][d] + old[2][d] * (t + cfg.intended_command_delay_s - old[0])
                vm = old[2][d]
                if pos_sd > 0: pm = pm + rng.normal(0, pos_sd, 3)
                if vel_sd > 0: vm = vm + rng.normal(0, vel_sd, 3)
                states[d] = State(d, pm, vm, t_ex, now, 0.02, True, 'TRACKING', 0.05)
                heads[d] = Heading(0., now, now)
            ctl_phase = 'WAVE'
            if sup is not None:
                est = {d: SimpleNamespace(position=states[d].p, velocity=states[d].v, pos_sigma=np.array([0.02]*3), status='TRACKING') for d in ids}
                dec = sup.update(SupervisorInput(now, 'WAVE', est, {d: now for d in ids}, last_diag, None, None, {d: True for d in ids}))
                if dec.swarm_mode != 'CONTINUE':
                    if sup_first is None: sup_first = t
                    refs = {d: Reference(d, *dec.overrides[d], t_ex, now) if d in dec.overrides else Reference(d, est[d].position.copy(), np.zeros(3), np.zeros(3), t_ex, now) for d in ids}
                    ctl_phase = dec.controller_phase
            res = ctl.step(now, states, refs, heads, ctl_phase)
            last_diag = res.diagnostics if res.status == 'SAFE_CANDIDATE' else None
            if res.status == 'SAFE_CANDIDATE' and res.diagnostics.get('emergency'): stat['EMERGENCY_TICKS'] += 1
            stat[res.status] += 1
            if res.status == 'SAFE_CANDIDATE':
                for d in ids:
                    pend.append((t + (rc_delay if k > 0 else 0.0), d, res.commands[d].rc))  # first command applied immediately: avoids a harness artifact (undefined RC before first packet)
            else:
                reasons[res.reason.split(' ')[0].split(':')[0][:40]] += 1
                if first_block is None:
                    first_block = t; blocked_at_step = k
        while pend and pend[0][0] <= t + 1e-9:
            _, d, rc = pend.popleft(); last_rc[d] = rc; bodies[d].set_rc(rc)
        for d in ids: bodies[d].step(dt)
        dd = float(np.linalg.norm(bodies['A'].p - bodies['B'].p))
        if dd < mind: mind = dd; mind_t = t
        if k % 10 == 0: traj.append((round(t, 2), round(dd, 3)))
        if blocked_at_step is not None and (k - blocked_at_step) * dt >= hold_after_block: break
    return dict(use_supervisor=use_supervisor, supervisor_first_action_t=sup_first, supervisor_mode=None if sup is None else sup.swarm_mode, collision_lt_0p20=bool(mind < 0.20), vs=vs, L=L, rc_delay=rc_delay, pos_sd=pos_sd, vel_sd=vel_sd, min_sep=round(mind, 4), at=round(mind_t, 2) if mind_t is not None else None,
                status=dict(stat), first_block_t=first_block, reasons=dict(reasons), traj=traj if verbose else None)


if __name__ == '__main__':
    out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'validation', 'v4_results')
    os.makedirs(out, exist_ok=True)
    rows = []
    for sup_on in (False, True):
        for vs in (0.15, 0.30, 0.45, 0.55):
            for (L, rd, ps, vsd) in ((0.0, 0.0, 0.0, 0.0), (0.055, 0.0, 0.0, 0.0), (0.055, 0.05, 0.005, 0.08), (0.055, 0.10, 0.005, 0.08), (0.08, 0.15, 0.01, 0.12)):
                r = run(vs=vs, L=L, rc_delay=rd, pos_sd=ps, vel_sd=vsd, seed=1, use_supervisor=sup_on, hold_after_block=1e9)
                rows.append(r)
                print(f"sup={int(sup_on)} rel_closing={2*vs:.2f} sense_lag={L*1000:3.0f}ms rc_delay={rd*1000:3.0f}ms noise={ps*100:.1f}cm/{vsd*100:.0f}cm/s -> min_sep={r['min_sep']:.3f} m collision={r['collision_lt_0p20']} status={r['status']} sup_t={r['supervisor_first_action_t']}", flush=True)
    json.dump(rows, open(os.path.join(out, 'headon_6dof_v4.json'), 'w'), indent=1)
