"""Independent regression tests for the new Layer-1 safety handshake.

Every test here runs WITHOUT ROS and must NOT be described as flight validation.
"""

import numpy as np
import math
from swarm_v4.planner.acquisition_safety import AcquisitionSafety
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import DroneState, PlannerConfig, Setpoint
from swarm_v4.simulation.plant import initial_positions, SimplePlant, rc_to_world_accel
from swarm_v4.simulation.planning import make_plan
from swarm_v4.controller.core import SwarmController, State, Reference, Heading


def test_required_separation_grows_with_closing_speed_uncertainty():
    c = PlannerConfig()
    f = AcquisitionSafety(c)

    def risk(speed, sigma):
        s = {
            'D1': DroneState('D1', [-0.30, 0, 0.90], [speed / 2, 0, 0], 1, sigma),
            'D2': DroneState('D2', [0.30, 0, 0.90], [-speed / 2, 0, 0], 1, sigma),
        }
        return f.assess(s, list(s))[0]

    assert risk(0, 0.012).required_m < risk(0.20, 0.012).required_m < risk(0.40, 0.012).required_m
    assert risk(0.20, 0.012).required_m < risk(0.20, 0.030).required_m


def test_simultaneous_heading_pair_gets_recovery_references_not_silence():
    ids = [f'D{i}' for i in range(1, 5)]
    p = SwarmPlanner()
    for d, xyz in zip(ids, initial_positions(4)):
        p.update(DroneState(d, xyz, np.zeros(3), 0))
    p.request('circle', ids)
    assert p.plan_now(0).status == 'ACQUIRE'
    # Inject opposing velocities EARLY, while separation is still 0.57m.
    for i, (d, xyz) in enumerate(zip(ids, initial_positions(4))):
        vel = np.zeros(3)
        if i == 1:
            vel[0] = +0.15
        if i == 2:
            vel[0] = -0.15
        p.update(DroneState(d, xyz, vel, 0.02))
    out = p.step(0.02)
    assert out.status == 'RECOVERY'
    assert len(out.setpoints) == 4
    assert out.info['warning_pairs'] == ['D2/D3']
    assert out.setpoints['D2'].acceleration[0] < 0
    assert out.setpoints['D3'].acceleration[0] > 0
    # Check that the existing controller really accepts these refs.
    ctl = SwarmController()
    state = {
        d: State(d, s.position, s.velocity, 0.02, 0.02, 0.012, True, 'TRACKING', 0.01) for d, s in p.states.items()
    }
    ref = {d: Reference(d, r.position, r.velocity, r.acceleration, r.stamp, 0.02) for d, r in out.setpoints.items()}
    yaw = {d: Heading(0.0, 0.02, 0.02) for d in ids}
    assert ctl.step(0.02, state, ref, yaw, out.status).status == 'SAFE_CANDIDATE'


def test_layer1_qp_satisfies_user_second_order_cbf_constraint():
    f = AcquisitionSafety(PlannerConfig())
    ids = ['D1', 'D2']
    states = {
        'D1': DroneState('D1', [-0.27, 0, 0.9], [0.15, 0, 0], 1),
        'D2': DroneState('D2', [0.27, 0, 0.9], [-0.15, 0, 0], 1),
    }
    refs = {d: Setpoint(d, s.position, s.velocity, np.zeros(3), 1.03, 0, 'ACQUIRE') for d, s in states.items()}
    risk = f.assess(states, ids)
    safe, diagnostics = f.project(states, refs, ids, risk, set(ids))
    assert diagnostics['warning_pairs'] == ['D1/D2']
    p = states['D1'].position - states['D2'].position
    v = states['D1'].velocity - states['D2'].velocity
    a = safe['D1'].acceleration - safe['D2'].acceleration
    required = max(risk[0].required_m, f.c.planning_clearance_m + f.c.safety_replan_margin_m)
    h = p @ p - required**2
    hdot = 2 * p @ v
    hddot = 2 * v @ v + 2 * p @ a
    assert hddot + (f.c.safety_cbf_k1 + f.c.safety_cbf_k2) * hdot + f.c.safety_cbf_k1 * f.c.safety_cbf_k2 * h >= -1e-5


def test_4_drone_disturbance_recovers_replans_and_reaches_wave():
    ids = [f'D{i}' for i in range(1, 5)]
    plants = {d: SimplePlant.create(x) for d, x in zip(ids, initial_positions(4))}
    planner = SwarmPlanner()
    core = SwarmController()
    for d, p in plants.items():
        planner.update(DroneState(d, p.p, p.v, 0))
    planner.request('circle', ids)
    assert planner.plan_now(0).status == 'ACQUIRE'
    plants['D2'].v[0] = 0.15
    plants['D3'].v[0] = -0.15
    minsep = math.inf
    recovered = False
    wave = False
    for k in range(600):
        now = (k + 1) * 0.02
        for d, p in plants.items():
            planner.update(DroneState(d, p.p, p.v, now))
        out = planner.step(now)
        assert out.status in ('ACQUIRE', 'RECOVERY', 'WAVE'), out.info
        states = {d: State(d, p.p, p.v, now, now, 0.012, True, 'TRACKING', 0.01) for d, p in plants.items()}
        refs = {d: Reference(d, r.position, r.velocity, r.acceleration, r.stamp, now) for d, r in out.setpoints.items()}
        yaw = {d: Heading(0.0, now, now) for d in ids}
        control = core.step(now, states, refs, yaw, out.status)
        assert control.status == 'SAFE_CANDIDATE', control.reason
        for d, p in plants.items():
            p.step(rc_to_world_accel(control.commands[d].rc), 0.02)
        dist = min(np.linalg.norm(plants[d].p - plants[e].p) for i, d in enumerate(ids) for e in ids[i + 1 :])
        minsep = min(minsep, float(dist))
        if out.status == 'RECOVERY' and out.info.get('replan_ready'):
            snapshot = {d: DroneState(d, p.p, p.v, now) for d, p in plants.items()}
            replanned, result = make_plan(snapshot, ids, 'circle', now, 0.03)
            assert result.status == 'ACQUIRE', result.info
            planner = replanned
            recovered = True
        if out.status == 'WAVE':
            wave = True
    assert recovered
    assert wave
    assert minsep > planner.cfg.structural_sep()


def test_actual_overlap_rejects_recovery_instead_of_fabricating_safe_trajectory():
    ids = [f'D{i}' for i in range(1, 5)]
    p = SwarmPlanner()
    for d, xyz in zip(ids, initial_positions(4)):
        p.update(DroneState(d, xyz, [0, 0, 0], 0))
    p.request('line', ids)
    assert p.plan_now(0).status == 'ACQUIRE'
    poses = initial_positions(4)
    poses[1, 0] = -0.15
    poses[2, 0] = 0.15
    for d, xyz in zip(ids, poses):
        p.update(DroneState(d, xyz, [0, 0, 0], 0.02))
    out = p.step(0.02)
    assert out.status == 'BLOCKED'
    assert not out.setpoints
    assert 'ACTUAL_SEPARATION_EMERGENCY' in out.info['reason']
