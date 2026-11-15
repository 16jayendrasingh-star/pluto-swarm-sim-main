"""planner.phase_fault_s shifts ONE drone's outgoing WAVE reference by a time offset; nothing else changes."""
import math

import numpy as np
import pytest

from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import DroneState, PlannerConfig
from swarm_v4.planner.simulate import initial_poses


def wave_planner(task):
    p = SwarmPlanner(PlannerConfig())
    for d, pos in initial_poses(4, p.cfg).items():
        p.update(DroneState(d, pos, [0, 0, 0], stamp=0))
    p.request(task)
    assert p.step(0.).status == 'ACQUIRE'
    p._begin_wave()
    p.wave_tau = 8.0
    return p


def tracked_tick(p, t):
    """Feed every drone exactly on the NOMINAL wave (so the phase coordinator sees no lag) and step once."""
    for d in p.ids:
        nominal = p._wave_reference(d, p.wave_tau + .02 + p.cfg.control_lead_s, t + p.cfg.control_lead_s)
        p.update(DroneState(d, nominal.position, nominal.velocity, stamp=t, sigma_m=.002))
    return p.step(t)


@pytest.mark.parametrize('task', ['line', 'circle'])
def test_phase_fault_shifts_only_the_target_drone_by_the_time_offset(task):
    base = wave_planner(task)
    faulty = wave_planner(task)
    shift = 90 / 360 * faulty.cfg.wave_period_s           # 1.5 s
    faulty.phase_fault_s = {faulty.ids[2]: shift}
    ob = tracked_tick(base, .02)
    of = tracked_tick(faulty, .02)
    target = faulty.ids[2]
    for d in faulty.ids:
        if d != target:
            assert np.allclose(ob.setpoints[d].position, of.setpoints[d].position, atol=1e-9)
    # the target equals the nominal wave evaluated shift seconds later (local_t += shift)
    t_ref = faulty.wave_tau + faulty.cfg.control_lead_s
    expect = faulty._wave_reference(target, t_ref, 0., offset_s=shift)
    assert abs(of.setpoints[target].position[2] - expect.position[2]) < 0.02
    # and it really is out of phase with the unshifted drone
    assert np.linalg.norm(of.setpoints[target].position - ob.setpoints[target].position) > 0.05
    assert of.info['injected_phase_fault_s'] == {target: pytest.approx(shift)}


def test_circle_90deg_would_be_rejected_by_planner_validation_so_fault_is_injected_after_it():
    """Why the fault is injected after _reference_validation: the 90 degree shifted circle reference is unsafe by the
    planner's own separation check (REPLAN_REQUIRED), so it would never reach the controller otherwise."""
    p = wave_planner('circle')
    tracked_tick(p, .02)                              # primes p.last_refs
    t_exec = .02 + p.cfg.control_lead_s
    t_ref = p.wave_tau + p.cfg.control_lead_s
    refs = {d: p._wave_reference(d, t_ref, t_exec) for d in p.ids}
    refs[p.ids[2]] = p._wave_reference(p.ids[2], t_ref, t_exec, offset_s=0.25 * p.cfg.wave_period_s)
    assert p._reference_validation(refs)              # non-empty string = unsafe
    clean = {d: p._wave_reference(d, t_ref, t_exec) for d in p.ids}
    assert not p._reference_validation(clean)


def test_default_has_no_effect_and_no_info_key():
    p = wave_planner('circle')
    out = tracked_tick(p, .02)
    assert p.phase_fault_s == {}
    assert 'injected_phase_fault_s' not in out.info


def test_90_degrees_is_a_quarter_of_the_wave_period():
    cfg = PlannerConfig()
    assert 90 / 360 * cfg.wave_period_s == pytest.approx(1.5)
    assert 2 * math.pi / cfg.wave_period_s * 1.5 == pytest.approx(math.pi / 2)
