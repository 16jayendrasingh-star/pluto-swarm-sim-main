"""F1/F2 (2026-11-29): a drone the controller EXCLUDES is handed to the supervisor fallback at once (FALLBACK_CTRL,
evaluated in shadow), the others stay under the controller, and it comes back when the controller flies it again."""
from types import SimpleNamespace as NS

import numpy as np

from swarm_v4.controller.supervisor import FaultSupervisor, SupervisorConfig, SupervisorInput

IDS = ['D1', 'D2', 'D3']
POS = {'D1': (-0.6, 0.0, 1.0), 'D2': (0.0, 0.0, 1.0), 'D3': (0.6, 0.0, 1.0)}
DT = 0.02


def est(pos, vel=(0, 0, 0)):
    return NS(position=np.array(pos, float), velocity=np.array(vel, float), pos_sigma=np.full(3, 0.01),
              status='TRACKING')


def tick(sup, t, excluded=None, ok=True, vel=None, yaw=None):
    e = {d: est(POS[d], (vel or {}).get(d, (0, 0, 0))) for d in IDS}
    return sup.update(SupervisorInput(t=t, phase='WAVE', estimates=e, last_detection_t={d: t for d in IDS},
                                      armed={d: True for d in IDS}, controller_ok=ok, controller_reason='',
                                      controller_excluded=excluded, z_age_s={d: 0.05 for d in IDS},
                                      yaw=yaw))


def run(sup, t, secs, **kw):
    dec = None
    for _ in range(int(round(secs / DT))):
        t += DT
        dec = tick(sup, t, **kw)
    return dec, t


def test_excluded_drone_goes_to_shadow_fallback_and_the_others_stay_closed_loop():
    sup = FaultSupervisor(IDS)
    dec, t = run(sup, 0.0, 1.0)
    assert all(dec.authority[d] == 'CLOSED_LOOP' for d in IDS)
    dec, t = run(sup, t, 0.04, excluded={'D3': 'STATE_OR_YAW_STALE'})
    assert dec.authority['D3'] == 'CLOSED_LOOP'  # 0.04 s < excluded_fallback_s: a one-tick glitch is ignored
    dec, t = run(sup, t, 0.06, excluded={'D3': 'STATE_OR_YAW_STALE'})
    assert dec.authority['D3'] == 'FALLBACK_CTRL'
    assert 'D3' in dec.fallback_rc and 'D3' in dec.ctrl_ids  # supervisor RC + controller shadow (sees recovery)
    for d in ('D1', 'D2'):
        assert dec.authority[d] == 'CLOSED_LOOP' and d not in dec.fallback_rc
    assert dec.swarm_mode == 'CONTINUE'
    assert any(f.kind == 'FALLBACK_CTRL_EXCLUDED' for f in sup.faults)
    # still excluded: stays with the supervisor
    dec, t = run(sup, t, 0.5, excluded={'D3': 'STATE_OR_YAW_STALE'})
    assert dec.authority['D3'] == 'FALLBACK_CTRL'
    # controller flies it again -> back after ctrl_recover_s, references re-based
    dec, t = run(sup, t, 0.20)
    assert dec.authority['D3'] == 'FALLBACK_CTRL'
    dec, t = run(sup, t, 0.20)
    assert dec.authority['D3'] == 'CLOSED_LOOP' and 'D3' not in dec.fallback_rc
    assert any(f.kind == 'BACK_TO_CLOSED_LOOP' and f.drone == 'D3' for f in sup.faults)


def test_fallback_of_an_excluded_climbing_drone_brakes_it():
    """191743: D3 coasted on bare hover RC while climbing -> 2.06 m. The fallback must command below hover."""
    sup = FaultSupervisor(IDS)
    dec, t = run(sup, 0.0, 1.0)
    dec, t = run(sup, t, 0.1, excluded={'D3': 'HEADING_TIME_MISMATCH'}, vel={'D3': (0, 0, 0.7)})
    assert dec.authority['D3'] == 'FALLBACK_CTRL'
    assert dec.fallback_rc['D3'][3] < SupervisorConfig().hover_rc - 20


def test_whole_controller_block_hands_over_after_open_loop_max_s():
    c = SupervisorConfig()
    assert c.open_loop_max_s <= 0.5
    sup = FaultSupervisor(IDS)
    dec, t = run(sup, 0.0, 1.0)
    dec, t = run(sup, t, c.open_loop_max_s - 0.06, ok=False)
    assert all(dec.authority[d] == 'CLOSED_LOOP' for d in IDS)
    dec, t = run(sup, t, 0.10, ok=False)
    assert all(dec.authority[d] == 'FALLBACK_CTRL' for d in IDS)


def test_fallback_holds_xy_only_when_the_exclusion_leaves_heading_and_estimate_usable():
    """Geofence exclusion: xy held closed loop. Stale heading: level (a wrong yaw must not steer it)."""
    for why, xy in (('GEOFENCE_CURRENT D3', True), ('STATE_OR_YAW_STALE', False), ('HEADING_TIME_MISMATCH', False)):
        sup = FaultSupervisor(IDS)
        dec, t = run(sup, 0.0, 1.0)
        dec, t = run(sup, t, 0.1, excluded={'D3': why})
        assert sup._fb['D3']['xy_ok'] is xy
        dec, t = run(sup, t, 0.3, excluded={'D3': why}, vel={'D3': (0.3, 0, 0)})
        roll, pitch = dec.fallback_rc['D3'][:2]
        if xy:
            assert pitch < 1500 - 5  # tilts back against the +x drift (yaw 0: +pitch = +x)
        else:
            assert abs(pitch - 1500) <= 1 and abs(roll - 1500) <= 1  # v0 = 0 at entry: nothing to brake, level
