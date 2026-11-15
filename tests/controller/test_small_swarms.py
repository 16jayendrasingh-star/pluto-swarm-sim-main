"""Cascaded controller and supervisor with 1, 2 and 3 drones."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from swarm_v4.controller.core import Heading, Reference, State, SwarmController
from swarm_v4.controller.supervisor import FaultSupervisor, SupervisorInput

T = 10.0


def grid(n):
    """n points 0.9 m apart on a 5-wide grid centred on the origin: always inside the +-2.78 m arena."""
    return {f'D{i + 1}': np.array([(i % 5 - 2) * .9, (i // 5) * .9 - .45, .95]) for i in range(n)}


def mk(n, now=T):
    pos = grid(n)
    s, r, h = {}, {}, {}
    for d, p in pos.items():
        s[d] = State(d, p, np.zeros(3), now + .03, now, .006)
        r[d] = Reference(d, p, np.zeros(3), np.zeros(3), now + .03, now)
        h[d] = Heading(0., now, now)
    return s, r, h


@pytest.mark.parametrize('n', [1, 2, 3, 4, 10])
def test_controller_hover_candidate_for_1_to_10_drones(n):
    out = SwarmController().step(T, *mk(n))
    assert out.status == 'SAFE_CANDIDATE', out.reason
    assert len(out.commands) == n
    if n == 1:
        assert out.diagnostics['min_distance_m'] is None          # no neighbour to measure
    else:
        assert out.diagnostics['min_distance_m'] == pytest.approx(.9)


def test_controller_still_blocks_outside_1_to_10():
    assert SwarmController().step(T, {}, {}, {}).status == 'BLOCKED'
    out = SwarmController().step(T, *mk(11))
    assert out.status == 'BLOCKED' and out.reason.startswith('REQUIRES_1_TO_10')


# ---------------------------------------------------------------- supervisor
def est(pos):
    return NS(position=np.array(pos, float), velocity=np.zeros(3), pos_sigma=np.full(3, .01), status='TRACKING')


def supervisor_after_one_drone_lands(n, secs=1.0):
    ids = [f'D{i + 1}' for i in range(n)]
    pos = {d: tuple(p) for d, p in grid(n).items()}
    sup = FaultSupervisor(ids)
    sup.request_land(0.0, {d: est(pos[d]) for d in ids}, 'test', drones=[ids[-1]])
    t, dec = 0.0, None
    for _ in range(int(secs / .02)):
        t += .02
        dec = sup.update(SupervisorInput(t=t, phase='WAVE', estimates={d: est(pos[d]) for d in ids},
                                         last_detection_t={d: t for d in ids}, armed={d: True for d in ids}))
    return sup, dec


@pytest.mark.parametrize('n', [1, 2, 3, 4])
def test_swarm_smaller_than_or_equal_to_four_lands_when_any_drone_lands(n):
    """n=4 is the original rule ('fewer than 4 flying'); for n<4 it must not misfire at time zero either."""
    sup, dec = supervisor_after_one_drone_lands(n)
    assert dec.swarm_mode == 'LAND'
    assert not any(f.kind == 'GEOFENCE' for f in sup.faults), [(f.kind, f.detail) for f in sup.faults]  # not a layout artefact


def test_supervisor_does_not_land_a_healthy_small_swarm():
    ids = ['D1', 'D2', 'D3']
    pos = {d: tuple(p) for d, p in grid(3).items()}
    sup = FaultSupervisor(ids)
    t, dec = 0.0, None
    for _ in range(100):
        t += .02
        dec = sup.update(SupervisorInput(t=t, phase='WAVE', estimates={d: est(pos[d]) for d in ids},
                                         last_detection_t={d: t for d in ids}, armed={d: True for d in ids}))
    assert dec.swarm_mode == 'CONTINUE' and not sup.faults


def test_larger_swarm_keeps_flying_when_one_drone_lands():
    sup, dec = supervisor_after_one_drone_lands(8)
    assert dec.swarm_mode != 'LAND'
