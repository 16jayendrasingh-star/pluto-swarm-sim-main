"""6-DoF plant: RC link delay/loss/blackout, assumed failsafe, configurable model mismatch, impact tracking."""

import numpy as np
from swarm_v4.simulation.rigid_body import (
    RigidBodyQuad,
    QuadParameters,
    LinkModel,
    PlantMismatch,
    PROVISIONAL_PARAMETER_NOTE,
)


def _body(**kw):
    b = RigidBodyQuad(np.zeros(3), **kw)
    b.armed = True
    return b


def test_delay_holds_old_command_until_delivery():
    b = _body(link=LinkModel(delay_s=0.10))
    b.rc = (1500, 1500, 1500, 1000)
    b.set_rc((1560, 1500, 1500, 1200))
    for _ in range(8):
        b.step(0.01)
    assert b.rc == (1500, 1500, 1500, 1000)
    for _ in range(5):
        b.step(0.01)
    assert b.rc == (1560.0, 1500.0, 1500.0, 1200.0)


def test_total_loss_and_blackout_counted():
    b = _body(link=LinkModel(loss_prob=1.0))
    for _ in range(10):
        b.set_rc((1500,) * 3 + (1400,))
    assert b.packets_lost == 10 and b.packets_sent == 10
    b2 = _body(link=LinkModel(blackout=((0.0, 1.0),)))
    b2.set_rc((1500,) * 3 + (1400,))
    assert b2.packets_lost == 1


def test_malformed_packet_rejected():
    import pytest

    b = _body()
    with pytest.raises(ValueError):
        b.set_rc((1500, float('nan'), 1500, 1500))
    with pytest.raises(ValueError):
        b.set_rc((1500, 1500, 1500))


def test_failsafe_descends_when_uplink_dies():
    q = QuadParameters()
    b = _body(failsafe_timeout_s=0.5)
    b.p = np.array([0.0, 0.0, 1.0])
    b.on_ground = False
    b._airborne = True
    b.motors[:] = 1.0 * np.sqrt(q.mass_kg * 9.81 / 4 / q.k_thrust)
    b.set_rc((1500, 1500, 1500, q.assumed_hover_rc))
    for _ in range(int(4.0 / 0.01)):
        b.step(0.01)
    assert b.p[2] < 0.9  # firmware-failsafe descent (ASSUMED behaviour, flagged unverified in docs)


def test_mismatch_changes_hover_behaviour():
    q = QuadParameters()

    def hover(mm):
        b = _body(mismatch=mm)
        b.p = np.array([0.0, 0.0, 1.0])
        b.on_ground = False
        b._airborne = True
        b.motors[:] = np.sqrt(q.mass_kg * 9.81 / 4 / q.k_thrust)
        for _ in range(200):
            b.set_rc((1500, 1500, 1500, q.assumed_hover_rc))
            b.step(0.01)
        return b.p[2]

    nominal = hover(PlantMismatch())
    heavy = hover(PlantMismatch(mass_scale=1.3))
    assert heavy < nominal - 0.05
    assert abs(nominal - 1.0) < 0.05


def test_wind_displaces_hover():
    q = QuadParameters()
    b = _body(mismatch=PlantMismatch(wind_mps=(3.0, 0.0, 0.0)))
    b.p = np.array([0.0, 0.0, 1.0])
    b.on_ground = False
    b._airborne = True
    b.motors[:] = np.sqrt(q.mass_kg * 9.81 / 4 / q.k_thrust)
    for _ in range(300):
        b.set_rc((1500, 1500, 1500, q.assumed_hover_rc))
        b.step(0.01)
    assert b.v[0] > 0.0 or b.p[0] > 0.0


def test_hard_landing_flag_and_provisional_note():
    b = _body()
    b.p = np.array([0.0, 0.0, 0.05])
    b.v = np.array([0.0, 0.0, -2.0])
    b.on_ground = False
    b._airborne = True
    b.step(0.05)
    assert b.hard_landing and b.max_impact_speed > 1.0
    assert 'PROVISIONAL' in PROVISIONAL_PARAMETER_NOTE.upper()
