"""v4: the acquisition safety filter must never raise on a physically-reachable close pair (audit B1/B3),
must bound its reference by the plan speed envelope, and must flag emergencies instead of failing silently."""

import numpy as np
import pytest
from swarm_v4.planner import DroneState, PlannerConfig
from swarm_v4.planner.acquisition_safety import AcquisitionSafety
from swarm_v4.planner.models import Setpoint


def _pair(sep, closing, ids=('D1', 'D2')):
    st = {
        ids[0]: DroneState(ids[0], np.array([-sep / 2, 0, 1.0]), np.array([closing / 2, 0, 0.0]), 0.0),
        ids[1]: DroneState(ids[1], np.array([sep / 2, 0, 1.0]), np.array([-closing / 2, 0, 0.0]), 0.0),
    }
    nom = {
        d: Setpoint(d, s.position + s.velocity * 0.2, s.velocity, np.zeros(3), 0.0, 0.0, 'ACQUIRE')
        for d, s in st.items()
    }
    return st, nom, list(ids)


@pytest.mark.parametrize('sep,closing', [(1.0, 0.6), (0.60, 0.8), (0.45, 0.8), (0.40, 1.1), (0.38, 1.4)])
def test_head_on_close_pairs_never_raise_and_respect_envelopes(sep, closing):
    cfg = PlannerConfig()
    safety = AcquisitionSafety(cfg)
    st, nom, ids = _pair(sep, closing)
    risks = safety.assess(st, ids)
    out, detail = safety.project(st, nom, ids, risks, set())  # original raised ACQUISITION_CBF_INFEASIBLE here
    for d in ids:
        assert np.linalg.norm(out[d].velocity) <= cfg.velocity_max + 1e-6
        assert np.linalg.norm(out[d].acceleration[:2]) <= cfg.accel_max + 1e-6
    assert detail['tier'] in (0, 1, 2)
    if detail['tier'] == 2:
        assert detail['emergency'] is True  # best effort is always flagged, never silent


def test_unplanned_closing_is_not_confused_with_planned_formation_closing():
    """Two drones planned to pass at the exact clearance are not 'unplanned closing'."""
    cfg = PlannerConfig()
    safety = AcquisitionSafety(cfg)
    st, nom, ids = _pair(1.2, 0.5)
    risks = safety.assess(st, ids)
    out, detail = safety.project(st, nom, ids, risks, set())
    assert detail['tier'] == 0 and not detail['emergency']


def test_ladder_has_no_exception_under_random_close_encounters():
    rng = np.random.default_rng(5)
    cfg = PlannerConfig()
    safety = AcquisitionSafety(cfg)
    for _ in range(60):
        sep = rng.uniform(0.34, 1.0)
        ang = rng.uniform(0, 2 * np.pi)
        closing = rng.uniform(0.0, 1.4)
        e = np.array([np.cos(ang), np.sin(ang), 0.0])
        st = {
            'D1': DroneState('D1', -e * sep / 2 + [0, 0, 1], e * closing / 2, 0.0),
            'D2': DroneState('D2', e * sep / 2 + [0, 0, 1], -e * closing / 2, 0.0),
        }
        nom = {
            d: Setpoint(d, s.position + s.velocity * 0.2, s.velocity, np.zeros(3), 0.0, 0.0, 'ACQUIRE')
            for d, s in st.items()
        }
        try:
            out, detail = safety.project(st, nom, ['D1', 'D2'], safety.assess(st, ['D1', 'D2']), set())
        except ValueError as e2:
            # Only a geofence refusal of the *reference* is acceptable (explicit, not silent); the CBF must not fail.
            assert 'CBF_INFEASIBLE' not in str(e2), str(e2)
