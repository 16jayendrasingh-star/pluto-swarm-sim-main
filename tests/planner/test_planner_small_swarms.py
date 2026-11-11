"""The planner, phase coordinator and geometry must work for 1, 2 and 3 drones, not only 4..10."""
import math

import numpy as np
import pytest

from swarm_v4.planner.geometry import choose_formation, min_circle_radius
from swarm_v4.planner.models import PlannerConfig
from swarm_v4.planner.phase_sync import LocalPhaseCoordinator
from swarm_v4.planner.simulate import run


def test_planner_config_accepts_1_to_10_and_nothing_else():
    cfg = PlannerConfig()
    assert (cfg.n_min, cfg.n_max) == (1, 10)
    with pytest.raises(ValueError):
        choose_formation(np.zeros((0, 3)), 'line', cfg)
    with pytest.raises(ValueError):
        choose_formation(np.array([[i * 0.9, 0.0, 0.0] for i in range(11)]), 'line', cfg)


def test_single_drone_circle_radius_is_finite():
    r = min_circle_radius(1, 0.68)
    assert math.isfinite(r) and r == pytest.approx(0.34)
    assert min_circle_radius(4, 0.68) == pytest.approx(0.68 / (2 * math.sin(math.pi / 4)))   # n>=2 unchanged


@pytest.mark.parametrize('n', [1, 2, 3])
@pytest.mark.parametrize('task', ['line', 'circle'])
def test_formation_exists_for_small_swarms(n, task):
    cfg = PlannerConfig()
    starts = np.array([[-1.0 + 1.0 * i, -1.0, 0.0] for i in range(n)])
    formation, perm = choose_formation(starts, task, cfg)
    assert formation.slots.shape == (n, 3) and sorted(perm.tolist()) == list(range(n))
    assert np.all(np.isfinite(formation.slots))


@pytest.mark.parametrize('n', [1, 2, 3])
def test_phase_coordinator_runs_for_small_swarms(n):
    ids = [f'D{i + 1}' for i in range(n)]
    p = LocalPhaseCoordinator(ids)
    lags = {d: 0.0 for d in ids}
    for _ in range(20):
        res = p.update(lags, .02, circle_radius=0.4, rotation_omega=2 * math.pi / 18, horizontal_clearance=.5)
    assert sum(res.rates.values()) == pytest.approx(float(n), abs=1e-6)


@pytest.mark.parametrize('n', [1, 2, 3])
@pytest.mark.parametrize('task', ['line', 'circle'])
def test_full_planner_sequence_reaches_the_wave_with_small_swarms(n, task):
    r = run(n=n, task=task, duration=50.0)
    assert 'WAVE' in r['visited'], r
    assert r['status'] not in ('BLOCKED', 'REPLAN_REQUIRED'), r
    if n > 1:
        assert r['minimum_observed_sep_m'] >= r['physical_sep_config_m'], r
