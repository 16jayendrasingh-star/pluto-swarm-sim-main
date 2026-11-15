"""Targeted regressions for planner correctness and minimal safety behavior."""

import math
import numpy as np
import pytest
from swarm_v4.planner import DroneState, PlannerConfig, SwarmPlanner
from swarm_v4.planner.paths import clear_segment, valid_pair
from swarm_v4.planner.phase_sync import LocalPhaseCoordinator
from swarm_v4.planner.simulate import initial_poses


def setup(n=4, task='line'):
    cfg = PlannerConfig()
    eng = SwarmPlanner(cfg)
    poses = initial_poses(n, cfg, seed=8)
    for d, p in poses.items():
        eng.update(DroneState(d, p, [0, 0, 0], 0.0))
    eng.request(task)
    return eng, poses


def test_segment_downwash_intersection_between_projection_points():
    cfg = PlannerConfig()
    obs = np.array([0.0, 0.0, 0.9])
    a = np.array([0.0, 0.0, 1.8])
    b = np.array([1.0, 0.0, 0.9])
    assert valid_pair(a, obs, cfg) and valid_pair(b, obs, cfg)
    # At t=0 the drone is too far vertically; at t=0.5 too far
    # horizontally; between them it intersects the downwash cylinder.
    assert not clear_segment(a, b, [obs], cfg)
    assert clear_segment(np.array([1.2, 0, 1.8]), np.array([1.2, 0, 0.9]), [obs], cfg)


def test_circle_constraints_follow_slots_not_names():
    ids = [f'D{i}' for i in range(1, 11)]
    slot_order = ['D3', 'D8', 'D1', 'D2', 'D7', 'D5', 'D10', 'D6', 'D4', 'D9']
    sync = LocalPhaseCoordinator(ids)
    lags = {d: (0.2 if i % 3 == 0 else -0.16 if i % 3 == 1 else 0.06) for i, d in enumerate(ids)}
    R = 0.5 / (2 * math.sin(math.pi / 10)) + 0.06
    for _ in range(110):
        result = sync.update(
            lags,
            0.02,
            circle_radius=R,
            rotation_omega=2 * math.pi / 18,
            horizontal_clearance=0.5,
            circle_order=slot_order,
        )
        o = np.array([result.offset_seconds[d] for d in slot_order])
        gaps = 2 * math.pi / 10 + (2 * math.pi / 18) * (np.roll(o, -1) - o)
        assert np.min(2 * R * np.sin(gaps / 2)) >= 0.5 - 1e-6
    assert sum(result.rates.values()) == pytest.approx(len(ids), abs=1e-5)


def test_invalid_slot_order_rejected():
    p = LocalPhaseCoordinator(['A', 'B', 'C', 'D'])
    with pytest.raises(ValueError):
        p.update(
            dict.fromkeys(p.ids, 0.05), 0.02, circle_radius=1.0, rotation_omega=0.3, circle_order=['A', 'B', 'C', 'C']
        )


def test_acquisition_aborts_extreme_tracking_error():
    eng, poses = setup()
    assert eng.step(0).status == 'ACQUIRE'
    target = eng.ids[0]
    for d, p in poses.items():
        shift = np.array([0, 0, 0.62]) if d == target else 0.0
        eng.update(DroneState(d, p + shift, [0, 0, 0], 0.02))
    out = eng.step(0.02)
    assert out.status == 'REPLAN_REQUIRED'
    assert not out.setpoints
    assert 'tracking error' in out.info['reason'].lower()


def test_hold_checks_estimator_freshness():
    eng, poses = setup()
    eng.status = 'COMPLETE'
    eng.hold_xy = {d: p.copy() for d, p in poses.items()}
    out = eng.step(1.0)
    assert out.status == 'BLOCKED'
    assert not out.setpoints


def test_hold_with_good_estimates_maintains_references():
    eng, poses = setup()
    eng.status = 'COMPLETE'
    eng.hold_xy = {d: p.copy() for d, p in poses.items()}
    out = eng.step(0.04)
    assert out.status == 'COMPLETE' and len(out.setpoints) == 4


def test_starting_from_fast_motion_rejected_until_settled():
    eng, poses = setup()
    d = eng.ids[0]
    eng.update(DroneState(d, poses[d], [0.45, 0.0, 0.0], 0.0))
    out = eng.plan_now(0.0)
    assert out.status == 'BLOCKED'
    assert 'not settled' in out.info['reason']


def test_measured_relative_velocity_closing_risk():
    cfg = PlannerConfig()
    eng = SwarmPlanner(cfg)
    pts = {'D1': [-0.275, 0, 0.9], 'D2': [0.275, 0, 0.9], 'D3': [1.5, 1, 0.9], 'D4': [-1.5, -1, 0.9]}
    for d, p in pts.items():
        v = [0.9, 0, 0] if d == 'D1' else [-0.9, 0, 0] if d == 'D2' else [0, 0, 0]
        eng.update(DroneState(d, p, v, 0.0))
    eng.ids = sorted(pts)
    msg = eng._health(0.0)
    assert msg is not None and ('Predicted actual collision risk' in msg or 'Unsafe actual separation' in msg)


def test_time_aligned_plan_starts():
    eng, poses = setup()
    d = eng.ids[0]
    vel = np.array([0.05, 0, 0])
    eng.update(DroneState(d, poses[d], vel, 0.0))
    # All other drone states are also recent enough for planning at .1s.
    assert eng.plan_now(0.1).status == 'ACQUIRE'
    want = poses[d] + 0.1 * vel
    np.testing.assert_allclose(eng.paths[d].sample(0.0)[0], want, atol=1e-8)
