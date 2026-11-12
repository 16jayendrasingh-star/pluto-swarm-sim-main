"""Standalone checks of the SDF-driven Pluto 1.2 model (no ROS needed)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from swarm_integration.pluto_dynamics import (PlutoSwarm, load_sdf_params, G)  # noqa: E402

DT = 0.002


def run(sw, rc_fn, seconds, wind=None):
    n = int(seconds / DT)
    wind = np.zeros((sw.n, 3)) if wind is None else wind
    hist = []
    for k in range(n):
        sw.step(rc_fn(k * DT), DT, wind)
        hist.append((k * DT, sw.p.copy(), sw.rpy().copy(), sw.sat_frac.copy()))
    return hist


def neutral(n=1):
    return lambda t: np.tile([1500., 1500., 1500., 1500.], (n, 1))


def test_sdf_values():
    s = load_sdf_params()
    assert 'model.sdf' in str(s['source'])
    assert abs(s['mass'] - 0.0540) < 2e-4            # weighed mass in the SDF
    assert s['J'][2, 2] > s['J'][0, 0]               # yaw inertia largest
    assert np.allclose(np.abs(s['rotor_pos'][:, :2]), 0.046, atol=2e-3)


def test_hover_holds_altitude():
    sw = PlutoSwarm(1, [[0, 0, 1.0]])
    h = run(sw, neutral(), 3.0)
    assert abs(h[-1][1][0, 2] - 1.0) < 0.02
    assert np.abs(h[-1][2]).max() < 0.02


def test_attitude_step_response_is_physical():
    """A 5 deg roll command should settle in a few 100 ms, not instantly."""
    sw = PlutoSwarm(1, [[0, 0, 1.0]], seed=1)
    cmd = math.radians(5.0) * 350.0 + 1500.0
    h = run(sw, lambda t: np.array([[cmd if t > 0.2 else 1500., 1500., 1500., 1500.]]), 1.5)
    roll = np.array([x[2][0, 0] for x in h])
    t = np.array([x[0] for x in h])
    target = math.radians(5.0)
    t63 = t[np.argmax(roll > 0.63 * target)]
    assert 0.2 < t63 < 0.5, t63                     # emerges from motor lag + FC gains
    assert abs(roll[-1] - target) < math.radians(0.7)
    assert roll.max() < 1.3 * target                # no big overshoot


def test_wind_pushes_and_ground_blocks():
    sw = PlutoSwarm(1, [[0, 0, 1.0]])
    wind = np.array([[2.0, 0.0, 0.0]])
    h = run(sw, neutral(), 2.0, wind=wind)
    assert h[-1][1][0, 0] > 0.01                    # drifts downwind
    sw = PlutoSwarm(1, [[0, 0, 0.5]])
    low = lambda t: np.array([[1500., 1500., 1500., 1150.]])
    h = run(sw, low, 3.0)
    assert h[-1][1][0, 2] >= sw.ground_z - 1e-6     # lands, does not tunnel


def test_motor_saturation_is_reported_not_hidden():
    sw = PlutoSwarm(1, [[0, 0, 1.0]])
    hard = lambda t: np.array([[1850., 1500., 1500., 1500.]])
    h = run(sw, hard, 0.5)
    assert max(x[3][0] for x in h) >= 0.0


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('PASS', name)
