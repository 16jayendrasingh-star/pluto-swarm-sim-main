"""The PyBullet window's path overlay, exercised against a headless (DIRECT) PyBullet server.

ThreadedViewer swallows exceptions from the drawing thread (it only counts them), so a bug in the overlay would
silently show nothing in the real window. This calls the same PyBulletViewer.update() synchronously instead."""
import numpy as np
import pytest

pb = pytest.importorskip('pybullet')

from swarm_v4.nodes.pluto_viewer import PyBulletViewer          # noqa: E402
from swarm_v4.nodes.v4_plant_node import _ViewerAdapter         # noqa: E402


def make(n, **kw):
    ids = [f'D{i + 1}' for i in range(n)]
    try:
        return PyBulletViewer(ids, _ViewerAdapter(n), direct=True, **kw), ids
    except FileNotFoundError as e:                              # SDF model not installed in this environment
        pytest.skip(str(e))


def frame(n, k, offset=0.0):
    """Drones on a small circle moving along +x; returns p, q (w,x,y,z), om."""
    p = np.array([[0.3 * i + 0.05 * k, 0.2 * i, 0.9] for i in range(n)])
    q = np.tile([1.0, 0.0, 0.0, 0.0], (n, 1))
    return p, q, np.zeros((n, 4)), p + np.array([0.0, 0.0, offset])


@pytest.mark.parametrize('n', [1, 3, 10])
def test_overlay_draws_trails_and_moves_the_target_ball(n):
    v, ids = make(n, show_paths=True, trail_len=12)
    try:
        for k in range(40):
            p, q, om, des = frame(n, k, offset=0.1)
            v.update(p, q, om, 0.033, des)
        for i in range(n):
            assert len(v.actual_trail[i].points) == 12                    # bounded by trail_len
            assert len(v.desired_trail[i].points) == 12
            assert len(v.actual_trail[i].items) == 11
            ball, _ = pb.getBasePositionAndOrientation(v.target_ball[i], physicsClientId=v.cid)
            assert np.allclose(ball, des[i], atol=1e-6)                   # ball sits on the current target
    finally:
        v.close()


def test_target_ball_stays_parked_until_a_desired_path_exists():
    v, ids = make(2, show_paths=True)
    try:
        p, q, om, _ = frame(2, 0)
        v.update(p, q, om, 0.033, np.full((2, 3), np.nan))              # no setpoint received yet
        v.update(p, q, om, 0.033, None)
        ball, _ = pb.getBasePositionAndOrientation(v.target_ball[0], physicsClientId=v.cid)
        assert ball[2] < -5                                              # still parked under the floor
        assert len(v.desired_trail[0].points) == 0
    finally:
        v.close()


def test_paths_can_be_turned_off():
    v, ids = make(2, show_paths=False)
    try:
        for k in range(10):
            p, q, om, des = frame(2, k)
            v.update(p, q, om, 0.033, des)
        assert v.target_ball == [] and len(v.actual_trail[0].points) == 0
    finally:
        v.close()
