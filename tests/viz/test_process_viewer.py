"""The viewer runs in its own process: if it dies (window closed, X connection lost) the plant must carry on."""
import time

import numpy as np
import pytest

pytest.importorskip('pybullet')

from swarm_v4.nodes.pluto_viewer import ProcessViewer, make_viewer     # noqa: E402
from swarm_v4.nodes.v4_plant_node import _ViewerAdapter                 # noqa: E402


def frame(n):
    return (np.zeros((n, 3)) + [0, 0, 0.9], np.tile([1.0, 0, 0, 0], (n, 1)), np.zeros((n, 4)),
            np.zeros((n, 3)) + [0, 0, 1.0])


def wait_until(cond, timeout=20.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.1)
    return False


def test_viewer_process_draws_and_plant_survives_when_it_dies():
    v = make_viewer('pybullet-direct', ['D1', 'D2'], _ViewerAdapter(2), show_paths=True, trail_len=20)
    assert isinstance(v, ProcessViewer)
    try:
        for _ in range(30):                               # plant-side calls never block
            p, q, om, des = frame(2)
            t0 = time.perf_counter()
            v.update(p, q, om, 1 / 30, des)
            assert time.perf_counter() - t0 < 0.05
        assert wait_until(lambda: v.alive, 5.0)
        v._proc.kill()                                    # simulate "X connection broken" / window closed
        assert wait_until(lambda: not v.alive)
        v.update(*frame(2)[:3], 1 / 30, None)             # must not raise
        assert v.stats()['viewer_alive'] is False
    finally:
        v.close()


def test_unknown_viewer_kind_is_rejected():
    with pytest.raises(ValueError):
        make_viewer('vulkan', ['D1'], _ViewerAdapter(1))
