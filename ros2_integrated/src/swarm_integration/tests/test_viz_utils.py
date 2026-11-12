import numpy as np

from swarm_integration.viz_utils import TrailBuffer


def test_trail_rejects_hover_duplicates_and_bounds_items():
    trail = TrailBuffer(max_points=3, min_step_m=0.1)
    assert trail.step([0, 0, 0]) is None
    assert trail.step([0.01, 0, 0]) is None
    assert trail.step([0.2, 0, 0]) is not None
    assert trail.push_item(1) is None
    assert trail.step([0.4, 0, 0]) is not None
    assert trail.push_item(2) is None
    assert trail.step([0.6, 0, 0]) is not None
    assert trail.push_item(3) == 1
    assert len(trail.points) == 3


def test_trail_ignores_invalid_points():
    trail = TrailBuffer()
    assert trail.step([np.nan, 0, 0]) is None
    assert trail.step([0, 0]) is None
