"""swarm_size (1..10 drones), run_options (speed / bool parsing) and viz.trails."""
import math

import numpy as np
import pytest

from swarm_v4.run_options import MAX_SPEED, MIN_SPEED, parse_bool, parse_speed
from swarm_v4.swarm_size import (COMPETITION_MIN_DRONES, MAX_DRONES, MIN_DRONES, check_drone_count,
                                 min_flying_drones, min_pairwise_distance)
from swarm_v4.viz.palette import PALETTE, darker, drone_color
from swarm_v4.viz.trails import TrailBuffer


# ---------------------------------------------------------------- drone count
def test_supported_range_is_1_to_10():
    assert (MIN_DRONES, MAX_DRONES, COMPETITION_MIN_DRONES) == (1, 10, 4)


@pytest.mark.parametrize('n', range(1, 11))
def test_every_count_1_to_10_is_accepted(n):
    assert check_drone_count(n) == n


@pytest.mark.parametrize('bad', [0, -1, 11, 100, 2.5, 'x', None])
def test_bad_counts_are_rejected(bad):
    with pytest.raises(ValueError):
        check_drone_count(bad)


@pytest.mark.parametrize('n,expected', [(1, 1), (2, 2), (3, 3), (4, 4), (5, 4), (10, 4)])
def test_min_flying_is_capped_at_the_swarm_size(n, expected):
    assert min_flying_drones(n) == expected


def test_min_pairwise_distance():
    assert min_pairwise_distance([]) is None
    assert min_pairwise_distance([[0, 0, 0]]) is None                       # one drone: no pair
    assert min_pairwise_distance([[0, 0, 0]], default=math.inf) == math.inf
    assert min_pairwise_distance([[0, 0, 0], [3, 4, 0], [0, 0, 1]]) == pytest.approx(1.0)


# ---------------------------------------------------------------- speed / bool
@pytest.mark.parametrize('text,value', [('1x', 1.0), ('2x', 2.0), ('2X', 2.0), ('0.5x', 0.5), ('1', 1.0),
                                        ('1.5', 1.5), (' 2 x ', 2.0), (0.25, 0.25), ('0.05x', 0.05)])
def test_parse_speed_accepts(text, value):
    assert parse_speed(text) == pytest.approx(value)


@pytest.mark.parametrize('text', ['', 'fast', '3x', '0x', '0.01x', '-1x', 'nanx', 'infx', '2xx', '1..5x'])
def test_parse_speed_rejects(text):
    with pytest.raises(ValueError):
        parse_speed(text)


def test_speed_range_constants():
    assert (MIN_SPEED, MAX_SPEED) == (0.05, 2.0)


@pytest.mark.parametrize('text,value', [('true', True), ('True', True), ('1', True), ('yes', True), ('on', True),
                                        ('false', False), ('0', False), ('no', False), ('off', False)])
def test_parse_bool(text, value):
    assert parse_bool(text) is value


@pytest.mark.parametrize('text', ['maybe', '', '2', 'tru'])
def test_parse_bool_rejects_garbage_and_empty(text):
    """Empty is ambiguous for a true/false option, so it is an error (the launch file handles 'unset' itself)."""
    with pytest.raises(ValueError):
        parse_bool(text)


# ---------------------------------------------------------------- trails
def test_trail_ignores_small_moves_and_nonfinite_points():
    t = TrailBuffer(max_points=10, min_step_m=0.05)
    assert t.step([0, 0, 0]) is None                                       # first point only anchors the trail
    assert t.step([0.01, 0, 0]) is None                                    # too close
    assert t.step([np.nan, 0, 0]) is None
    seg = t.step([0.1, 0, 0])
    assert seg is not None and np.allclose(seg[0], [0, 0, 0]) and np.allclose(seg[1], [0.1, 0, 0])
    assert len(t.points) == 2


def test_trail_is_bounded_and_hands_back_the_oldest_renderer_item():
    t = TrailBuffer(max_points=5, min_step_m=0.01)
    evicted = []
    for i in range(30):
        seg = t.step([i * 0.1, 0, 0])
        if seg is not None:
            old = t.push_item(i)
            if old is not None:
                evicted.append(old)
    assert len(t.points) == 5 and len(t.items) == 4                        # max_points points -> max_points-1 segments
    assert evicted == sorted(evicted) and len(evicted) > 20                # oldest first


def test_trail_clear_returns_items():
    t = TrailBuffer(max_points=5)
    t.step([0, 0, 0]); t.step([1, 0, 0]); t.push_item('a')
    assert t.clear() == ['a'] and not t.points and t.last is None


def test_trail_validates_arguments():
    with pytest.raises(ValueError):
        TrailBuffer(max_points=1)
    with pytest.raises(ValueError):
        TrailBuffer(min_step_m=0)


def test_palette_has_ten_distinct_colours_and_darker_is_darker():
    assert len(set(PALETTE)) == 10
    assert drone_color(0) == drone_color(10)                               # wraps
    assert all(a < b for a, b in zip(darker(drone_color(1)), drone_color(1)))
