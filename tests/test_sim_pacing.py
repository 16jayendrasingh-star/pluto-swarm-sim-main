"""VisionPacer: simulated time may not run more than max_lag_s ahead of a frame that is still being processed."""
import pytest

from swarm_v4.sim_pacing import VisionPacer, frame_key


def test_inactive_until_perception_has_produced_a_frame():
    p = VisionPacer(max_lag_s=0.06)
    p.captured(100.00, wall=0.0)
    assert p.may_advance(105.0, wall=0.1)           # perception not alive yet: never block start-up / calibration
    p.processed(100.00)
    assert p.active


def test_blocks_only_beyond_the_lag_budget_and_releases_when_the_frame_is_done():
    p = VisionPacer(max_lag_s=0.06)
    p.captured(10.00, 0.0); p.processed(10.00)       # activate
    p.captured(10.05, 0.0)
    assert p.may_advance(10.10, 0.01)                 # 50 ms after capture: inside the 60 ms budget
    assert p.may_advance(10.11, 0.01)                 # exactly 60 ms
    assert not p.may_advance(10.12, 0.01)             # 70 ms: wait for the frame
    assert p.blocked_steps == 1
    p.processed(10.05)
    assert p.may_advance(10.12, 0.02) and not p.pending


def test_stale_frame_is_dropped_so_the_simulation_can_never_freeze():
    p = VisionPacer(max_lag_s=0.06, stale_wall_s=2.0)
    p.captured(1.0, 0.0); p.processed(1.0)
    p.captured(1.05, 0.0)                              # this frame will never be processed
    assert not p.may_advance(1.2, 1.0)
    assert p.may_advance(1.2, 2.5)                     # > 2 s of wall time later: given up on
    assert p.stale_dropped == 1


def test_frames_overtaken_by_a_newer_processed_frame_are_forgotten():
    p = VisionPacer()
    for t in (5.00, 5.05, 5.10):
        p.captured(t, 0.0)
    p.processed(5.10)                                  # 5.00 and 5.05 were lost on the way
    assert not p.pending and p.stale_dropped == 2


def test_no_captures_means_no_blocking():
    """camera blackout / hidden camera: nothing in flight, time must keep running."""
    p = VisionPacer()
    p.captured(1.0, 0.0); p.processed(1.0)
    assert all(p.may_advance(1.0 + k, 0.0) for k in range(1, 50))


def test_disabled_pacer_never_blocks():
    p = VisionPacer(enabled=False)
    p.captured(1.0, 0.0); p.processed(1.0)
    p.captured(1.05, 0.0)
    assert p.may_advance(9.0, 0.0) and not p.active and not p.pending


def test_capture_times_match_across_float_round_trips():
    t = 1794420590.729841885
    stamp_sec, stamp_ns = int(t), int(round((t - int(t)) * 1e9))
    assert frame_key(t) == frame_key(stamp_sec + 1e-9 * stamp_ns)


def test_arguments_are_validated():
    with pytest.raises(ValueError):
        VisionPacer(max_lag_s=0)
    with pytest.raises(ValueError):
        VisionPacer(stale_wall_s=-1)
