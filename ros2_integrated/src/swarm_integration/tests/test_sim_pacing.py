from swarm_simulation.sim_pacing import VisionPacer, frame_key


def test_pacer_activates_only_after_perception_is_alive():
    pacer = VisionPacer(max_lag_s=0.1)
    pacer.captured(1.0, 10.0)
    assert pacer.may_advance(2.0, 10.1)
    pacer.processed(1.0)
    pacer.captured(2.0, 10.2)
    assert pacer.may_advance(2.09, 10.25)
    assert not pacer.may_advance(2.11, 10.25)


def test_pacer_drops_lost_frame_instead_of_deadlocking():
    pacer = VisionPacer(max_lag_s=0.1, stale_wall_s=0.5)
    pacer.processed(0.0)
    pacer.captured(1.0, 5.0)
    assert not pacer.may_advance(1.2, 5.1)
    assert pacer.may_advance(1.2, 5.6)
    assert pacer.stats()['frames_dropped_stale'] == 1


def test_capture_timestamp_matching_tolerates_float_round_trip():
    assert frame_key(1.234560001) == frame_key(1.234559999)
