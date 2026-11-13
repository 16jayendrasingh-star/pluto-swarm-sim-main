"""GCS <-> drone clock synchronisation (state_layer/clock_sync.py)."""
import numpy as np
import pytest

from swarm_v4.state_layer.clock_sync import ClockSyncConfig, DroneClock, SwarmClockSync


def exchange(clock, true_offset_s, rng, t=100.0, count=12, up_s=(0.002, 0.006), down_s=(0.002, 0.006)):
    """Simulate `count` probes over a link with random uplink/downlink delays."""
    for _ in range(count):
        up, down = rng.uniform(*up_s), rng.uniform(*down_s)
        drone_reads_clock_at = t + up
        clock.add_probe(t, t + up + down, drone_reads_clock_at + true_offset_s)
        t += 0.1
    return t


@pytest.mark.parametrize('true_offset_s', [0.0, 0.5, -3.25, 1234.5])
def test_offset_recovered_within_stated_uncertainty(true_offset_s):
    clock = DroneClock()
    exchange(clock, true_offset_s, np.random.default_rng(1))
    assert clock.unsynced_reason() is None
    assert abs(clock.offset_s - true_offset_s) <= clock.uncertainty_s
    assert clock.uncertainty_s < 0.006                      # half of the worst 12 ms round trip


def test_drone_stamp_is_converted_to_gcs_time():
    clock = DroneClock()
    exchange(clock, 0.5, np.random.default_rng(2))
    gcs_event_time = 250.0
    assert abs(clock.to_gcs_time(gcs_event_time + 0.5) - gcs_event_time) <= clock.uncertainty_s


def test_identical_clocks_are_not_corrected_by_noise():
    """Same clock on both sides (simulation): measurement noise must not shift any stamp."""
    clock = DroneClock()
    exchange(clock, 0.0, np.random.default_rng(3), up_s=(0.001, 0.009), down_s=(0.001, 0.009))
    assert clock.significant_offset_s == 0.0
    assert clock.to_gcs_time(42.0) == 42.0


def test_not_synced_until_enough_probes():
    clock = DroneClock(ClockSyncConfig(min_probes=8))
    exchange(clock, 0.2, np.random.default_rng(4), count=7)
    assert 'probes' in clock.unsynced_reason()
    exchange(clock, 0.2, np.random.default_rng(5), count=1)
    assert clock.unsynced_reason() is None


def test_slow_or_invalid_probes_are_rejected():
    clock = DroneClock()
    assert not clock.add_probe(10.0, 10.5, 10.2)            # 500 ms round trip
    assert not clock.add_probe(10.0, 9.9, 10.0)             # reply before request
    assert not clock.add_probe(10.0, float('nan'), 10.0)
    assert clock.rejected_probes == 3 and len(clock.probes) == 0


def test_a_slow_link_blocks_sync():
    clock = DroneClock(ClockSyncConfig(max_uncertainty_s=0.020))
    exchange(clock, 0.0, np.random.default_rng(6), up_s=(0.03, 0.04), down_s=(0.03, 0.04))
    assert 'uncertainty' in clock.unsynced_reason()


def test_a_jumping_clock_blocks_sync():
    clock = DroneClock()
    t = exchange(clock, 0.0, np.random.default_rng(7), count=6)
    exchange(clock, 0.3, np.random.default_rng(8), t=t, count=6)   # the drone clock stepped by 300 ms
    assert 'spread' in clock.unsynced_reason()


def test_stale_sync_must_be_refreshed():
    clock = DroneClock(ClockSyncConfig(max_sync_age_s=5.0))
    last = exchange(clock, 0.1, np.random.default_rng(9))
    assert clock.unsynced_reason(now_s=last + 1.0) is None
    assert 'old' in clock.unsynced_reason(now_s=last + 10.0)


def test_drone_without_a_clock_still_gives_link_delay():
    clock = DroneClock()
    for k in range(10):
        clock.add_probe(k * 0.1, k * 0.1 + 0.010)           # no drone time in the reply
    assert clock.unsynced_reason() is None
    assert not clock.reports_drone_time
    assert clock.offset_s == 0.0
    assert clock.link_delay_s == pytest.approx(0.005)


def test_swarm_is_synced_only_when_every_drone_is():
    swarm = SwarmClockSync(['D1', 'D2'])
    rng = np.random.default_rng(10)
    exchange(swarm.clocks['D1'], 0.4, rng)
    assert swarm.unsynced_reason().startswith('D2')
    assert not swarm.add_probe('D9', 0.0, 0.01, 0.0)        # unknown drone is ignored
    exchange(swarm.clocks['D2'], -0.7, rng)
    assert swarm.all_synced()
    offsets = swarm.applied_offsets_s()
    assert offsets['D1'] == pytest.approx(0.4, abs=0.006) and offsets['D2'] == pytest.approx(-0.7, abs=0.006)
    assert swarm.to_gcs_time('D1', 100.4) == pytest.approx(100.0, abs=0.006)
    assert swarm.summary()['D1']['synced'] is True
