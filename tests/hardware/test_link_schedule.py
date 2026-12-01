"""Williams-design send schedule for the Pluto links (2026-12-01, off by default)."""
import copy
import itertools
import time

import pytest

from swarm_v4.hardware import pluto_link as L
from swarm_v4.hardware.config import HardwareConfigError, build_config
from swarm_v4.hardware.link_schedule import SlotClock, williams_rows
from swarm_v4.hardware.mock_pluto import MockPluto


@pytest.mark.parametrize('n', range(1, 11))
def test_williams_rows_are_latin_and_carry_over_balanced(n):
    rows = williams_rows(n)
    assert len(rows) == (n if n % 2 == 0 else 2 * n)
    for r in rows:                                          # every row is a permutation
        assert sorted(r) == list(range(n))
    for col in range(n):                                    # every drone in every position equally often
        counts = [sum(r[col] == d for r in rows) for d in range(n)]
        assert len(set(counts)) == 1
    pairs = {}                                              # every ordered pair adjacent equally often
    for r in rows:
        for a, b in zip(r, r[1:]):
            pairs[(a, b)] = pairs.get((a, b), 0) + 1
    if n > 1:
        assert set(pairs) == set(itertools.permutations(range(n), 2))
        assert len(set(pairs.values())) == 1


def test_n4_first_rows():
    assert williams_rows(4) == [[0, 1, 3, 2], [1, 2, 0, 3], [2, 3, 1, 0], [3, 0, 2, 1]]


@pytest.mark.parametrize('n', [1, 2, 3, 4, 5])
def test_slot_clock_one_slot_per_round_distinct_and_gap_below_two_periods(n):
    ids = [f'D{i + 1}' for i in range(n)]
    P = 0.02
    c = SlotClock(ids, P, t0=100.0)
    times = {d: [] for d in ids}
    for d in ids:
        t = 99.0
        while True:
            t = c.next_slot(d, t)
            if t > 100.0 + 40 * P:
                break
            times[d].append(t)
    for k in range(40):                                     # one slot per drone per round, all distinct
        lo, hi = 100.0 + k * P - 1e-9, 100.0 + (k + 1) * P - 1e-9
        in_round = sorted(round((t - lo) / (P / n)) for d in ids for t in times[d] if lo <= t < hi)
        assert in_round == list(range(n))
    for d in ids:
        gaps = [b - a for a, b in zip(times[d], times[d][1:])]
        assert max(gaps) < 2 * P and min(gaps) > 0
        assert sum(gaps) / len(gaps) == pytest.approx(P, rel=0.06)   # still rc_hz on average


def test_config_default_is_free_and_rejects_unknown():
    cfg = build_config({'drones': {'D1': {'ip': '127.0.0.1'}}})
    assert cfg['link']['schedule'] == 'free'
    with pytest.raises(HardwareConfigError):
        build_config({'drones': {'D1': {'ip': '127.0.0.1'}}, 'link': {'schedule': 'random'}})


def _cfg():
    cfg = copy.deepcopy(build_config({'drones': {'D1': {'ip': '127.0.0.1'}, 'D2': {'ip': '127.0.0.2'}}}))
    cfg['link'].update(reconnect_s=0.05, connect_timeout_s=0.3)
    return cfg


@pytest.mark.parametrize('mode', ['free', 'williams'])
def test_links_stream_at_rc_hz_in_both_modes(mode):
    drones = [MockPluto().start() for _ in range(3)]
    cfg = _cfg()
    ids = ['D1', 'D2', 'D3']
    slots = SlotClock(ids, 1.0 / cfg['link']['rc_hz'], time.monotonic()) if mode == 'williams' else None
    links = [L.PlutoLink(d, '127.0.0.1', m.port, cfg, slot_clock=slots) for d, m in zip(ids, drones)]
    try:
        for k in links:
            k.start()
        time.sleep(1.5)
        for k in links:
            s = k.snapshot()
            assert s.link_ok and s.schedule == mode
            assert 60 <= s.packets_sent <= 80                    # ~50 Hz for ~1.4 s after connecting
            assert s.send_gap_p50_ms is not None and s.send_gap_max_ms < 45
    finally:
        for k in links:
            k.stop(action='disarm')
        for m in drones:
            m.stop()
