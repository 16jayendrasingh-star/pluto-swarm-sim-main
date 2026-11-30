"""OOSM checkpoint optimization should agree with full replay."""

import numpy as np
from swarm_v4.state_layer.filter_core import DroneEstimator, Packet


def test_checkpointed_replay_equals_forced_full_replay():
    f = DroneEstimator('D1')
    g = DroneEstimator('D1')
    source = []
    j = 0
    for t in np.arange(0.2, 0.85, 0.04):
        source.append(
            (
                t + 0.02,
                Packet(
                    'xy', float(t), float(t + 0.02), (0.15 * float(t), 0.03, float('nan')), (0.03, 0.03, 0.03), seq=j
                ),
            )
        )
        j += 1
        source.append(
            (
                t + 0.05,
                Packet(
                    'cam1',
                    float(t),
                    float(t + 0.05),
                    (float('nan'), float('nan'), 1.0 + 0.08 * float(t)),
                    (0.03, 0.03, 0.05),
                    seq=j,
                ),
            )
        )
        j += 1
        source.append(
            (
                t + 0.27,
                Packet(
                    'baro',
                    float(t),
                    float(t + 0.27),
                    (float('nan'), float('nan'), 1.0 + 0.08 * float(t) + 0.01),
                    (0.1, 0.1, 0.1),
                    seq=j,
                ),
            )
        )
        j += 1
    source.sort(key=lambda e: e[0])
    for now, p in source:
        assert f.add(p, now)
        assert g.add(p, now)
        a = f.estimate(now)
        # Force independent replay without snapshots or memoization.
        g._snapshots = []
        g._dirty = True
        g._dirty_since = float('-inf')
        g._cached = None
        b = g.estimate(now)
        np.testing.assert_allclose(a.x, b.x, rtol=1e-9, atol=1e-9)
        np.testing.assert_allclose(a.P, b.P, rtol=1e-9, atol=1e-9)
        assert a.status == b.status


def test_checkpoint_matches_full_replay_with_sporadic_estimate_calls():
    """Regression: estimate() called only every ~0.8 s let stale snapshots seed the anchor."""
    import random

    r = random.Random(0)
    ev = []
    seq = 0
    t = 0.0
    while t < 4.0:
        ev.append((t + 0.008, Packet('xy', t, t + 0.008, (0.3 * t, 0.1, float('nan')), (0.02, 0.02, 0.05), seq=seq)))
        seq += 1
        ev.append(
            (
                t + 0.008,
                Packet(
                    'cam1',
                    t,
                    t + 0.008,
                    (float('nan'), float('nan'), 1.2 + 0.2 * np.sin(1.5 * t) + r.gauss(0, 0.03)),
                    (0.03, 0.03, 0.035),
                    seq=seq,
                ),
            )
        )
        seq += 1
        t += 1 / 30
    tb = 0.0
    while tb < 4.0:
        a = tb + r.uniform(0.2, 0.6)
        ev.append(
            (
                a,
                Packet(
                    'baro',
                    tb,
                    a,
                    (float('nan'), float('nan'), 1.28 + 0.2 * np.sin(1.5 * tb)),
                    (0.09, 0.09, 0.09),
                    seq=seq,
                ),
            )
        )
        seq += 1
        tb += 0.04
    ev.sort(key=lambda q: q[0])
    f = DroneEstimator('A')
    g = DroneEstimator('A')
    nextq = 0.0
    for now, p in ev:
        assert f.add(p, now) == g.add(p, now)
        if now >= nextq:
            nextq = now + 0.8
            a = f.estimate(now)
            g._snapshots = []
            g._dirty = True
            g._dirty_since = float('-inf')
            g._cached = None
            b = g.estimate(now)
            np.testing.assert_allclose(a.x, b.x, rtol=1e-9, atol=1e-9)
