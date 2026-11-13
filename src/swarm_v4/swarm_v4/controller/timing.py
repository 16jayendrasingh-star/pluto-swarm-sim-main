"""Timing and latency telemetry for swarm communication streams.

WHAT THIS FILE DOES:
  Monitors inter-message arrival periods, jitter percentiles, header timestamp offsets,
  and calculates effective physical sensor ages for safety gating in the controller.

HOW IT WORKS:
  1. TimingMonitor:
     - Maintains rolling circular buffers of arrival time intervals and (arrival - header) stamp offsets.
     - Detects non-monotonic (duplicate or backwards) header timestamps across topics.
     - Computes statistical summaries (median arrival Hz, 95th and 99th percentile intervals).
  2. Effective Sensor Ages:
     - Parses sensor freshness telemetry reported by the estimator filter (XY and freshest Z channel).
     - Incorporates communication elapsed time and safety guard margins to detect delayed sensor pipelines.
"""

from __future__ import annotations
from collections import deque
from dataclasses import dataclass, field
import math
import numpy as np


@dataclass
class _Stream:
    periods: deque = field(default_factory=lambda: deque(maxlen=256))
    stamp_offsets: deque = field(default_factory=lambda: deque(maxlen=256))
    last_arrival: float | None = None
    last_stamp: float | None = None
    count: int = 0
    duplicate_stamp: int = 0
    backwards_stamp: int = 0


class TimingMonitor:
    def __init__(self):
        self._streams = {}

    # Records message arrival and header timestamps to track message intervals and clock offsets.
    def observe(self, stream: str, arrival_s: float, stamp_s: float | None = None) -> None:
        if not math.isfinite(arrival_s):
            return
        st = self._streams.setdefault(stream, _Stream())
        if st.last_arrival is not None and arrival_s > st.last_arrival:
            st.periods.append(arrival_s - st.last_arrival)
        st.last_arrival = arrival_s
        st.count += 1
        if stamp_s is not None and math.isfinite(stamp_s):
            st.stamp_offsets.append(arrival_s - stamp_s)
            if st.last_stamp is not None:
                if stamp_s == st.last_stamp:
                    st.duplicate_stamp += 1
                elif stamp_s < st.last_stamp:
                    st.backwards_stamp += 1
            st.last_stamp = stamp_s

    # Generates a statistical summary dictionary (arrival Hz, p95/p99 intervals, anomalies) for all streams.
    def snapshot(self):
        out = {}
        for name, s in self._streams.items():
            p = np.asarray(s.periods, dtype=float)
            off = np.asarray(s.stamp_offsets, dtype=float)
            out[name] = {
                'received': s.count,
                'observed_arrival_hz': float(1 / np.median(p)) if len(p) else None,
                'arrival_interval_p95_ms': float(np.percentile(p, 95) * 1000) if len(p) else None,
                'arrival_interval_p99_ms': float(np.percentile(p, 99) * 1000) if len(p) else None,
                # Offset can be negative for already-predicted states or future setpoints.
                'receive_minus_header_stamp_p99_ms': float(np.percentile(off, 99) * 1000) if len(off) else None,
                'duplicate_header_stamps': s.duplicate_stamp,
                'backwards_header_stamps': s.backwards_stamp,
            }
        return out


# Computes effective ages of XY and freshest Z sensor observations with latency margin compensation.
def effective_sensor_ages(health: dict, seconds_since_health_arrival: float, guard_s: float = 0.0):
    """Read estimator V2 `age_s` dict: XY and freshest eligible Z source.

    Since that health JSON lacks an estimator publication timestamp, guard_s
    is a manually bounded margin; this is not a measurement of actual latency.
    """
    ages = health.get('age_s')
    if not isinstance(ages, dict):
        return None
    xy = ages.get('xy')
    z_candidates = [ages.get(ch) for ch in ('cam1', 'cam2', 'baro')]

    def valid(x):
        return isinstance(x, (int, float)) and math.isfinite(x) and x >= 0

    zs = [float(z) for z in z_candidates if valid(z)]
    if not valid(xy) or not zs:
        return None
    if not math.isfinite(seconds_since_health_arrival) or seconds_since_health_arrival < -0.02:
        return None
    lapse = max(0.0, seconds_since_health_arrival) + guard_s
    return float(xy) + lapse, min(zs) + lapse
