"""Clock synchronisation between the ground control station (GCS) and each drone.

WHAT THIS FILE DOES:
  Before take-off the GCS must know how each drone's clock relates to its own, because every
  safety gate in the stack compares time stamps (state age, heading age, reference age). This
  module estimates, per drone, the clock offset and the link delay from timed request/reply
  probes, says whether the swarm is synchronised well enough to fly, and converts a drone time
  stamp into GCS time.

  It is transport independent: the ROS nodes (or an MSP link) only have to report three numbers
  per probe.

HOW IT WORKS (the classic NTP exchange):
  The GCS notes its time when it sends a probe (t_send) and when the reply arrives (t_receive).
  The drone puts its own clock reading (t_drone) in the reply. Assuming the two legs take equally
  long, the drone read its clock at the midpoint, so

      offset     = t_drone - (t_send + t_receive) / 2        (drone clock minus GCS clock)
      round trip = t_receive - t_send

  The true offset cannot be further than round_trip / 2 from that estimate, so probes with a
  short round trip are the trustworthy ones: the estimate is the median offset of the few
  fastest probes in a sliding window, and the uncertainty is half their slowest round trip.

  A drone that cannot report its clock (reply without t_drone) still yields the link delay, which
  is what arrival-time stamping needs (sample time = arrival time - one-way delay).
"""
from __future__ import annotations

import math
import statistics
from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class ClockProbe:
    """One request/reply exchange. Times in seconds; drone_time_s is None if not reported."""
    gcs_send_s: float
    gcs_receive_s: float
    drone_time_s: float | None = None

    @property
    def round_trip_s(self) -> float:
        return self.gcs_receive_s - self.gcs_send_s

    @property
    def offset_s(self) -> float | None:
        """Drone clock minus GCS clock, assuming a symmetric link."""
        if self.drone_time_s is None:
            return None
        return self.drone_time_s - (self.gcs_send_s + self.gcs_receive_s) / 2.0


@dataclass
class ClockSyncConfig:
    min_probes: int = 8                  # probes needed before a drone counts as synchronised
    best_probe_count: int = 4            # how many of the fastest probes form the estimate
    window_probes: int = 32              # sliding window, so a drifting clock is followed
    max_round_trip_s: float = 0.100      # slower probes are discarded as unreliable
    max_uncertainty_s: float = 0.020     # required bound on the offset error (half round trip)
    max_offset_spread_s: float = 0.010   # the best probes must agree this closely
    max_sync_age_s: float = 5.0          # a sync older than this must be refreshed before arming
    # Tick size of the clocks being compared. A simulated clock advances in physics steps, so two
    # readings can differ by one tick without any real offset; this is added to the uncertainty.
    clock_resolution_s: float = 0.0

    def __post_init__(self):
        if not 1 <= self.best_probe_count <= self.min_probes <= self.window_probes:
            raise ValueError('need 1 <= best_probe_count <= min_probes <= window_probes')
        if min(self.max_round_trip_s, self.max_uncertainty_s, self.max_offset_spread_s,
               self.max_sync_age_s) <= 0 or self.clock_resolution_s < 0:
            raise ValueError('clock sync limits must be positive')


class DroneClock:
    """Offset and link-delay estimate for one drone."""

    def __init__(self, cfg: ClockSyncConfig | None = None):
        self.cfg = cfg or ClockSyncConfig()
        self.probes: deque = deque(maxlen=self.cfg.window_probes)
        self.rejected_probes = 0

    def add_probe(self, gcs_send_s: float, gcs_receive_s: float,
                  drone_time_s: float | None = None) -> bool:
        """Record one exchange. Returns False (and ignores it) if it is unusable."""
        probe = ClockProbe(float(gcs_send_s), float(gcs_receive_s),
                           None if drone_time_s is None else float(drone_time_s))
        values = [probe.gcs_send_s, probe.gcs_receive_s]
        if probe.drone_time_s is not None:
            values.append(probe.drone_time_s)
        usable = (all(math.isfinite(v) for v in values)
                  and 0.0 <= probe.round_trip_s <= self.cfg.max_round_trip_s)
        if not usable:
            self.rejected_probes += 1
            return False
        self.probes.append(probe)
        return True

    def _best_probes(self) -> list:
        """The fastest probes in the window (shortest round trip first)."""
        return sorted(self.probes, key=lambda probe: probe.round_trip_s)[:self.cfg.best_probe_count]

    @property
    def reports_drone_time(self) -> bool:
        return any(probe.drone_time_s is not None for probe in self.probes)

    @property
    def offset_s(self) -> float:
        """Drone clock minus GCS clock; 0 for a drone that does not report its clock."""
        offsets = [probe.offset_s for probe in self._best_probes() if probe.offset_s is not None]
        return statistics.median(offsets) if offsets else 0.0

    @property
    def offset_spread_s(self) -> float:
        offsets = [probe.offset_s for probe in self._best_probes() if probe.offset_s is not None]
        return max(offsets) - min(offsets) if offsets else 0.0

    @property
    def link_delay_s(self) -> float:
        """One-way delay: half the median round trip of the fastest probes."""
        best = self._best_probes()
        return statistics.median(probe.round_trip_s for probe in best) / 2.0 if best else math.nan

    @property
    def uncertainty_s(self) -> float:
        """Bound on the offset error: half the slowest round trip among the probes used, plus one
        clock tick."""
        best = self._best_probes()
        if not best:
            return math.inf
        return max(probe.round_trip_s for probe in best) / 2.0 + self.cfg.clock_resolution_s

    @property
    def significant_offset_s(self) -> float:
        """The offset to APPLY: 0 unless it is larger than its own uncertainty.

        Two clocks that are already the same (as in simulation, where every node runs on one
        clock) must not be 'corrected' by measurement noise.
        """
        offset = self.offset_s
        return offset if abs(offset) > self.uncertainty_s else 0.0

    def to_gcs_time(self, drone_time_s: float) -> float:
        """Convert a time stamp taken on the drone's clock into GCS time."""
        return drone_time_s - self.significant_offset_s

    def unsynced_reason(self, now_s: float | None = None) -> str | None:
        """None if this drone is synchronised well enough to fly, else why not."""
        cfg = self.cfg
        if len(self.probes) < cfg.min_probes:
            return f'only {len(self.probes)}/{cfg.min_probes} probes answered'
        if self.uncertainty_s > cfg.max_uncertainty_s:
            return f'uncertainty {self.uncertainty_s * 1e3:.1f} ms > {cfg.max_uncertainty_s * 1e3:.0f} ms'
        if self.offset_spread_s > cfg.max_offset_spread_s:
            return f'offset spread {self.offset_spread_s * 1e3:.1f} ms > {cfg.max_offset_spread_s * 1e3:.0f} ms'
        if now_s is not None and now_s - self.probes[-1].gcs_receive_s > cfg.max_sync_age_s:
            return f'last probe {now_s - self.probes[-1].gcs_receive_s:.1f} s old'
        return None

    def summary(self) -> dict:
        synced = self.unsynced_reason() is None
        return {'synced': synced,
                'probes': len(self.probes),
                'rejected_probes': self.rejected_probes,
                'reports_drone_time': self.reports_drone_time,
                'offset_ms': round(self.offset_s * 1e3, 3),
                'applied_offset_ms': round(self.significant_offset_s * 1e3, 3),
                'offset_spread_ms': round(self.offset_spread_s * 1e3, 3),
                'link_delay_ms': None if not self.probes else round(self.link_delay_s * 1e3, 3),
                'uncertainty_ms': None if not self.probes else round(self.uncertainty_s * 1e3, 3)}


class SwarmClockSync:
    """Clock synchronisation state of the whole swarm (one DroneClock per drone)."""

    def __init__(self, drone_ids, cfg: ClockSyncConfig | None = None):
        self.cfg = cfg or ClockSyncConfig()
        self.clocks = {drone: DroneClock(self.cfg) for drone in drone_ids}

    def add_probe(self, drone_id: str, gcs_send_s: float, gcs_receive_s: float,
                  drone_time_s: float | None = None) -> bool:
        clock = self.clocks.get(drone_id)
        return clock is not None and clock.add_probe(gcs_send_s, gcs_receive_s, drone_time_s)

    def unsynced_reason(self, now_s: float | None = None) -> str | None:
        """None if EVERY drone is synchronised, else the first drone's reason."""
        for drone, clock in self.clocks.items():
            reason = clock.unsynced_reason(now_s)
            if reason is not None:
                return f'{drone}: {reason}'
        return None

    def all_synced(self, now_s: float | None = None) -> bool:
        return self.unsynced_reason(now_s) is None

    def applied_offsets_s(self) -> dict:
        """Per drone, the offset to subtract from that drone's time stamps."""
        return {drone: clock.significant_offset_s for drone, clock in self.clocks.items()}

    def to_gcs_time(self, drone_id: str, drone_time_s: float) -> float:
        return self.clocks[drone_id].to_gcs_time(drone_time_s)

    def summary(self) -> dict:
        return {drone: clock.summary() for drone, clock in self.clocks.items()}
