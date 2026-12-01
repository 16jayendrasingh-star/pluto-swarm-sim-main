"""Send-slot schedule for the Pluto links: Williams design (balanced Latin square). 2026-12-01, OFF by default.

hardware config `link.schedule`:
  free      (default) every PlutoLink thread sends on its own rc_hz timer; the threads' relative timing is whatever
            it happened to be at start-up and stays fixed for the flight.
  williams  every rc period (one "round") is split into n equal slots, n = number of drones the bridge runs (fixed for
            the whole run; a drone that is down just leaves its slot empty, the others keep theirs). The order of the
            drones inside a round follows one row of a Williams design and the row advances every round, so over one
            cycle (n rounds for even n, 2n for odd n)
              * every drone sends in every slot position equally often (equal mean command age), and
              * every drone directly follows every other drone equally often (first-order carry-over balance).

Safety: the schedule only decides WHEN the next send is due. A link thread that is late still sends immediately (it never
waits for a missed slot), connects/reconnects send at once, and the gap between two sends of one drone is always below
two rc periods (40 ms at 50 Hz; firmware RX timeout 0.5 s). Each drone keeps its own thread and socket.
"""
from __future__ import annotations

import math

SCHEDULES = ('free', 'williams')


def williams_rows(n: int) -> list[list[int]]:
    """Rows of a Williams design for n treatments (here: drone indices 0..n-1).

    First row 0, 1, n-1, 2, n-2, ...; row i adds i (mod n). For odd n the mirrored rows are appended (2n rows), which
    is what makes the carry-over balanced for odd n."""
    if n < 1:
        raise ValueError('williams_rows needs n >= 1')
    first, lo, hi, take_lo = [0], 1, n - 1, True
    while len(first) < n:
        if take_lo:
            first.append(lo)
            lo += 1
        else:
            first.append(hi)
            hi -= 1
        take_lo = not take_lo
    rows = [[(x + i) % n for x in first] for i in range(n)]
    if n % 2:
        rows += [list(reversed(r)) for r in rows]
    return rows


class SlotClock:
    """Shared, read-only slot timetable (thread-safe: nothing changes after __init__)."""

    def __init__(self, drone_ids, period_s: float, t0: float):
        self.ids = list(drone_ids)
        if not self.ids:
            raise ValueError('SlotClock needs at least one drone')
        self.n = len(self.ids)
        self.period = float(period_s)
        self.slot = self.period / self.n
        self.t0 = float(t0)
        self.rows = williams_rows(self.n)
        # pos[d][k] = slot index of drone d in row k
        self.pos = {d: [row.index(i) for row in self.rows] for i, d in enumerate(self.ids)}

    def slot_time(self, d, k: int) -> float:
        return self.t0 + k * self.period + self.pos[d][k % len(self.rows)] * self.slot

    def next_slot(self, d, after: float) -> float:
        """The first slot of drone d strictly after `after` (monotonic seconds)."""
        k = max(0, int(math.floor((after - self.t0) / self.period)))
        while True:                      # at most 2 iterations
            t = self.slot_time(d, k)
            if t > after:
                return t
            k += 1
