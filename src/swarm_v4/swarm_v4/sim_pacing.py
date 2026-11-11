"""VisionPacer: keeps simulated time from running ahead of the (slow, pure-Python) RGB-D vision pipeline.

WHY
  The camera renders and the GCS detects markers in WALL-clock time (~60-100 ms per frame on the dev PC). The rest of
  the simulation runs on SIMULATED time at `speed`x. At 0.5x a 70 ms wall delay is 35 ms of simulated latency, inside
  the ~55 ms the camera model allows. At 1x / 2x the same delay becomes 70-500 ms of simulated latency: estimates go
  stale, the supervisor holds/lands and the drones never get going. That is what happened in the 1x / 2x runs.

HOW
  The camera announces every frame it starts rendering (capture time, simulated). Perception announces every frame
  it has finished (same capture time). The plant asks may_advance(t_next) before each physics step: if the oldest
  frame still being processed was captured more than `max_lag_s` of simulated time before t_next, the step waits.
  So the simulated vision latency can never exceed max_lag_s, at ANY requested speed; `speed` becomes an upper bound
  and the machine runs as fast as it can render.

  Safety valves (so a lost frame can never freeze the simulation):
    * pacing only starts after the first processed frame (perception alive and calibrated);
    * a frame that is still pending after `stale_wall_s` of WALL time is dropped (render error, DDS drop, ...);
    * camera blackout / hidden camera produce no captures, so nothing is pending and time runs freely.
No ROS imports: unit-tested in tests/test_sim_pacing.py.
"""
from __future__ import annotations

from collections import OrderedDict


def frame_key(t_capture: float) -> int:
    """Capture times travel as float seconds through several messages; match them at 10 microsecond resolution."""
    return int(round(float(t_capture) * 1e5))


class VisionPacer:
    def __init__(self, max_lag_s: float = 0.04, stale_wall_s: float = 2.0, enabled: bool = True):
        if max_lag_s <= 0 or stale_wall_s <= 0:
            raise ValueError('max_lag_s and stale_wall_s must be > 0')
        self.max_lag_s = float(max_lag_s)
        self.stale_wall_s = float(stale_wall_s)
        self.enabled = bool(enabled)
        self.active = False                      # becomes True at the first processed frame
        self.pending: OrderedDict = OrderedDict()  # key -> (t_capture, wall time announced), oldest first
        self.blocked_steps = 0
        self.stale_dropped = 0
        self.processed_frames = 0

    def captured(self, t_capture: float, wall: float):
        """Camera started rendering a frame exposed at simulated time t_capture."""
        if self.enabled:
            self.pending[frame_key(t_capture)] = (float(t_capture), float(wall))

    def processed(self, t_capture: float):
        """Perception published the result of that frame (with or without detections)."""
        self.processed_frames += 1
        self.active = self.enabled
        k = frame_key(t_capture)
        self.pending.pop(k, None)
        # frames are processed in order; anything older than this one that is still pending was lost on the way
        for old in [x for x in self.pending if x < k]:
            self.pending.pop(old)
            self.stale_dropped += 1

    def may_advance(self, sim_t_next: float, wall: float) -> bool:
        """True if the simulation may step to sim_t_next without exceeding the allowed vision latency."""
        if not (self.enabled and self.active):
            return True
        while self.pending:
            k, (t_cap, w) = next(iter(self.pending.items()))
            if wall - w > self.stale_wall_s:     # never freeze on a frame that will not arrive
                self.pending.pop(k)
                self.stale_dropped += 1
                continue
            if sim_t_next - t_cap > self.max_lag_s:
                self.blocked_steps += 1
                return False
            return True
        return True

    def stats(self) -> dict:
        return {'vision_pacing': self.enabled, 'vision_pacing_active': self.active,
                'vision_max_lag_ms': round(self.max_lag_s * 1e3, 1), 'frames_pending': len(self.pending),
                'paced_steps_blocked': self.blocked_steps, 'frames_dropped_stale': self.stale_dropped}
