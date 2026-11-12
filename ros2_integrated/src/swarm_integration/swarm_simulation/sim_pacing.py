"""Bound simulated time so the asynchronous RGB-D pipeline cannot become stale.

The camera announces captures and perception announces completed frames.  The
plant pauses /clock before the oldest in-flight frame exceeds ``max_lag_s``.
This changes only clock pacing; it never supplies measurements to dynamics or
control.  Lost frames expire in wall time so pacing cannot deadlock the run.
"""
from __future__ import annotations

from collections import OrderedDict


def frame_key(t_capture: float) -> int:
    """Match float timestamps after ROS message round-trips."""
    return int(round(float(t_capture) * 1e5))


class VisionPacer:
    def __init__(self, max_lag_s: float = 0.115, stale_wall_s: float = 2.0, enabled: bool = True):
        if max_lag_s <= 0 or stale_wall_s <= 0:
            raise ValueError('max_lag_s and stale_wall_s must be > 0')
        self.max_lag_s = float(max_lag_s)
        self.stale_wall_s = float(stale_wall_s)
        self.enabled = bool(enabled)
        self.active = False
        self.pending: OrderedDict[int, tuple[float, float]] = OrderedDict()
        self.blocked_steps = 0
        self.stale_dropped = 0
        self.processed_frames = 0

    def captured(self, t_capture: float, wall: float):
        if self.enabled:
            self.pending[frame_key(t_capture)] = (float(t_capture), float(wall))

    def processed(self, t_capture: float):
        self.processed_frames += 1
        self.active = self.enabled
        key = frame_key(t_capture)
        self.pending.pop(key, None)
        for old in [candidate for candidate in self.pending if candidate < key]:
            self.pending.pop(old)
            self.stale_dropped += 1

    def may_advance(self, sim_t_next: float, wall: float) -> bool:
        if not (self.enabled and self.active):
            return True
        while self.pending:
            key, (capture, announced) = next(iter(self.pending.items()))
            if wall - announced > self.stale_wall_s:
                self.pending.pop(key)
                self.stale_dropped += 1
                continue
            if sim_t_next - capture > self.max_lag_s:
                self.blocked_steps += 1
                return False
            return True
        return True

    def stats(self) -> dict:
        return {
            'vision_pacing': self.enabled,
            'vision_pacing_active': self.active,
            'vision_max_lag_ms': round(self.max_lag_s * 1e3, 1),
            'frames_pending': len(self.pending),
            'paced_steps_blocked': self.blocked_steps,
            'frames_dropped_stale': self.stale_dropped,
            'frames_processed': self.processed_frames,
        }
