"""TrailBuffer: a bounded polyline of a drone's path.

A new point is only accepted when it moved at least `min_step_m` from the last one, so a hovering drone does not
fill the buffer. Two ways to use it:

  * RViz: call track(point) and read .points (the last `max_points` accepted points).
  * PyBullet: call step(point); when it returns a segment (previous, new) draw that segment, hand the debug-item id
    back with push_item(), and remove whatever push_item() returns (the segment that fell off the end).
"""
from __future__ import annotations

from collections import deque

import numpy as np


class TrailBuffer:
    def __init__(self, max_points: int = 150, min_step_m: float = 0.03):
        if max_points < 2:
            raise ValueError('max_points must be >= 2')
        if min_step_m <= 0:
            raise ValueError('min_step_m must be > 0')
        self.max_points = int(max_points)
        self.min_step_m = float(min_step_m)
        self.points: deque = deque(maxlen=self.max_points)
        self.items: deque = deque()
        self.last = None

    def step(self, point):
        """Accept `point` if it is finite and far enough from the last one; return (previous, new) or None."""
        p = np.asarray(point, dtype=float)
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            return None
        if self.last is None:
            self.last = p.copy()
            self.points.append(p.copy())
            return None
        if float(np.linalg.norm(p - self.last)) < self.min_step_m:
            return None
        seg = (self.last, p.copy())
        self.last = p.copy()
        self.points.append(p.copy())
        return seg

    track = step                                  # RViz users only care about .points

    def push_item(self, item):
        """Remember a renderer handle for the newest segment; return the oldest handle once over the limit."""
        self.items.append(item)
        if len(self.items) > self.max_points - 1:
            return self.items.popleft()
        return None

    def clear(self):
        """Forget everything; return the renderer handles so the caller can delete them."""
        old = list(self.items)
        self.items.clear()
        self.points.clear()
        self.last = None
        return old
