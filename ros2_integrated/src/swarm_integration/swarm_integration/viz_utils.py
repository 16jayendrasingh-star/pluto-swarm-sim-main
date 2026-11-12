"""Small shared helpers for draw-only desired/actual trajectory overlays."""
from collections import deque

import numpy as np


PALETTE = [(0.10, 0.42, 0.95), (0.92, 0.16, 0.16), (0.85, 0.35, 0.78), (0.05, 0.75, 0.78),
           (0.95, 0.60, 0.10), (0.35, 0.75, 0.25), (0.55, 0.25, 0.75), (0.25, 0.85, 0.55),
           (0.85, 0.85, 0.15), (0.45, 0.45, 0.45)]


def drone_color(index):
    return PALETTE[int(index) % len(PALETTE)]


def darker(color, factor=0.35):
    return tuple(float(component) * factor for component in color)


class TrailBuffer:
    def __init__(self, max_points=150, min_step_m=0.03):
        if max_points < 2 or min_step_m <= 0:
            raise ValueError('trail requires max_points >= 2 and min_step_m > 0')
        self.max_points = int(max_points)
        self.min_step_m = float(min_step_m)
        self.points = deque(maxlen=self.max_points)
        self.items = deque()
        self.last = None

    def step(self, point):
        point = np.asarray(point, dtype=float)
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            return None
        if self.last is None:
            self.last = point.copy()
            self.points.append(point.copy())
            return None
        if float(np.linalg.norm(point - self.last)) < self.min_step_m:
            return None
        segment = self.last, point.copy()
        self.last = point.copy()
        self.points.append(point.copy())
        return segment

    track = step

    def push_item(self, item):
        self.items.append(item)
        if len(self.items) > self.max_points - 1:
            return self.items.popleft()
        return None
