"""Drone colours. Actual path = the drone's colour; desired path = the same hue, darkened."""
from __future__ import annotations

PALETTE = [(0.10, 0.42, 0.95), (0.92, 0.16, 0.16), (0.85, 0.35, 0.78), (0.05, 0.75, 0.78),
           (0.95, 0.60, 0.10), (0.35, 0.75, 0.25), (0.55, 0.25, 0.75), (0.25, 0.85, 0.55),
           (0.85, 0.85, 0.15), (0.45, 0.45, 0.45)]


def drone_color(k: int):
    """RGB (0..1) for the k-th drone (wraps around if there were ever more than ten)."""
    return PALETTE[int(k) % len(PALETTE)]


def darker(color, factor: float = 0.35):
    """Same hue, darker: used for the desired path and the target marker so they read as 'the plan'."""
    return tuple(float(c) * factor for c in color)
