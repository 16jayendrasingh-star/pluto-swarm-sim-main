"""Parsing and validation of run-time options that come in as command-line / launch strings.

Kept free of ROS so the launch file, the shell wrapper and the tests all use the same rules.

  parse_speed('2x') -> 2.0       simulation speed relative to real time ('1x', '2x', '0.5x', '1', '1.5')
  parse_bool('true') -> True     'true/false/yes/no/on/off/1/0'
  MIN_SPEED, MAX_SPEED           accepted speed range (the plant refuses anything outside it)
"""
from __future__ import annotations

import math

MIN_SPEED = 0.05
MAX_SPEED = 2.0

_TRUE = ('1', 'true', 'yes', 'on')
_FALSE = ('0', 'false', 'no', 'off')


def parse_speed(text) -> float:
    """'2x' / '2X' / '0.5x' / '1' / 1.5 -> float simulation speed (1.0 = real time)."""
    s = str(text).strip().lower().replace(' ', '')
    if s.endswith('x'):
        s = s[:-1]
    try:
        v = float(s)
    except ValueError:
        raise ValueError(f'speed {text!r}: write a number or a multiplier such as 0.5x, 1x or 2x') from None
    if not math.isfinite(v) or not MIN_SPEED <= v <= MAX_SPEED:
        raise ValueError(f'speed {text!r}: must be between {MIN_SPEED:g}x and {MAX_SPEED:g}x')
    return v


def parse_bool(text) -> bool:
    s = str(text).strip().lower()
    if s in _TRUE:
        return True
    if s in _FALSE:
        return False
    raise ValueError(f'{text!r} is not a boolean (use true/false)')
