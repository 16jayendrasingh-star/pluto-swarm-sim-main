"""Synthetic, deliberately simple point-mass and RC preview mapping.

Not an aerodynamic, motor, firmware, or Pluto dynamics model. Simulation only.

WHAT THIS FILE DOES:
  The simplest possible drone model: a point mass whose acceleration follows the commanded acceleration
  through a first-order lag with light drag. Used by quick, no-ROS smoke tests.

HOW IT WORKS:
  rc_to_world_accel() inverts the preview RC mapping (the same one the controller uses) back to a world
  acceleration; SimplePlant.step() low-passes that command and integrates velocity and position.
  Not an aerodynamic model - a stand-in for logic testing only.
"""

import math
import numpy as np
from dataclasses import dataclass

G = 9.80665


# Evenly spaced start positions in a row at hover height.
def initial_positions(n, spacing=0.57):
    from swarm_v4.swarm_size import check_drone_count

    check_drone_count(n, 'initial_positions')
    return np.array([[(i - (n - 1) / 2) * spacing, 0.0, 0.90] for i in range(n)], float)


# Convert an RC command into the world acceleration it nominally produces.
def rc_to_world_accel(rc, yaw=0.0, hover_rc=1500.0, roll_scale=350.0, pitch_scale=350.0, thrust_scale=75.0):
    """Nominal inverse of preview RC mapping, not measured actuation."""
    roll, pitch, _, throttle = [float(v) for v in rc]
    phi = (roll - 1500.0) / roll_scale
    theta = (pitch - 1500.0) / pitch_scale
    thrust = G + (throttle - hover_rc) / thrust_scale
    v_body = np.array(
        [thrust * math.sin(theta) * math.cos(phi), -thrust * math.sin(phi), thrust * math.cos(theta) * math.cos(phi)]
    )
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([cy * v_body[0] - sy * v_body[1], sy * v_body[0] + cy * v_body[1], v_body[2] - G])


@dataclass
class SimplePlant:
    p: np.ndarray
    v: np.ndarray
    a: np.ndarray
    lag_s: float = 0.075
    drag_s_inv: float = 0.1

    # Build a plant at position p with zero velocity/acceleration.
    @classmethod
    def create(cls, p):
        return cls(np.asarray(p, float).copy(), np.zeros(3), np.zeros(3))

    # Advance one step: lag the acceleration, then integrate velocity and position.
    def step(self, command, dt):
        if dt <= 0:
            raise ValueError('dt must be positive')
        # Stable first-order acceleration response, no artificial teleportation.
        alpha = 1 - math.exp(-dt / max(1e-6, self.lag_s))
        self.a += alpha * (np.asarray(command, float) - self.a)
        self.v += (self.a - self.drag_s_inv * self.v) * dt
        self.p += self.v * dt
