"""Finite-horizon linear MPC for the simulation's nominal acceleration."""
import math

import numpy as np


class LinearMPC:
    """Track a local constant-acceleration reference with a double-integrator model.

    The cost penalizes position error, velocity error and acceleration relative
    to the reference. Backward Riccati recursion solves the unconstrained
    horizon problem once. Each tick uses the first move from the current
    estimated state. The controller applies velocity and acceleration limits
    and runs its coupled safety QP on that move.
    """

    def __init__(self, rate_hz):
        dt = 1.0 / rate_hz
        transition = np.array([[1.0, dt], [0.0, 1.0]])
        input_vector = np.array([0.5 * dt**2, dt])
        steps = math.ceil(1.2 * rate_hz)
        # Altitude has more velocity damping to account for barometer lag.
        gains = []
        for position_weight, velocity_weight in ((7.0, 1.0), (7.0, 1.0), (4.0, 2.0)):
            cost = np.diag([position_weight, velocity_weight])
            value = cost.copy()
            for _ in range(steps):
                cross = transition.T @ value @ input_vector
                gain = cross / (1.0 + input_vector @ value @ input_vector)
                value = cost + transition.T @ value @ transition - np.outer(cross, gain)
            gains.append(gain)
        position_gain, self.velocity_gain = np.array(gains).T
        self.position_to_velocity = position_gain / self.velocity_gain

    def target_velocity(self, position_error, reference_velocity):
        """Express the first move as velocity feedback so the shared caps apply."""
        return reference_velocity + self.position_to_velocity * position_error
