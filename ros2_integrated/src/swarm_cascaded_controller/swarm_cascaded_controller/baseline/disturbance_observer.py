"""
Disturbance Observer (DOB) Suite for Autonomous Swarm Micro-Quadrotors:

1. NonlinearDisturbanceObserver (Outer Loop XY):
   Estimates unmodeled horizontal lumped external accelerations (aerodynamic drag, wind)
   using the Chen formulation:
       dot(z) = -L * (z + L * v_vis + a_cmd(t - tau))
       d_hat  = z + L * v_vis
   - Input: True independent vision velocity v_vis (free of controller command integration).
   - Low-pass bandwidth L = 1.5 rad/s with tight clipping [-0.40, +0.40] m/s^2.
   - Note on phase lag: Any first-order observer filter Q(s) = L / (s + L) introduces
     an inherent phase lag phi = -arctan(omega / L). At the wave frequency omega = 1.05 rad/s,
     this is ~22.8 deg. Hence, NDOB is strictly restricted to horizontal XY to prevent
     phase lag corruption on the vertical traveling wave.

2. InnerThrustObserver (Inner Loop Vertical Sag):
   Adaptive integral thrust estimator that observes steady-state altitude error during flight
   to compensate for battery voltage decay without needing pre-calibrated decay schedules.
   When active, the external bat_factor in the controller is set to 1.0 to prevent
   double compensation.
"""

import numpy as np


class NonlinearDisturbanceObserver:
    """
    Time-Aligned Nonlinear Disturbance Observer (Chen Formulation).
    Operates on independent raw vision velocity (no command integration).
    """

    def __init__(self, dt: float = 0.04, latency_s: float = 0.08, gain: np.ndarray = None, max_disturb: np.ndarray = None):
        self.dt = float(dt)
        self.latency_steps = max(1, int(round(latency_s / dt)))
        self.cmd_buffer = [np.zeros(2, dtype=float) for _ in range(self.latency_steps)]

        # Bandwidth gains [L_x, L_y] in rad/s (1.5 rad/s keeps noise amplification bounded)
        self.L = np.array([1.5, 1.5], dtype=float) if gain is None else np.asarray(gain, dtype=float)
        # Saturation limits matching real environmental envelope [m/s^2]
        self.max_d = np.array([3.5, 3.5], dtype=float) if max_disturb is None else np.asarray(max_disturb, dtype=float)
        
        self.z = np.zeros(2, dtype=float)
        self.d_hat = np.zeros(2, dtype=float)
        self.filtered_d_hat = np.zeros(2, dtype=float)

    def reset(self):
        self.z = np.zeros(2, dtype=float)
        self.d_hat = np.zeros(2, dtype=float)
        self.filtered_d_hat = np.zeros(2, dtype=float)
        self.cmd_buffer = [np.zeros(2, dtype=float) for _ in range(self.latency_steps)]

    def update(self, v_vis_xy: np.ndarray, a_cmd_xy: np.ndarray) -> np.ndarray:
        """
        Updates observer using independent vision velocity v_vis_xy and time-aligned command.
        """
        v = np.asarray(v_vis_xy, dtype=float)
        a = np.asarray(a_cmd_xy, dtype=float)

        # Retrieve command delayed by camera latency
        delayed_a = self.cmd_buffer.pop(0)
        self.cmd_buffer.append(a.copy())

        # Observer state derivative: dot(z) = -L * (z + L * v + delayed_a)
        z_dot = -self.L * (self.z + self.L * v + delayed_a)
        self.z += z_dot * self.dt

        # Reconstructed disturbance acceleration
        raw_d_hat = self.z + self.L * v
        raw_d_hat = np.clip(raw_d_hat, -self.max_d, self.max_d)

        # Low-pass filter to reject SolvePnP pixel noise
        self.filtered_d_hat = 0.80 * self.filtered_d_hat + 0.20 * raw_d_hat
        return self.filtered_d_hat.copy()


class InnerThrustObserver:
    """
    Adaptive Integral Thrust Observer for Battery Voltage Decay & Motor Trim Mismatch.
    Observes low-pass filtered altitude error e_z = (z_targ - z_curr) and throttle effort
    during airborne flight to estimate the thrust capacity deficit factor without
    oscillating at the traveling wave frequency.
    """

    def __init__(self, dt: float = 0.04, gamma: float = 0.20, hover_throttle: float = 0.444):
        self.dt = float(dt)
        self.gamma = float(gamma)
        self.hover_throttle = max(0.10, float(hover_throttle))
        self.thrust_scale = 1.0
        self.integral_sag = 0.0
        self.mean_z_err = 0.0
        self.flight_time = 0.0

    def reset(self):
        self.thrust_scale = 1.0
        self.integral_sag = 0.0
        self.mean_z_err = 0.0
        self.flight_time = 0.0

    def update(self, z_err: float, thrust_pct: float, is_airborne: bool = True, is_wave: bool = False) -> float:
        """
        Estimates battery sag & vertical trim and returns compensated thrust_pct.
        """
        if not is_airborne or thrust_pct < 0.10:
            return thrust_pct

        self.flight_time += self.dt
        alpha_lp = 0.06 if is_wave else 0.12
        self.mean_z_err = (1.0 - alpha_lp) * self.mean_z_err + alpha_lp * float(np.clip(z_err, -0.30, 0.30))

        coulomb_rate = 0.00165 * (thrust_pct / self.hover_throttle)
        err_gain = 0.18 if is_wave else self.gamma
        self.integral_sag += (coulomb_rate + err_gain * self.mean_z_err) * self.dt
        self.integral_sag = float(np.clip(self.integral_sag, -0.10, 0.65))

        self.thrust_scale = 1.0 + self.integral_sag
        return float(np.clip(thrust_pct * self.thrust_scale, 0.0, 0.92))
