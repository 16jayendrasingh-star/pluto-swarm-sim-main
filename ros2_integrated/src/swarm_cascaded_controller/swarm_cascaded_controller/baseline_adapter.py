"""Adapt the baseline PID/DOB to acceleration candidates before the existing safety QP."""
import math
import numpy as np
from .baseline.pid_controller import CascadedPIDController


class BaselinePIDAdapter:
    def __init__(self, rate_hz, dob_mode, max_tilt_rad, gains=None):
        self.config = {
            'system': {'control_freq_hz': rate_hz},
            'control': {'kp_xy': 3.2, 'kd_xy': 2.4, 'ki_xy': 0.05,
                        'kp_z': 8.5, 'kd_z': 5.0, 'ki_z': 1.8,
                        'kp_z_wave': 7.5, 'kd_z_wave': 5.0,
                        'integral_limit_xy': 0.5, 'integral_limit_z': 1.2,
                        'max_tilt_deg': math.degrees(max_tilt_rad)},
            # Nominal acceleration-to-thrust mapping. Actual plant parameters
            # and mismatch stay private to the simulated airframe.
            'drone_physical': {'mass_kg': 0.050, 'twr_fresh': 2.25},
        }
        allowed = {'kp_xy', 'kd_xy', 'ki_xy', 'kp_z', 'kd_z', 'ki_z', 'kp_z_wave', 'kd_z_wave', 'kp_xy_wave', 'kd_xy_wave'}
        if not isinstance(gains, (dict, type(None))):
            raise ValueError('PID gains must be a JSON object')
        for key, value in (gains or {}).items():
            if key not in allowed or isinstance(value, bool) or not np.isfinite(float(value)) or float(value) < 0:
                raise ValueError(f'Invalid PID gain: {key}={value}')
            self.config['control'][key] = float(value)
        self.dob_mode = dob_mode
        self.controllers = {}

    def acceleration(self, drone, position, velocity, reference_p, reference_v, reference_a, phase):
        if drone not in self.controllers:
            self.controllers[drone] = CascadedPIDController(self.config, self.dob_mode)
        controller = self.controllers[drone]
        command = controller.compute(
            current_pose=position, current_vel=velocity,
            target_pose=reference_p, target_vel=reference_v, target_acc=reference_a,
            disable_z_pid=phase == 'WAVE', is_airborne=position[2] > 0.10)
        acceleration = command['thrust_pct'] * controller.max_thrust / controller.mass
        roll = command['des_roll'] if 'des_roll' in command else (command['rc_roll'] - 1500) / 500 * controller.max_tilt_rad
        pitch = command['des_pitch'] if 'des_pitch' in command else (command['rc_pitch'] - 1500) / 500 * controller.max_tilt_rad
        return np.array([acceleration * np.sin(pitch), -acceleration * np.sin(roll),
                         acceleration * np.cos(roll) * np.cos(pitch) - controller.gravity])
