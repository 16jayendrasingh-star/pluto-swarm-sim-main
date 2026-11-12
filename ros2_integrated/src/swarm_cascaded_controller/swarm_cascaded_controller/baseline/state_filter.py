import numpy as np

class SwarmStateFilter:
    """
    Complementary Alpha-Beta State Estimator for Noisy Overhead Vision.
    
    Filters out the 36-pixel marker corner noise (sigma = 3.0 px) and 
    provides continuous, noise-free position and velocity estimates.
    
    Physics Prediction:
      p_pred = p + v * dt + 0.5 * a * dt^2
      v_pred = v + a * dt
      
    Measurement Fusion:
      residual = z_meas - p_pred
      p = p_pred + alpha * residual
      v = v_pred + (beta / dt) * residual
    """

    def __init__(self, dt: float = 0.04, alpha_xy: float = 0.30, beta_xy: float = 0.04, alpha_z: float = 0.15, beta_z: float = 0.008):
        self.dt = dt
        self.alpha_xy = alpha_xy
        self.beta_xy = beta_xy
        self.alpha_z = alpha_z
        self.beta_z = beta_z

        self.pos = np.zeros(3, dtype=float)
        self.vel = np.zeros(3, dtype=float)
        self.initialized = False

    def reset(self, initial_pos: np.ndarray):
        self.pos = np.array(initial_pos, dtype=float)
        self.vel = np.zeros(3, dtype=float)
        self.initialized = True

    def predict(self, commanded_accel: np.ndarray = None, sim_time: float = None,
                imu_accel: np.ndarray = None):
        """Propagate state forward using physics model."""
        if not self.initialized:
            return
        
        accel_input = imu_accel if imu_accel is not None else commanded_accel
        acc = np.zeros(3, dtype=float) if accel_input is None else np.asarray(accel_input, dtype=float)
        acc = np.clip(acc, -8.0, 8.0)

        self.pos += self.vel * self.dt + 0.5 * acc * (self.dt ** 2)
        self.vel += acc * self.dt
        
        # Guardrails: velocity cannot exceed swarm max speed
        self.vel = np.clip(self.vel, -1.2, 1.2)

    def update(self, measured_pos: np.ndarray, is_valid: bool = True, sim_time: float = None,
               tof_z: float = None, baro_z: float = None, **kwargs):
        """Correct predicted state with vision measurement and optional ToF laser altitude or Barometer."""
        if measured_pos is None or not is_valid:
            available = [(tof_z, 0.008), (baro_z, 0.10)]
            available = [(float(z), s) for z, s in available if z is not None]
            if available and self.initialized:
                weights = np.array([1.0 / s**2 for _, s in available])
                alt_meas = float(np.average([z for z, _ in available], weights=weights))
                gain = 0.60 if tof_z is not None else 0.25
                res_z = np.clip(float(alt_meas) - self.pos[2], -0.18, 0.18)
                self.pos[2] += gain * res_z
                self.vel[2] += (0.05 / self.dt) * res_z
            return self.pos.copy(), self.vel.copy()

        m_pos = np.asarray(measured_pos, dtype=float).copy()
        z_values = [float(m_pos[2])]
        vision_sigma_z = float(kwargs.get("vision_sigma_z", 0.045))
        z_weights = [1.0 / vision_sigma_z**2]
        if tof_z is not None:
            z_values.append(float(tof_z)); z_weights.append(1.0 / 0.008**2)
        if baro_z is not None:
            z_values.append(float(baro_z)); z_weights.append(1.0 / 0.10**2)
        m_pos[2] = float(np.average(z_values, weights=z_weights))

        if not self.initialized:
            self.reset(m_pos)
            return self.pos.copy(), self.vel.copy()

        residual = m_pos - self.pos

        # Soft outlier clamp: limit maximum residual step per frame to 15cm
        res_xy = np.clip(residual[:2], -0.15, 0.15)
        res_z = np.clip(residual[2], -0.18, 0.18)

        # Alpha-Beta correction
        self.pos[0] += self.alpha_xy * res_xy[0]
        self.pos[1] += self.alpha_xy * res_xy[1]
        self.pos[2] += self.alpha_z * res_z

        self.vel[0] += (self.beta_xy / self.dt) * res_xy[0]
        self.vel[1] += (self.beta_xy / self.dt) * res_xy[1]
        self.vel[2] += (self.beta_z / self.dt) * res_z

        # Velocity damping / anti-divergence clamp
        self.vel = np.clip(self.vel, -1.2, 1.2)

        return self.pos.copy(), self.vel.copy()

    def get_state(self):
        return self.pos.copy(), self.vel.copy()


class AlphaBetaGammaFilter:
    """
    Complementary Alpha-Beta-Gamma State & Acceleration Estimator.
    Tracks Position, Velocity, and Disturbance Acceleration.
    
    Physics Prediction:
      p_pred = p + v * dt + 0.5 * a_est * dt^2
      v_pred = v + a_est * dt
      a_pred = a_cmd + 0.90 * (a_est - a_cmd)  # disturbance decay
      
    Measurement Fusion:
      residual = z_meas - p_pred
      p = p_pred + alpha * residual
      v = v_pred + (beta / dt) * residual
      a_est = a_pred + (gamma / (2 * dt^2)) * residual
    """

    def __init__(self, dt: float = 0.04,
                 alpha_xy: float = 0.35, beta_xy: float = 0.045, gamma_xy: float = 0.005,
                 alpha_z: float = 0.35, beta_z: float = 0.015, gamma_z: float = 0.002):
        self.dt = float(dt)
        self.alpha_xy = float(alpha_xy)
        self.beta_xy = float(beta_xy)
        self.gamma_xy = float(gamma_xy)
        self.alpha_z = float(alpha_z)
        self.beta_z = float(beta_z)
        self.gamma_z = float(gamma_z)

        self.pos = np.zeros(3, dtype=float)
        self.vel = np.zeros(3, dtype=float)
        self.acc = np.zeros(3, dtype=float)
        self.initialized = False

    def reset(self, initial_pos: np.ndarray):
        self.pos = np.array(initial_pos, dtype=float)
        self.vel = np.zeros(3, dtype=float)
        self.acc = np.zeros(3, dtype=float)
        self.initialized = True

    def predict(self, commanded_accel: np.ndarray = None, sim_time: float = None,
                imu_accel: np.ndarray = None):
        if not self.initialized:
            return
        accel_input = imu_accel if imu_accel is not None else commanded_accel
        a_cmd = np.zeros(3, dtype=float) if accel_input is None else np.asarray(accel_input, dtype=float)
        a_cmd = np.clip(a_cmd, -8.0, 8.0)

        # Disturbance estimation: blend command with observed lumped acceleration
        d_est = np.clip(self.acc - a_cmd, -3.0, 3.0)
        self.acc = a_cmd + 0.90 * d_est

        self.pos += self.vel * self.dt + 0.5 * self.acc * (self.dt ** 2)
        self.vel += self.acc * self.dt

        self.vel = np.clip(self.vel, -1.8, 1.8)

    def update(self, measured_pos: np.ndarray, is_valid: bool = True, sim_time: float = None,
               tof_z: float = None, baro_z: float = None, **kwargs):
        if measured_pos is None or not is_valid:
            return self.pos.copy(), self.vel.copy()

        m_pos = np.asarray(measured_pos, dtype=float).copy()
        if tof_z is not None:
            m_pos[2] = float(tof_z)

        if not self.initialized:
            self.reset(m_pos)
            return self.pos.copy(), self.vel.copy()

        residual = m_pos - self.pos
        res_xy = np.clip(residual[:2], -0.20, 0.20)
        res_z = np.clip(residual[2], -0.20, 0.20)

        # Alpha-Beta-Gamma corrections
        self.pos[0] += self.alpha_xy * res_xy[0]
        self.pos[1] += self.alpha_xy * res_xy[1]
        self.pos[2] += self.alpha_z * res_z

        self.vel[0] += (self.beta_xy / self.dt) * res_xy[0]
        self.vel[1] += (self.beta_xy / self.dt) * res_xy[1]
        self.vel[2] += (self.beta_z / self.dt) * res_z

        k_gamma_xy = self.gamma_xy / (2.0 * (self.dt ** 2))
        k_gamma_z = self.gamma_z / (2.0 * (self.dt ** 2))
        self.acc[0] += k_gamma_xy * res_xy[0]
        self.acc[1] += k_gamma_xy * res_xy[1]
        self.acc[2] += k_gamma_z * res_z

        self.acc = np.clip(self.acc, -8.0, 8.0)
        self.vel = np.clip(self.vel, -1.8, 1.8)

        return self.pos.copy(), self.vel.copy()

    def get_state(self):
        return self.pos.copy(), self.vel.copy()

    def get_acceleration(self):
        return self.acc.copy()



class KalmanFilterXY:
    """
    4-State Kinematic Kalman Filter with Latency Buffer-Rewind for Horizontal Tracking.
    State: [p_x, p_y, v_x, v_y]^T
    Optimal fusion of delayed overhead ArUco/RGB-D vision (80ms latency)
    with attitude-compensated IMU acceleration.
    """
    def __init__(self, dt: float = 0.04, latency_s: float = 0.08, sigma_p: float = 0.025, sigma_a: float = 1.5):
        self.dt = float(dt)
        self.latency_steps = max(1, int(round(latency_s / dt)))
        self.sigma_p = float(sigma_p)
        self.F = np.array([
            [1.0, 0.0, dt, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)
        self.B = np.array([
            [0.5 * (dt ** 2), 0.0],
            [0.0, 0.5 * (dt ** 2)],
            [dt, 0.0],
            [0.0, dt]
        ], dtype=float)
        self.H = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0]
        ], dtype=float)
        self.R = np.eye(2) * (sigma_p ** 2)
        q_pos = (dt ** 4) / 4.0 * (sigma_a ** 2)
        q_vel = (dt ** 2) * (sigma_a ** 2)
        q_pv = (dt ** 3) / 2.0 * (sigma_a ** 2)
        self.Q = np.array([
            [q_pos, 0.0, q_pv, 0.0],
            [0.0, q_pos, 0.0, q_pv],
            [q_pv, 0.0, q_vel, 0.0],
            [0.0, q_pv, 0.0, q_vel]
        ], dtype=float)
        self.x = np.zeros(4)
        self.P = np.eye(4) * 0.01
        self.history = []
        self.initialized = False

    def reset(self, p_init: np.ndarray, v_init: np.ndarray = None):
        vx = 0.0 if v_init is None else float(v_init[0])
        vy = 0.0 if v_init is None else float(v_init[1])
        self.x = np.array([float(p_init[0]), float(p_init[1]), vx, vy])
        self.P = np.eye(4) * 0.01
        self.history = []
        self.initialized = True

    def predict(self, u_xy: np.ndarray, sim_time: float = None):
        if not self.initialized:
            return
        u = np.clip(np.asarray(u_xy, dtype=float), -8.0, 8.0)
        self.history.append({'x': self.x.copy(), 'P': self.P.copy(), 'u': u.copy(),
                             'time': None if sim_time is None else float(sim_time)-self.dt})
        if len(self.history) > max(self.latency_steps + 4, 60):
            self.history.pop(0)
        self.x = self.F @ self.x + self.B @ u
        self.P = self.F @ self.P @ self.F.T + self.Q
        self.x[2:4] = np.clip(self.x[2:4], -1.8, 1.8)

    def update(self, z_xy: np.ndarray, measurement_time: float = None):
        if not self.initialized:
            self.reset(z_xy)
            return self.x[:2].copy(), self.x[2:].copy()
        z = np.asarray(z_xy, dtype=float)
        can_rewind = len(self.history) >= self.latency_steps
        rewind_idx = None
        if measurement_time is not None and self.history:
            timed = [(k, h['time']) for k, h in enumerate(self.history) if h.get('time') is not None]
            if timed:
                rewind_idx = min(timed, key=lambda item: abs(item[1] - float(measurement_time)))[0]
                can_rewind = True
        if not can_rewind:
            y = np.clip(z - self.H @ self.x, -0.30, 0.30)
            S = self.H @ self.P @ self.H.T + self.R
            K = self.P @ self.H.T @ np.linalg.inv(S)
            self.x = self.x + K @ y
            I_KH = np.eye(4) - K @ self.H
            self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
            self.P = 0.5 * (self.P + self.P.T)
        else:
            if rewind_idx is None:
                rewind_idx = max(0, len(self.history) - self.latency_steps)
            x_past = self.history[rewind_idx]['x'].copy()
            P_past = self.history[rewind_idx]['P'].copy()
            y = np.clip(z - self.H @ x_past, -0.30, 0.30)
            err = float(np.linalg.norm(y))
            R_eff = self.R.copy()
            if err > 0.06:
                # Robust M-estimator: deweight high-noise outliers
                R_eff *= min(4.0, 1.0 + (err - 0.06) / 0.05)
            S = self.H @ P_past @ self.H.T + R_eff
            K = P_past @ self.H.T @ np.linalg.inv(S)
            x_past = x_past + K @ y
            I_KH = np.eye(4) - K @ self.H
            P_past = I_KH @ P_past @ I_KH.T + K @ R_eff @ K.T
            P_past = 0.5 * (P_past + P_past.T)
            x_roll = x_past
            P_roll = P_past
            for k in range(rewind_idx, len(self.history)):
                self.history[k]['x'] = x_roll.copy()
                self.history[k]['P'] = P_roll.copy()
                x_roll = self.F @ x_roll + self.B @ self.history[k]['u']
                P_roll = self.F @ P_roll @ self.F.T + self.Q
                P_roll = 0.5 * (P_roll + P_roll.T)
                x_roll[2:4] = np.clip(x_roll[2:4], -1.8, 1.8)
            self.x = x_roll
            self.P = P_roll
        self.x[2:4] = np.clip(self.x[2:4], -1.8, 1.8)
        return self.x[:2].copy(), self.x[2:].copy()


class KalmanFilterZ:
    """
    2-State Kinematic Kalman Filter for Altitude Tracking with optional 80ms latency rewind.
    State: [p_z, v_z]^T
    """
    def __init__(self, dt: float = 0.04, latency_s: float = 0.08, sigma_p: float = 0.015, sigma_a: float = 0.8,
                 replay_altitude_updates: bool = False):
        self.dt = float(dt)
        self.replay_altitude_updates = replay_altitude_updates
        self.latency_steps = max(1, int(round(latency_s / dt)))
        self.sigma_p = float(sigma_p)
        self.F = np.array([[1.0, dt], [0.0, 1.0]], dtype=float)
        self.B = np.array([[0.5 * (dt ** 2)], [dt]], dtype=float)
        self.H = np.array([[1.0, 0.0]], dtype=float)
        self.R = np.array([[sigma_p ** 2]], dtype=float)
        q_pos = (dt ** 4) / 4.0 * (sigma_a ** 2)
        q_vel = (dt ** 2) * (sigma_a ** 2)
        q_pv = (dt ** 3) / 2.0 * (sigma_a ** 2)
        self.Q = np.array([[q_pos, q_pv], [q_pv, q_vel]], dtype=float)
        self.x = np.zeros(2)
        self.P = np.eye(2) * 0.01
        self.history = []
        self.initialized = False

    def reset(self, z_init: float, vz_init: float = 0.0):
        self.x = np.array([float(z_init), float(vz_init)])
        self.P = np.eye(2) * 0.01
        self.history = []
        self.initialized = True

    def predict(self, u_z: float, sim_time: float = None):
        if not self.initialized:
            return
        u = float(np.clip(u_z, -6.0, 6.0))
        self.history.append({'x': self.x.copy(), 'P': self.P.copy(), 'u': u,
                             'time': None if sim_time is None else float(sim_time)-self.dt,
                             'altitude_updates': []})
        if len(self.history) > max(self.latency_steps + 4, 60):
            self.history.pop(0)
        self.x = self.F @ self.x + self.B.flatten() * u
        self.P = self.F @ self.P @ self.F.T + self.Q
        self.x[1] = float(np.clip(self.x[1], -1.8, 1.8))

    def _correct_altitude(self, state, covariance, measurement, variance):
        innovation = float(np.clip(measurement - state[0], -0.25, 0.25))
        gain = covariance[:, 0] / float(covariance[0, 0] + variance)
        state = state + gain * innovation
        correction = np.eye(2) - np.outer(gain, self.H[0])
        covariance = correction @ covariance @ correction.T + np.outer(gain, gain) * variance
        return state, 0.5 * (covariance + covariance.T)

    def update(self, z_meas: float, R_val: float = None, v_meas: float = None,
               R_v: float = None, is_delayed: bool = False,
               measurement_time: float = None):
        if not self.initialized:
            self.reset(z_meas, vz_init=0.0 if v_meas is None else v_meas)
            return self.x[0], self.x[1]
        R_use = float(self.sigma_p ** 2 if R_val is None else R_val)
        rewind_idx = None
        if measurement_time is not None and self.history:
            timed = [(k, h['time']) for k, h in enumerate(self.history) if h.get('time') is not None]
            if timed:
                rewind_idx = min(timed, key=lambda item: abs(item[1] - float(measurement_time)))[0]
                is_delayed = True
        if is_delayed and self.history and (len(self.history) >= self.latency_steps or rewind_idx is not None):
            if rewind_idx is None:
                rewind_idx = max(0, len(self.history) - self.latency_steps)
            x_roll = self.history[rewind_idx]['x'].copy()
            P_roll = self.history[rewind_idx]['P'].copy()
            if self.replay_altitude_updates:
                # Each entry keeps the prior at its timestamp and every scalar
                # altitude observation applied there. An older camera frame
                # must not erase barometer corrections from newer timestamps.
                self.history[rewind_idx]['altitude_updates'].append((z_meas, R_use))
            else:
                x_roll, P_roll = self._correct_altitude(x_roll, P_roll, z_meas, R_use)
            for k in range(rewind_idx, len(self.history)):
                self.history[k]['x'] = x_roll.copy()
                self.history[k]['P'] = P_roll.copy()
                for measurement, variance in self.history[k]['altitude_updates']:
                    x_roll, P_roll = self._correct_altitude(x_roll, P_roll, measurement, variance)
                x_roll = self.F @ x_roll + self.B.flatten() * self.history[k]['u']
                P_roll = self.F @ P_roll @ self.F.T + self.Q
                P_roll = 0.5 * (P_roll + P_roll.T)
                x_roll[1] = float(np.clip(x_roll[1], -1.8, 1.8))
            self.x = x_roll
            self.P = P_roll
        elif v_meas is not None:
            # 2-Measurement Optimal Fusion: Altitude (Baro/Camera) + Vertical Velocity (IMU)
            R_vel = float(0.03**2 if R_v is None else R_v)
            H2 = np.eye(2)
            R2 = np.diag([R_use, R_vel])
            z_vec = np.array([float(z_meas), float(v_meas)])
            y = np.clip(z_vec - self.x, [-0.35, -1.0], [0.35, 1.0])
            S = H2 @ self.P @ H2.T + R2
            K = self.P @ np.linalg.inv(S)
            self.x = self.x + K @ y
            I_KH = np.eye(2) - K @ H2
            self.P = I_KH @ self.P @ I_KH.T + K @ R2 @ K.T
            self.P = 0.5 * (self.P + self.P.T)
        else:
            y = float(np.clip(z_meas - self.x[0], -0.25, 0.25))
            S = float(self.P[0, 0] + R_use)
            K = self.P[:, 0] / S
            self.x = self.x + K * y
            I_KH = np.eye(2) - np.outer(K, self.H[0])
            self.P = I_KH @ self.P @ I_KH.T + np.outer(K, K) * R_use
            self.P = 0.5 * (self.P + self.P.T)
        self.x[1] = float(np.clip(self.x[1], -1.8, 1.8))
        return self.x[0], self.x[1]


class KalmanStateFilter:
    """
    Decoupled 6-State Kinematic Estimator:
    - KalmanFilterXY (4 states): 80ms latency circular buffer rewind + adaptive scaling.
    - KalmanFilterZ (2 states): IMU prediction with sequential RGB-D/ToF/barometer updates.
    """
    def __init__(self, dt: float = 0.04, latency_s: float = 0.08,
                 sigma_p_xy: float = 0.025, sigma_p_z: float = 0.015,
                 sigma_a: float = 1.5, vision_sigma_z: float = 0.085, replay_altitude_updates: bool = False):
        self.dt = float(dt)
        self.kf_xy = KalmanFilterXY(dt=dt, latency_s=latency_s, sigma_p=sigma_p_xy, sigma_a=sigma_a)
        self.kf_z = KalmanFilterZ(dt=dt, latency_s=latency_s, sigma_p=sigma_p_z, sigma_a=0.8,
                                  replay_altitude_updates=replay_altitude_updates)
        self.vision_sigma_z = float(vision_sigma_z)
        self.last_baro_time = None
        self.initialized = False

    def reset(self, initial_pos: np.ndarray, initial_vel: np.ndarray = None):
        pos = np.asarray(initial_pos, dtype=float)
        v = np.zeros(3) if initial_vel is None else np.asarray(initial_vel, dtype=float)
        self.kf_xy.reset(pos[:2], v[:2])
        self.kf_z.reset(pos[2], v[2])
        self.last_baro_time = None
        self.initialized = True

    def predict(self, commanded_accel: np.ndarray = None, sim_time: float = None,
                imu_accel: np.ndarray = None):
        if not self.initialized:
            return
        accel_input = imu_accel if imu_accel is not None else commanded_accel
        u = np.zeros(3) if accel_input is None else np.asarray(accel_input, dtype=float)
        self.kf_xy.predict(u[:2], sim_time=sim_time)
        self.kf_z.predict(u[2], sim_time=sim_time)

    def update(self, measured_pos: np.ndarray, is_valid: bool = True, sim_time: float = None,
               tof_z: float = None, baro_z: float = None,
               vision_measurement_time: float = None,
               tof_measurement_time: float = None,
               baro_measurement_time: float = None,
               vision_sigma_z: float = None, **kwargs):
        if not self.initialized:
            init_p = np.zeros(3)
            if measured_pos is not None:
                init_p = np.asarray(measured_pos, dtype=float).copy()
            if tof_z is not None:
                init_p[2] = float(tof_z)
            elif baro_z is not None:
                init_p[2] = float(baro_z)
            self.reset(init_p)
            return self.get_state()

        # 1. Delayed Vision Update on Horizontal States (XY)
        if is_valid and measured_pos is not None:
            self.kf_xy.update(measured_pos[:2], measurement_time=vision_measurement_time)

        # 2. Every available altitude sensor updates the same vertical state.
        # Vision/RGB-D is timestamped and rewound; ToF and barometer remain
        # independent secondary corrections rather than replacing vision.
        if is_valid and measured_pos is not None:
            sigma_vision = self.vision_sigma_z if vision_sigma_z is None else float(vision_sigma_z)
            self.kf_z.update(float(measured_pos[2]), R_val=sigma_vision**2,
                             is_delayed=True, measurement_time=vision_measurement_time)
        if tof_z is not None:
            self.kf_z.update(float(tof_z), R_val=0.008**2,
                             is_delayed=tof_measurement_time is not None,
                             measurement_time=tof_measurement_time)
        repeated_baro = (self.kf_z.replay_altitude_updates and self.last_baro_time is not None
                         and baro_measurement_time is not None
                         and baro_measurement_time <= self.last_baro_time)
        if baro_z is not None and not repeated_baro:
            self.kf_z.update(float(baro_z), R_val=0.10**2,
                             is_delayed=baro_measurement_time is not None,
                             measurement_time=baro_measurement_time)
            self.last_baro_time = baro_measurement_time

        return self.get_state()

    def get_state(self):
        pos = np.array([self.kf_xy.x[0], self.kf_xy.x[1], self.kf_z.x[0]])
        vel = np.array([self.kf_xy.x[2], self.kf_xy.x[3], self.kf_z.x[1]])
        return pos, vel


class HybridWarmupFilter:
    """
    Two-Stage Hybrid State Filter:
    - Phase 1 (t < warmup_s): Fast Alpha-Beta complementary filter for instant, robust ground lock-on.
    - Phase 2 (t >= warmup_s): Seamless handover to Decoupled Kalman Filter.
    """
    def __init__(self, dt: float = 0.04, warmup_s: float = 0.12, latency_s: float = 0.08,
                 sigma_p_xy: float = 0.025, sigma_p_z: float = 0.065, sigma_a: float = 1.5,
                 use_tof: bool = False, use_baro: bool = False,
                 vision_sigma_z: float = 0.085, replay_altitude_updates: bool = False):
        self.dt = float(dt)
        self.warmup_s = float(warmup_s)
        self.use_tof = bool(use_tof)
        self.use_baro = bool(use_baro)
        if use_tof:
            eff_sigma_z = 0.008
        elif use_baro:
            eff_sigma_z = 1.0 / np.sqrt(1.0 / (sigma_p_z**2) + 1.0 / (0.10**2))
        else:
            eff_sigma_z = sigma_p_z
        self.alpha_beta = SwarmStateFilter(dt=dt, alpha_z=0.60 if use_tof else (0.45 if use_baro else 0.35),
                                           beta_z=0.03 if use_tof else 0.015)
        self.kalman = KalmanStateFilter(dt=dt, latency_s=latency_s,
                                        sigma_p_xy=sigma_p_xy, sigma_p_z=eff_sigma_z,
                                        sigma_a=sigma_a, vision_sigma_z=vision_sigma_z,
                                        replay_altitude_updates=replay_altitude_updates)
        self.switched = False
        self.current_time = 0.0

    def reset(self, initial_pos: np.ndarray):
        self.alpha_beta.reset(initial_pos)
        self.kalman.reset(initial_pos)
        self.switched = False
        self.current_time = 0.0

    def predict(self, commanded_accel: np.ndarray = None, sim_time: float = None,
                imu_accel: np.ndarray = None):
        if sim_time is not None:
            self.current_time = float(sim_time)
            
        if self.current_time < self.warmup_s:
            self.alpha_beta.predict(commanded_accel, imu_accel=imu_accel)
        else:
            if not self.switched:
                pos_ab, vel_ab = self.alpha_beta.get_state()
                self.kalman.reset(pos_ab, vel_ab)
                self.switched = True
            self.kalman.predict(commanded_accel, sim_time=sim_time, imu_accel=imu_accel)

    def update(self, measured_pos: np.ndarray, is_valid: bool = True, sim_time: float = None,
               tof_z: float = None, baro_z: float = None, **kwargs):
        if sim_time is not None:
            self.current_time = float(sim_time)

        if self.current_time < self.warmup_s:
            return self.alpha_beta.update(measured_pos, is_valid, sim_time=sim_time,
                                          tof_z=tof_z, baro_z=baro_z, **kwargs)
        else:
            if not self.switched:
                pos_ab, vel_ab = self.alpha_beta.get_state()
                self.kalman.reset(pos_ab, vel_ab)
                self.switched = True
            return self.kalman.update(measured_pos, is_valid, sim_time=sim_time,
                                      tof_z=tof_z, baro_z=baro_z, **kwargs)

    def get_state(self):
        if self.current_time < self.warmup_s:
            return self.alpha_beta.get_state()
        return self.kalman.get_state()


