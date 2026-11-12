import numpy as np
from .disturbance_observer import NonlinearDisturbanceObserver, InnerThrustObserver

class CascadedPIDController:
    """
    Cascaded Position -> Velocity -> Attitude/Thrust Controller for Swarm Quadrotors
    with integrated Disturbance Observer (DOB) suite:
      - Outer NDOB for lumped aerodynamic acceleration compensation (allowing Ki -> 0)
      - Inner Thrust Observer for dynamic battery decay and ground effect compensation.
    """

    def __init__(self, config: dict, dob_mode: str = "none"):
        self.config = config
        self.dob_mode = dob_mode.lower()
        ctrl_cfg = config.get("control", {})
        
        # Position gains (Horizontal XY)
        self.kp_xy = float(ctrl_cfg.get("kp_xy", 3.2))
        self.kd_xy = float(ctrl_cfg.get("kd_xy", 2.4))
        self.ki_xy = float(ctrl_cfg.get("ki_xy", 0.05))
        self.kp_xy_wave = float(ctrl_cfg.get("kp_xy_wave", self.kp_xy))
        self.kd_xy_wave = float(ctrl_cfg.get("kd_xy_wave", self.kd_xy))
        
        # Altitude gains (Vertical Z)
        self.kp_z = float(ctrl_cfg.get("kp_z", 7.5))
        self.kd_z = float(ctrl_cfg.get("kd_z", 6.8))
        self.ki_z = float(ctrl_cfg.get("ki_z", 1.2))
        self.kp_z_wave = float(ctrl_cfg.get("kp_z_wave", 7.5))
        self.kd_z_wave = float(ctrl_cfg.get("kd_z_wave", 5.0))
        
        # Anti-windup clamping limits for integrator
        self.integral_limit_xy = float(ctrl_cfg.get("integral_limit_xy", 0.4))
        self.integral_limit_z = float(ctrl_cfg.get("integral_limit_z", 0.25))
        
        # Max tilt angle (rad)
        max_tilt_deg = float(ctrl_cfg.get("max_tilt_deg", config.get("pluto_interface", {}).get("max_tilt_deg", 15.0)))
        self.max_tilt_rad = np.radians(max_tilt_deg)
        
        # Physical specs
        drone_cfg = config.get("drone_physical", {})
        self.mass = float(drone_cfg.get("mass_kg", 0.027))
        self.gravity = 9.81
        self.weight = self.mass * self.gravity
        self.twr_fresh = float(drone_cfg.get("twr_fresh", 2.25))
        self.max_thrust = self.weight * self.twr_fresh
        
        # Loop period
        self.dt = 1.0 / float(config.get("system", {}).get("control_freq_hz", 25.0))
        
        # Integrator state
        self.integral_error = np.zeros(3, dtype=float)
        self.frozen_gravity_trim = 0.0

        # Disturbance Observers
        _bw = float(ctrl_cfg.get("dob_bandwidth", 1.5))
        self.outer_dob = NonlinearDisturbanceObserver(dt=self.dt, gain=np.array([_bw, _bw]))
        hover_throttle = 1.0 / self.twr_fresh if self.twr_fresh > 0 else 0.444
        self.inner_dob = InnerThrustObserver(dt=self.dt, hover_throttle=hover_throttle)
        self.last_accel_cmd = np.zeros(3, dtype=float)
        self.last_exec_accel = np.zeros(3, dtype=float)
        self.last_d_hat = np.zeros(3, dtype=float)

    def reset(self):
        """Reset the internal PID integrators and disturbance observers."""
        self.integral_error = np.zeros(3, dtype=float)
        self.frozen_gravity_trim = 0.0
        self.outer_dob.reset()
        self.inner_dob.reset()
        self.last_accel_cmd = np.zeros(3, dtype=float)
        self.last_exec_accel = np.zeros(3, dtype=float)
        self.last_d_hat = np.zeros(3, dtype=float)

    def compute(
        self,
        current_pose: np.ndarray,
        current_vel: np.ndarray,
        target_pose: np.ndarray,
        target_vel: np.ndarray = None,
        target_acc: np.ndarray = None,
        disable_z_pid: bool = False,
        bat_factor: float = 1.0,
        is_airborne: bool = True,
        raw_vision_vel_xy: np.ndarray = None
    ) -> dict:
        """
        Calculates physical control commands with optional isolated disturbance observers:
          - ndob-xy: Outer NDOB on horizontal plane fed with independent vision velocity
          - inner-thrust: Inner thrust observer for battery sag without double-compensation
        """
        curr_p = np.asarray(current_pose, dtype=float)
        curr_v = np.asarray(current_vel, dtype=float)
        targ_p = np.asarray(target_pose, dtype=float)
        
        targ_v = np.zeros(3, dtype=float) if target_vel is None else np.asarray(target_vel, dtype=float)
        targ_a = np.zeros(3, dtype=float) if target_acc is None else np.asarray(target_acc, dtype=float)

        # Ground Disarm & Touchdown
        if targ_p[2] <= 0.05 and curr_p[2] <= 0.25:
            return {
                "thrust_pct": 0.0,
                "des_roll": 0.0,
                "des_pitch": 0.0,
                "des_yaw_rate": 0.0,
                "rc_roll": 1500,
                "rc_pitch": 1500,
                "rc_yaw": 1500,
                "rc_throttle": 1000,
                "disarm": True
            }

        # 1. Position and Velocity Errors
        pos_err = targ_p - curr_p
        vel_err = targ_v - curr_v

        # Phase-based observer activation (strictly when airborne to prevent ground reaction forces)
        use_ndob = (self.dob_mode in ["ndob-xy", "hybrid", "full"]) and is_airborne
        use_thrust_dob = (self.dob_mode in ["inner-thrust", "full"]) and is_airborne

        # 2. Integrator with Conditional Anti-Windup
        if curr_p[2] > 0.05:
            if not use_ndob:
                if np.linalg.norm(pos_err[:2]) < 0.35:
                    self.integral_error[:2] += pos_err[:2] * self.dt
                    self.integral_error[0] = np.clip(self.integral_error[0], -self.integral_limit_xy, self.integral_limit_xy)
                    self.integral_error[1] = np.clip(self.integral_error[1], -self.integral_limit_xy, self.integral_limit_xy)
            else:
                self.integral_error[:2] = 0.0

            if abs(pos_err[2]) < 0.25 and not disable_z_pid:
                self.integral_error[2] += pos_err[2] * self.dt
                self.integral_error[2] = np.clip(self.integral_error[2], -self.integral_limit_z, self.integral_limit_z)
            elif disable_z_pid:
                self.integral_error[2] = 0.0
        else:
            self.integral_error = np.zeros(3, dtype=float)
            self.outer_dob.reset()
            self.inner_dob.reset()

        # 3. Accelerations (NDOB on XY, pure feedforward + damping on Z during wave)
        kp_xy = self.kp_xy_wave if disable_z_pid else self.kp_xy
        kd_xy = self.kd_xy_wave if disable_z_pid else self.kd_xy
        ax_kin = targ_a[0] + kp_xy * pos_err[0] + kd_xy * vel_err[0]
        ay_kin = targ_a[1] + kp_xy * pos_err[1] + kd_xy * vel_err[1]

        if use_ndob:
            # Feed independent vision velocity (free of controller command integration)
            v_input = curr_v[:2] if raw_vision_vel_xy is None else np.asarray(raw_vision_vel_xy, dtype=float)
            d_hat_xy = self.outer_dob.update(v_input, self.last_accel_cmd[:2])
            self.last_d_hat[:2] = d_hat_xy
            
            # Anti-disturbance feedforward cancels horizontal wind and drag:
            ax = ax_kin - d_hat_xy[0]
            ay = ay_kin - d_hat_xy[1]
        else:
            self.last_d_hat[:2] = 0.0
            ax = ax_kin + self.ki_xy * self.integral_error[0]
            ay = ay_kin + self.ki_xy * self.integral_error[1]

        if disable_z_pid:
            # Wave mode: Zero integral phase lag; analytical feedforward + tight PD damping
            # Frozen learned gravity trim completely cancels steady-state droop from mass/battery sag
            az_kin = targ_a[2] + self.kp_z_wave * pos_err[2] + self.kd_z_wave * vel_err[2]
            az = az_kin + self.frozen_gravity_trim
        else:
            az_kin = targ_a[2] + self.kp_z * pos_err[2] + self.kd_z * vel_err[2]
            az = az_kin + self.ki_z * self.integral_error[2]
            self.frozen_gravity_trim = float(self.ki_z * self.integral_error[2])

        # Guardrails: Symmetrical acceleration limits
        az_kin = float(np.clip(az_kin, -5.0, 5.0))
        az = float(np.clip(az, -5.0, 5.0))
        self.last_accel_cmd = np.array([ax_kin, ay_kin, az_kin])

        # 4. Total Vertical Force & Tilt Resolution
        total_acc_z = self.gravity + az
        total_acc_z = np.clip(total_acc_z, 2.0, 15.0)

        # Ground Safety Lockout
        if curr_p[2] < 0.06:
            des_pitch = 0.0
            des_roll = 0.0
        else:
            des_pitch = float(np.clip(np.arctan2(ax, total_acc_z), -self.max_tilt_rad, self.max_tilt_rad))
            des_roll = float(np.clip(np.arctan2(-ay, total_acc_z), -self.max_tilt_rad, self.max_tilt_rad))

        cos_tilt = max(np.cos(des_pitch) * np.cos(des_roll), 0.5)
        required_thrust_N = (self.mass * total_acc_z) / cos_tilt

        # Record actual executed acceleration before disturbance addition
        exec_ax = total_acc_z * np.tan(des_pitch)
        exec_ay = -total_acc_z * np.tan(des_roll)
        self.last_exec_accel = np.array([exec_ax, exec_ay, az])

        # 5. Thrust Allocation & Online Battery Sag Handling (Strictly no ground-truth bat_factor)
        effective_max_thrust = self.max_thrust
        thrust_pct = float(np.clip(required_thrust_N / effective_max_thrust, 0.0, 0.90))
        if use_thrust_dob:
            thrust_pct = self.inner_dob.update(z_err=pos_err[2], thrust_pct=thrust_pct, is_airborne=is_airborne, is_wave=disable_z_pid)

        rc_roll = int(np.clip(round(1500.0 + (des_roll / self.max_tilt_rad) * 500.0), 1000, 2000))
        rc_pitch = int(np.clip(round(1500.0 + (des_pitch / self.max_tilt_rad) * 500.0), 1000, 2000))
        rc_yaw = 1500
        rc_throttle = int(np.clip(round(1000.0 + thrust_pct * 1000.0), 1000, 2000))

        return {
            "thrust_pct": thrust_pct,
            "des_roll": des_roll,
            "des_pitch": des_pitch,
            "des_yaw_rate": 0.0,
            "rc_roll": rc_roll,
            "rc_pitch": rc_pitch,
            "rc_yaw": rc_yaw,
            "rc_throttle": rc_throttle,
            "disarm": False,
            "d_hat": self.last_d_hat.copy(),
            "thrust_scale": self.inner_dob.thrust_scale
        }
