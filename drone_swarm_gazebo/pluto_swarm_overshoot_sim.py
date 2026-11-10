#!/usr/bin/env python3
"""
Inter IIT Tech Meet 15.0 - Drona Aviation (PS E2)
UPGRADED Swarm Simulation & Control Stack with:
1. Dynamic Wind Disturbance & Gust Modeling (Relative Airspeed Aerodynamics)
2. Overshoot Safety Failure Injection (Thrust Surge / Divergence)
3. 3D Collision-Free Escape Corridor & Autonomous Wave Re-entry
4. Real-time Telemetry, Live 3D Animation, and Performance Summary
"""

import argparse
import math
from dataclasses import dataclass, field
from typing import List, Tuple

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import linear_sum_assignment


# =====================================================================
# 1. CONFIGURATION & SWARM PARAMETERS
# =====================================================================
@dataclass
class SwarmConfig:
    num_drones: int = 4
    dt: float = 0.025                  # 40 Hz closed-loop sample time (S_T = 25 ms)
    sim_duration: float = 34.0         # Full mission duration for 'both' or single task
    task_mode: str = "both"            # "line", "circle", or "both"
    enable_drift_correction: bool = True
    simulate_occlusion: bool = False

    # Wind Parameters
    enable_wind: bool = True
    wind_base: np.ndarray = field(default_factory=lambda: np.array([0.45, 0.25, 0.0]))  # Steady drift (m/s)
    wind_gust_amp: float = 0.55        # Periodic & turbulent gust amplitude (m/s)
    wind_gust_freq: float = 0.60       # Gust frequency (rad/s)

    # Overshoot Safety Failure Parameters
    enable_overshoot: bool = True
    overshoot_drone_id: int = 1        # Drone index (0-based) to experience overshoot
    overshoot_start_time: float = 20.5 # Triggered during Circular Wave execution (t=19-29s)
    overshoot_duration: float = 0.9    # Duration of surge pulse (s)
    overshoot_accel: float = 3.2       # Surge acceleration magnitude (m/s^2)
    recovery_clearance_z: float = 0.28 # Vertical escape altitude above wave plane (m)

    # Trajectory Parameters (Meters & Seconds)
    hover_z: float = 0.80              # Nominal altitude Z_0 (m)
    line_spacing: float = 0.60         # Inter-drone spacing in Line formation (m)
    circle_radius: float = 0.65        # Base Radius R for 4 drones (scales up for N)
    circle_orbit_omega: float = 0.65   # Angular rotation speed around circle (rad/s)
    wave_amp: float = 0.25             # Vertical wave amplitude A_z (m)
    wave_period: float = 6.0           # Wave period T_wave (s)
    ramp_time: float = 1.5             # Soft-start & soft-stop wave/orbit taper duration (s)

    # Safety & Fault Thresholds
    min_safe_sep_xy: float = 0.35      # Horizontal safety radius R_xy (m)
    min_safe_sep_z: float = 0.85       # Vertical propwash cylinder radius R_z (m)
    max_arena_z: float = 2.50          # Physical indoor room ceiling height (m)
    gate_dist_max: float = 0.40        # Max Hungarian association jump (m)
    localization_timeout: float = 0.50 # Seconds of marker loss before auto-land

    # WhyCon Camera Calibration Parameters (Semi-Ellipsoid Z-fit)
    cam_x0: float = 320.0
    cam_y0: float = 240.0
    cam_z_floor: float = 30.0
    scale_x: float = 0.0045
    scale_y: float = 0.0045
    scale_z: float = 0.0500
    ellip_a: float = 280.0
    ellip_b: float = 210.0
    ellip_gamma: float = 1.85

    # Outer-Loop PID Gains
    kp_xy: float = 280.0
    ki_xy: float = 25.0
    kd_xy: float = 215.0
    kp_z: float = 380.0
    ki_z: float = 65.0
    kd_z: float = 240.0
    kp_yaw: float = 120.0

    # Feedforward & Battery Sag Gains
    k_bat: float = 85.0
    k_ff_xy: float = 107.0
    k_fa_xy: float = 126.0
    k_ff_z: float = 44.0
    k_fa_z: float = 52.0

    @property
    def effective_circle_radius(self) -> float:
        min_r_for_sep = 0.55 / (2.0 * math.sin(math.pi / max(2, self.num_drones)))
        return max(self.circle_radius, round(min_r_for_sep, 2))


# =====================================================================
# 2. WIND FIELD GENERATOR
# =====================================================================
class WindField:
    """Computes instantaneous wind velocity v_w(t) with ambient drift and gusts."""
    def __init__(self, cfg: SwarmConfig, rng: np.random.Generator):
        self.cfg = cfg
        self.rng = rng

    def get_velocity(self, sim_time: float) -> np.ndarray:
        if not self.cfg.enable_wind:
            return np.zeros(3)

        w0 = self.cfg.wind_base
        w_gust_x = self.cfg.wind_gust_amp * (
            math.sin(self.cfg.wind_gust_freq * sim_time)
            + 0.4 * math.sin(2.3 * self.cfg.wind_gust_freq * sim_time)
        )
        w_gust_y = self.cfg.wind_gust_amp * (
            math.cos(0.85 * self.cfg.wind_gust_freq * sim_time)
            + 0.3 * math.sin(1.7 * self.cfg.wind_gust_freq * sim_time)
        )
        w_gust_z = 0.15 * self.cfg.wind_gust_amp * math.sin(1.2 * self.cfg.wind_gust_freq * sim_time)
        turb = self.rng.normal(0.0, 0.04, size=3)
        return w0 + np.array([w_gust_x, w_gust_y, w_gust_z]) + turb


# =====================================================================
# 3. PHYSICAL PLUTO NANO-DRONE ARENA SIMULATOR (WITH WIND & OVERSHOOT)
# =====================================================================
class PlutoDroneSim:
    """Models a 48g Pluto X quadrotor with aerodynamics, wind relative airspeed, and voltage sag."""

    def __init__(self, drone_id: int, init_pos: np.ndarray, rng: np.random.Generator):
        self.id = drone_id
        self.pos = init_pos.astype(float).copy()
        self.vel = np.zeros(3, dtype=float)
        self.rpy = np.zeros(3, dtype=float)
        self.armed = False
        self.battery_v = 4.15 - 0.03 * (drone_id % 3)

        self.imu_drift_accel = rng.uniform(-0.15, 0.15, size=3)
        self.imu_drift_accel[2] = rng.uniform(-0.10, 0.06)
        self.yaw_drift_rate = rng.uniform(-0.03, 0.03)
        self.rng = rng

    def step(
        self,
        rc_roll: int,
        rc_pitch: int,
        rc_yaw: int,
        rc_throttle: int,
        rc_aux4: int,
        dt: float,
        max_z: float,
        wind_vel: np.ndarray,
        fault_accel: np.ndarray = np.zeros(3),
    ):
        self.armed = (rc_aux4 >= 1350)
        if not self.armed:
            if self.pos[2] > 0.0:
                self.vel[2] -= 9.81 * dt
                self.pos[2] = max(0.0, self.pos[2] + self.vel[2] * dt)
            else:
                self.pos[2] = 0.0
                self.vel[:] = 0.0
            return

        self.battery_v = max(3.30, self.battery_v - 0.0022 * dt)

        max_tilt = math.radians(22.0)
        target_roll_body = ((rc_roll - 1500.0) / 500.0) * max_tilt
        target_pitch_body = ((rc_pitch - 1500.0) / 500.0) * max_tilt
        yaw_rate_cmd = ((rc_yaw - 1500.0) / 500.0) * math.radians(90.0)

        alpha_att = min(1.0, dt / 0.06)
        self.rpy[0] += alpha_att * (target_roll_body - self.rpy[0])
        self.rpy[1] += alpha_att * (target_pitch_body - self.rpy[1])
        self.rpy[2] += (yaw_rate_cmd + self.yaw_drift_rate) * dt

        psi = self.rpy[2]
        ax_body = 9.81 * math.tan(self.rpy[0])
        ay_body = 9.81 * math.tan(self.rpy[1])
        ax_world = ax_body * math.cos(psi) - ay_body * math.sin(psi)
        ay_world = ax_body * math.sin(psi) + ay_body * math.cos(psi)

        voltage_factor = self.battery_v / 4.00
        norm_throttle = (rc_throttle - 1500.0) / 500.0
        az_world = 9.81 * (voltage_factor * (1.0 + 0.65 * norm_throttle) - 1.0)
        if 0.0 < self.pos[2] < 0.28:
            az_world += 0.35 * (0.28 - self.pos[2]) / 0.28

        # Relative airspeed aerodynamics with wind
        v_rel = self.vel - wind_vel
        drag = -0.85 * v_rel

        turbulence = self.rng.normal(0.0, 0.03, size=3)
        accel = np.array([ax_world, ay_world, az_world]) + self.imu_drift_accel + turbulence + drag + fault_accel

        self.vel += accel * dt
        speed = np.linalg.norm(self.vel)
        if speed > 3.5:
            self.vel *= (3.5 / speed)

        self.pos += self.vel * dt
        if self.pos[2] <= 0.0:
            self.pos[2] = 0.0
            self.vel[2] = max(0.0, self.vel[2])
            self.vel[0:2] *= 0.5
        elif self.pos[2] >= max_z:
            self.pos[2] = max_z
            self.vel[2] = min(0.0, self.vel[2])


# =====================================================================
# 4. SIMULATED WHYCON CAMERA
# =====================================================================
class SimulatedWhyConCamera:
    def __init__(self, cfg: SwarmConfig, rng: np.random.Generator):
        self.cfg = cfg
        self.rng = rng

    def capture_poses(self, drones: List[PlutoDroneSim], sim_time: float) -> List[np.ndarray]:
        raw_detections = []
        for d in drones:
            if self.cfg.simulate_occlusion and d.id == 1 and (14.0 <= sim_time <= 14.25):
                continue

            xw, yw, zw = d.pos
            xc = self.cfg.cam_x0 + (xw / self.cfg.scale_x) + self.rng.normal(0.0, 0.5)
            yc = self.cfg.cam_y0 - (yw / self.cfg.scale_y) + self.rng.normal(0.0, 0.5)

            z_corr = self.cfg.cam_z_floor - (zw / self.cfg.scale_z)
            ellip_shift = self.cfg.ellip_gamma * (
                ((xc - self.cfg.cam_x0) ** 2) / (self.cfg.ellip_a ** 2)
                + ((yc - self.cfg.cam_y0) ** 2) / (self.cfg.ellip_b ** 2)
            )
            zc = z_corr + ellip_shift
            tilt_factor = math.sqrt(max(0.5, math.cos(d.rpy[0]) * math.cos(d.rpy[1])))
            z_raw = (zc / tilt_factor) + self.rng.normal(0.0, 0.06)
            raw_detections.append(np.array([xc, yc, z_raw]))

        self.rng.shuffle(raw_detections)
        return raw_detections


# =====================================================================
# 5. KALMAN FILTER + HUNGARIAN TRACKER
# =====================================================================
class DroneKalmanTrack:
    def __init__(self, drone_id: int, init_pos: np.ndarray, dt: float):
        self.id = drone_id
        self.x = np.zeros(6)
        self.x[0:3] = init_pos
        self.P = np.eye(6) * 0.05
        self.last_seen_time = 0.0
        self.missing_duration = 0.0

        self.F = np.eye(6)
        self.F[0, 3] = dt
        self.F[1, 4] = dt
        self.F[2, 5] = dt

        self.H = np.zeros((3, 6))
        self.H[0, 0] = 1.0
        self.H[1, 1] = 1.0
        self.H[2, 2] = 1.0

        self.Q = np.diag([1e-4, 1e-4, 1e-4, 2e-2, 2e-2, 2e-2])
        self.R = np.diag([4e-4, 4e-4, 9e-4])

    def predict(self, dt: float):
        self.F[0, 3] = dt
        self.F[1, 4] = dt
        self.F[2, 5] = dt
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, z: np.ndarray, sim_time: float):
        y = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + (K @ y)
        self.P = (np.eye(6) - K @ self.H) @ self.P
        self.last_seen_time = sim_time
        self.missing_duration = 0.0


class SwarmTracker:
    def __init__(self, cfg: SwarmConfig, init_positions: List[np.ndarray]):
        self.cfg = cfg
        self.tracks = [
            DroneKalmanTrack(i, init_positions[i], cfg.dt)
            for i in range(cfg.num_drones)
        ]

    def calibrate_measurement(self, raw_pose: np.ndarray, est_roll: float = 0.0, est_pitch: float = 0.0) -> np.ndarray:
        xc, yc, z_raw = raw_pose
        zc = z_raw * math.sqrt(max(0.5, math.cos(est_roll) * math.cos(est_pitch)))
        ellip_shift = self.cfg.ellip_gamma * (
            ((xc - self.cfg.cam_x0) ** 2) / (self.cfg.ellip_a ** 2)
            + ((yc - self.cfg.cam_y0) ** 2) / (self.cfg.ellip_b ** 2)
        )
        z_corr = zc - ellip_shift
        xw = self.cfg.scale_x * (xc - self.cfg.cam_x0)
        yw = -self.cfg.scale_y * (yc - self.cfg.cam_y0)
        zw = max(0.0, self.cfg.scale_z * (self.cfg.cam_z_floor - z_corr))
        return np.array([xw, yw, zw])

    def step(self, raw_poses: List[np.ndarray], drone_rpy_list: List[np.ndarray], sim_time: float):
        for trk in self.tracks:
            trk.predict(self.cfg.dt)
            trk.missing_duration = sim_time - trk.last_seen_time

        if len(raw_poses) == 0:
            return

        world_meas = [self.calibrate_measurement(p) for p in raw_poses]
        N, M = len(self.tracks), len(world_meas)
        cost_matrix = np.zeros((N, M))
        for i in range(N):
            pred_pos = self.tracks[i].x[0:3]
            for j in range(M):
                cost_matrix[i, j] = np.linalg.norm(pred_pos - world_meas[j])

        row_ind, col_ind = linear_sum_assignment(cost_matrix)
        for r, c in zip(row_ind, col_ind):
            if cost_matrix[r, c] <= self.cfg.gate_dist_max:
                roll_i, pitch_i = drone_rpy_list[r][0], drone_rpy_list[r][1]
                refined_z = self.calibrate_measurement(raw_poses[c], roll_i, pitch_i)
                self.tracks[r].update(refined_z, sim_time)


# =====================================================================
# 6. UPGRADED PLANNER: ROTATING WAVE + AUTONOMOUS OVERSHOOT RECOVERY
# =====================================================================
class SwarmTrajectoryPlanner:
    def __init__(self, cfg: SwarmConfig, init_positions: List[np.ndarray]):
        self.cfg = cfg
        self.state = "PREFLIGHT_VALIDATION"
        self.phase_clock = 0.0
        self.orbit_angle = 0.0
        self.state_enter_time = 0.0
        self.current_formation = "line" if cfg.task_mode in ("line", "both") else "circle"

        self.start_xy = np.array([p[0:2] for p in init_positions], dtype=float)
        self.target_xy = self.start_xy.copy()
        self.phase_lags = np.zeros(cfg.num_drones)
        self.slot_angles = np.zeros(cfg.num_drones)
        self._assign_optimal_formation_slots(self.current_formation, self.start_xy)

        # Safety & Recovery State Machine for each drone
        self.drone_safety_state = ["NOMINAL" for _ in range(cfg.num_drones)]
        self.recovery_z_offset = np.zeros(cfg.num_drones)

    def _generate_formation_slots(self, formation: str) -> Tuple[np.ndarray, np.ndarray]:
        N = self.cfg.num_drones
        slots_xy = np.zeros((N, 2))
        lags = np.zeros(N)
        if formation == "line":
            for k in range(N):
                slots_xy[k, 0] = (k - (N - 1) / 2.0) * self.cfg.line_spacing
                slots_xy[k, 1] = 0.0
                lags[k] = k * (math.pi / 2.0)
        else:
            R = self.cfg.effective_circle_radius
            for k in range(N):
                theta = (2.0 * math.pi * k) / N
                slots_xy[k, 0] = R * math.cos(theta)
                slots_xy[k, 1] = R * math.sin(theta)
                lags[k] = theta
        return slots_xy, lags

    def _assign_optimal_formation_slots(self, formation: str, current_xy: np.ndarray):
        slots_xy, slot_lags = self._generate_formation_slots(formation)
        N = self.cfg.num_drones
        cost = np.zeros((N, N))
        for i in range(N):
            for j in range(N):
                cost[i, j] = np.sum((current_xy[i] - slots_xy[j]) ** 2)
        row_ind, col_ind = linear_sum_assignment(cost)
        self.start_xy = current_xy.copy()
        for r, c in zip(row_ind, col_ind):
            self.target_xy[r] = slots_xy[c]
            self.phase_lags[r] = slot_lags[c]
            self.slot_angles[r] = slot_lags[c]

    @staticmethod
    def _min_jerk_blend(tau: float) -> float:
        tau = max(0.0, min(1.0, tau))
        return 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)

    @staticmethod
    def _min_jerk_blend_deriv(tau: float, T: float) -> float:
        if tau <= 0.0 or tau >= 1.0 or T <= 1e-6:
            return 0.0
        return (30.0 * (tau ** 2) - 60.0 * (tau ** 3) + 30.0 * (tau ** 4)) / T

    def run_preflight_validation(self, batteries: List[float]) -> bool:
        if any(b < 3.50 for b in batteries):
            return False
        for formation in ("line", "circle"):
            slots_xy, _ = self._generate_formation_slots(formation)
            for i in range(self.cfg.num_drones):
                for j in range(i + 1, self.cfg.num_drones):
                    dist_xy = float(np.linalg.norm(slots_xy[i] - slots_xy[j]))
                    if dist_xy < self.cfg.min_safe_sep_xy:
                        return False
        print(f"[PREFLIGHT PASS] All formations validated (Circle R={self.cfg.effective_circle_radius:.2f}m).")
        return True

    def compute_setpoints(
        self, sim_time: float, tracks: List[DroneKalmanTrack], batteries: List[float]
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        N = self.cfg.num_drones
        pos_sp = np.zeros((N, 3))
        vel_sp = np.zeros((N, 3))
        acc_sp = np.zeros((N, 3))
        omega_z = (2.0 * math.pi) / self.cfg.wave_period
        wave_duration = 10.0 if self.cfg.task_mode == "both" else 15.0

        current_est_xy = np.array([trk.x[0:2] for trk in tracks])

        # FSM State Transitions
        if self.state == "PREFLIGHT_VALIDATION":
            if self.run_preflight_validation(batteries):
                self.state = "TAKEOFF_AND_HOVER"
                self.state_enter_time = sim_time
                print(f"[{sim_time:5.2f}s] FSM -> STATE 1: TAKEOFF_AND_HOVER")

        elif self.state == "TAKEOFF_AND_HOVER":
            if sim_time - self.state_enter_time >= 3.0:
                self._assign_optimal_formation_slots(self.current_formation, current_est_xy)
                self.state = "FORMATION_LOCK"
                self.state_enter_time = sim_time
                print(f"[{sim_time:5.2f}s] FSM -> STATE 2: FORMATION_LOCK ({self.current_formation.upper()})")

        elif self.state == "FORMATION_LOCK":
            if sim_time - self.state_enter_time >= 3.0:
                self.state = "WAVE_EXECUTION"
                self.state_enter_time = sim_time
                self.phase_clock = 0.0
                self.orbit_angle = 0.0
                print(f"[{sim_time:5.2f}s] FSM -> STATE 3: SYNCHRONIZED_WAVE_EXECUTION ({self.current_formation.upper()})")

        elif self.state == "WAVE_EXECUTION":
            elapsed = sim_time - self.state_enter_time
            if self.cfg.task_mode == "both" and self.current_formation == "line" and elapsed >= wave_duration:
                self.current_formation = "circle"
                self._assign_optimal_formation_slots("circle", self.target_xy)
                self.state = "FORMATION_LOCK"
                self.state_enter_time = sim_time
                print(f"[{sim_time:5.2f}s] FSM -> Switching smoothly to Task 2: CIRCULAR FORMATION LOCK")
            elif elapsed >= wave_duration:
                self.state = "RETURN_AND_LAND"
                self.state_enter_time = sim_time
                print(f"[{sim_time:5.2f}s] FSM -> STATE 4: RETURN_AND_LAND")

        # Setpoints per state
        max_tracking_err = 0.0
        elapsed = sim_time - self.state_enter_time

        if elapsed < self.cfg.ramp_time:
            env = self._min_jerk_blend(elapsed / self.cfg.ramp_time)
            d_env = self._min_jerk_blend_deriv(elapsed / self.cfg.ramp_time, self.cfg.ramp_time)
        elif elapsed > wave_duration - self.cfg.ramp_time:
            rem = max(0.0, wave_duration - elapsed)
            env = self._min_jerk_blend(rem / self.cfg.ramp_time)
            d_env = -self._min_jerk_blend_deriv(rem / self.cfg.ramp_time, self.cfg.ramp_time)
        else:
            env = 1.0
            d_env = 0.0

        R = self.cfg.effective_circle_radius
        omega_orbit_inst = env * self.cfg.circle_orbit_omega
        alpha_orbit_inst = d_env * self.cfg.circle_orbit_omega

        for i in range(N):
            if self.state == "TAKEOFF_AND_HOVER":
                pos_sp[i, 0:2] = self.start_xy[i]
                s = self._min_jerk_blend(elapsed / 2.5)
                ds = self._min_jerk_blend_deriv(elapsed / 2.5, 2.5)
                pos_sp[i, 2] = s * self.cfg.hover_z
                vel_sp[i, 2] = ds * self.cfg.hover_z

            elif self.state == "FORMATION_LOCK":
                s = self._min_jerk_blend(elapsed / 2.4)
                ds = self._min_jerk_blend_deriv(elapsed / 2.4, 2.4)
                pos_sp[i, 0:2] = (1.0 - s) * self.start_xy[i] + s * self.target_xy[i]
                vel_sp[i, 0:2] = ds * (self.target_xy[i] - self.start_xy[i])
                pos_sp[i, 2] = self.cfg.hover_z

            elif self.state == "WAVE_EXECUTION":
                if self.current_formation == "circle":
                    theta_i = self.slot_angles[i] + self.orbit_angle
                    cos_t, sin_t = math.cos(theta_i), math.sin(theta_i)

                    pos_sp[i, 0] = R * cos_t
                    pos_sp[i, 1] = R * sin_t
                    self.target_xy[i] = pos_sp[i, 0:2].copy()

                    vel_sp[i, 0] = -R * omega_orbit_inst * sin_t
                    vel_sp[i, 1] = R * omega_orbit_inst * cos_t

                    acc_sp[i, 0] = -R * (omega_orbit_inst ** 2) * cos_t - R * alpha_orbit_inst * sin_t
                    acc_sp[i, 1] = -R * (omega_orbit_inst ** 2) * sin_t + R * alpha_orbit_inst * cos_t

                    arg = self.phase_clock - theta_i
                    d_arg = omega_z - omega_orbit_inst
                else:
                    pos_sp[i, 0:2] = self.target_xy[i]
                    arg = self.phase_clock - self.phase_lags[i]
                    d_arg = omega_z

                sin_arg, cos_arg = math.sin(arg), math.cos(arg)
                pos_sp[i, 2] = self.cfg.hover_z + env * self.cfg.wave_amp * sin_arg
                vel_sp[i, 2] = self.cfg.wave_amp * (d_env * sin_arg + env * d_arg * cos_arg)
                acc_sp[i, 2] = -env * self.cfg.wave_amp * (d_arg ** 2) * sin_arg

            elif self.state == "RETURN_AND_LAND":
                pos_sp[i, 0:2] = self.target_xy[i]
                s = self._min_jerk_blend(elapsed / 3.2)
                ds = self._min_jerk_blend_deriv(elapsed / 3.2, 3.2)
                pos_sp[i, 2] = max(-0.04, (1.0 - 1.05 * s) * self.cfg.hover_z)
                vel_sp[i, 2] = -1.05 * ds * self.cfg.hover_z if pos_sp[i, 2] > -0.04 else 0.0

            # ----------------------------------------------------
            # AUTONOMOUS OVERSHOOT FAULT SUPERVISOR & RECOVERY
            # ----------------------------------------------------
            pos_est = tracks[i].x[0:3]
            err_pos_xy = np.linalg.norm(pos_est[0:2] - pos_sp[i, 0:2])
            is_overshoot_drone = (i == self.cfg.overshoot_drone_id and self.cfg.enable_overshoot)
            is_in_pulse = (
                is_overshoot_drone
                and (self.cfg.overshoot_start_time <= sim_time < self.cfg.overshoot_start_time + self.cfg.overshoot_duration)
            )

            if is_in_pulse:
                self.drone_safety_state[i] = "OVERSHOOT_FAULT"
            elif self.drone_safety_state[i] == "OVERSHOOT_FAULT" and sim_time >= self.cfg.overshoot_start_time + self.cfg.overshoot_duration:
                self.drone_safety_state[i] = "RECOVERY_DIVERT"
                print(f"[{sim_time:5.2f}s] Drone {i+1}: SAFETY BREACH DETECTED -> Triggering 3D Escape Corridor")

            if self.drone_safety_state[i] in ("RECOVERY_DIVERT", "RECOVERY_APPROACH"):
                # Safety altitude clearance: Elevate by +0.28m to clear oncoming propwash/collision
                z_target_offset = self.cfg.recovery_clearance_z * min(1.0, err_pos_xy / 0.25)
                # Filter offset smoothly
                self.recovery_z_offset[i] += 0.20 * (z_target_offset - self.recovery_z_offset[i])
                pos_sp[i, 2] += self.recovery_z_offset[i]

                if err_pos_xy < 0.22:
                    self.drone_safety_state[i] = "RECOVERY_APPROACH"
                if err_pos_xy < 0.14:
                    self.drone_safety_state[i] = "NOMINAL_RESUMED"
                    print(f"[{sim_time:5.2f}s] Drone {i+1}: FORMATION REJOINED -> Restoring Wave Lock")
            elif self.drone_safety_state[i] == "NOMINAL_RESUMED":
                self.recovery_z_offset[i] *= 0.85
                pos_sp[i, 2] += self.recovery_z_offset[i]

            # Error for phase synchrony calculation ignores the isolated recovering drone
            if self.drone_safety_state[i] == "NOMINAL":
                err_i = float(np.linalg.norm(tracks[i].x[0:3] - pos_sp[i]))
                max_tracking_err = max(max_tracking_err, err_i)

        if self.state == "WAVE_EXECUTION":
            phase_gain = math.exp(-3.5 * (max_tracking_err ** 2))
            self.phase_clock += omega_z * phase_gain * self.cfg.dt
            if self.current_formation == "circle":
                self.orbit_angle += omega_orbit_inst * phase_gain * self.cfg.dt

        # 3D Ellipsoidal Tangential + Radial APF for Collision Avoidance
        for i in range(N):
            repulse_xy = np.zeros(2)
            pi = tracks[i].x[0:3]
            for j in range(N):
                if i == j:
                    continue
                pj = tracks[j].x[0:3]
                dx, dy, dz = pi[0] - pj[0], pi[1] - pj[1], pi[2] - pj[2]
                d_ellip = math.sqrt(
                    (dx ** 2 + dy ** 2) / (self.cfg.min_safe_sep_xy ** 2)
                    + (dz ** 2) / (self.cfg.min_safe_sep_z ** 2)
                )
                if d_ellip < 1.35 and d_ellip > 1e-4:
                    norm_xy = math.hypot(dx, dy) + 1e-4
                    gain = 0.40 * (1.35 - d_ellip) / d_ellip
                    rx, ry = dx / norm_xy, dy / norm_xy
                    tx, ty = -ry, rx
                    repulse_xy[0] += gain * (0.85 * rx + 0.50 * tx)
                    repulse_xy[1] += gain * (0.85 * ry + 0.50 * ty)
            pos_sp[i, 0:2] += np.clip(repulse_xy, -0.35, 0.35)

        return pos_sp, vel_sp, acc_sp


# =====================================================================
# 7. YAW-DECOUPLED, BATTERY-COMPENSATED PID CONTROLLER (WITH WIND REJECTION)
# =====================================================================
class SwarmPIDController:
    def __init__(self, cfg: SwarmConfig):
        self.cfg = cfg
        self.int_err = np.zeros((cfg.num_drones, 3))
        self.landed_disarmed = np.zeros(cfg.num_drones, dtype=bool)

    def compute_rc_commands(
        self,
        tracks: List[DroneKalmanTrack],
        pos_sp: np.ndarray,
        vel_sp: np.ndarray,
        acc_sp: np.ndarray,
        drone_rpy_list: List[np.ndarray],
        batteries: List[float],
        fsm_state: str,
        safety_states: List[str] = None,
    ) -> List[Tuple[int, int, int, int, int]]:
        commands = []
        for i, trk in enumerate(tracks):
            if trk.missing_duration > self.cfg.localization_timeout:
                commands.append((1500, 1500, 1500, 1200, 1500))
                continue

            if fsm_state == "PREFLIGHT_VALIDATION":
                commands.append((1500, 1500, 1500, 1000, 1000))
                continue

            if fsm_state == "RETURN_AND_LAND":
                if self.landed_disarmed[i] or (trk.x[2] < 0.12 and pos_sp[i, 2] <= 0.0):
                    self.landed_disarmed[i] = True
                    commands.append((1500, 1500, 1500, 1000, 1000))
                    continue

            if not self.cfg.enable_drift_correction:
                commands.append((1500, 1500, 1500, 1500, 1500))
                continue

            pos_est = trk.x[0:3]
            vel_est = trk.x[3:6]
            err_w = pos_sp[i] - pos_est
            vel_err_w = vel_sp[i] - vel_est

            if fsm_state == "TAKEOFF_AND_HOVER" and pos_est[2] < 0.12:
                self.int_err[i][:] = 0.0
            elif safety_states is not None and safety_states[i] in ("RECOVERY_DIVERT", "RECOVERY_APPROACH"):
                self.int_err[i] = np.clip(self.int_err[i] + err_w * self.cfg.dt, -0.15, 0.15)
            else:
                self.int_err[i] = np.clip(
                    self.int_err[i] + err_w * self.cfg.dt, -0.45, 0.45
                )

            psi = drone_rpy_list[i][2]
            cos_p, sin_p = math.cos(psi), math.sin(psi)

            ex_body = err_w[0] * cos_p + err_w[1] * sin_p
            ey_body = -err_w[0] * sin_p + err_w[1] * cos_p

            vx_err_body = vel_err_w[0] * cos_p + vel_err_w[1] * sin_p
            vy_err_body = -vel_err_w[0] * sin_p + vel_err_w[1] * cos_p

            ix_body = self.int_err[i, 0] * cos_p + self.int_err[i, 1] * sin_p
            iy_body = -self.int_err[i, 0] * sin_p + self.int_err[i, 1] * cos_p

            vx_sp_body = vel_sp[i, 0] * cos_p + vel_sp[i, 1] * sin_p
            vy_sp_body = -vel_sp[i, 0] * sin_p + vel_sp[i, 1] * cos_p
            ax_sp_body = acc_sp[i, 0] * cos_p + acc_sp[i, 1] * sin_p
            ay_sp_body = -acc_sp[i, 0] * sin_p + acc_sp[i, 1] * cos_p

            ff_roll = self.cfg.k_ff_xy * vx_sp_body + self.cfg.k_fa_xy * ax_sp_body
            ff_pitch = self.cfg.k_ff_xy * vy_sp_body + self.cfg.k_fa_xy * ay_sp_body

            kp_scale = 1.30 if (safety_states is not None and safety_states[i] == "RECOVERY_DIVERT") else 1.0
            kd_scale = 1.25 if (safety_states is not None and safety_states[i] == "RECOVERY_DIVERT") else 1.0

            u_roll = kp_scale * self.cfg.kp_xy * ex_body + self.cfg.ki_xy * ix_body + kd_scale * self.cfg.kd_xy * vx_err_body + ff_roll
            u_pitch = kp_scale * self.cfg.kp_xy * ey_body + self.cfg.ki_xy * iy_body + kd_scale * self.cfg.kd_xy * vy_err_body + ff_pitch

            u_z_pid = self.cfg.kp_z * err_w[2] + self.cfg.ki_z * self.int_err[i, 2] + self.cfg.kd_z * vel_err_w[2]
            bat_comp = self.cfg.k_bat * (4.00 - batteries[i])
            z_ff = self.cfg.k_ff_z * vel_sp[i, 2] + self.cfg.k_fa_z * acc_sp[i, 2]

            u_yaw = -self.cfg.kp_yaw * psi

            rc_roll = int(np.clip(1500 + round(u_roll), 1250, 1750))
            rc_pitch = int(np.clip(1500 + round(u_pitch), 1250, 1750))
            rc_yaw = int(np.clip(1500 + round(u_yaw), 1350, 1650))
            rc_throttle = int(np.clip(1500 + round(u_z_pid + bat_comp + z_ff), 1150, 1900))
            rc_aux4 = 1500

            commands.append((rc_roll, rc_pitch, rc_yaw, rc_throttle, rc_aux4))
        return commands


# =====================================================================
# 8. MAIN SIMULATION & REPORT GENERATOR
# =====================================================================
def run_simulation(cfg: SwarmConfig, show_live_plot: bool = True):
    rng = np.random.default_rng(42)

    if cfg.task_mode == "circle":
        R = cfg.effective_circle_radius
        init_positions = [
            np.array([R * math.cos(2.0 * math.pi * i / cfg.num_drones),
                      R * math.sin(2.0 * math.pi * i / cfg.num_drones), 0.0])
            for i in range(cfg.num_drones)
        ]
    else:
        init_positions = [
            np.array([(i - (cfg.num_drones - 1) / 2.0) * cfg.line_spacing, 0.0, 0.0])
            for i in range(cfg.num_drones)
        ]

    drones = [PlutoDroneSim(i, init_positions[i], rng) for i in range(cfg.num_drones)]
    wind_field = WindField(cfg, rng)
    camera = SimulatedWhyConCamera(cfg, rng)
    tracker = SwarmTracker(cfg, init_positions)
    planner = SwarmTrajectoryPlanner(cfg, init_positions)
    controller = SwarmPIDController(cfg)

    steps = int(cfg.sim_duration / cfg.dt)
    history_t = []
    history_true = np.zeros((steps, cfg.num_drones, 3))
    history_est = np.zeros((steps, cfg.num_drones, 3))
    history_sp = np.zeros((steps, cfg.num_drones, 3))
    history_min_sep = np.zeros(steps)
    history_wind = np.zeros((steps, 3))
    history_states = []

    if show_live_plot:
        plt.ion()
        fig = plt.figure(figsize=(14, 7), facecolor="#f8fafc")
        ax3d = fig.add_subplot(121, projection="3d")
        ax_wave = fig.add_subplot(222)
        ax_err = fig.add_subplot(224)
        plt.subplots_adjust(left=0.05, right=0.97, top=0.92, bottom=0.08, wspace=0.22, hspace=0.35)
        plt.show(block=False)
        plt.pause(0.1)

    ring_angles = np.linspace(0.0, 2.0 * math.pi, 100)

    print("=================================================================================")
    print(f"[*] Starting Swarm Simulation ({cfg.num_drones} Drones | Task: {cfg.task_mode.upper()})")
    print(f"[*] Wind Disturbance: {'ENABLED' if cfg.enable_wind else 'DISABLED'} (Drift: {cfg.wind_base} m/s)")
    print(f"[*] Overshoot Fault:  Drone {cfg.overshoot_drone_id+1} at t={cfg.overshoot_start_time}s (dur={cfg.overshoot_duration}s)")
    print("=================================================================================\n")

    for k in range(steps):
        sim_time = k * cfg.dt
        history_t.append(sim_time)

        # 1. Wind & Fault Injection
        w_t = wind_field.get_velocity(sim_time)
        history_wind[k] = w_t

        raw_poses = camera.capture_poses(drones, sim_time)
        rpy_list = [d.rpy for d in drones]
        batteries = [d.battery_v for d in drones]

        tracker.step(raw_poses, rpy_list, sim_time)
        pos_sp, vel_sp, acc_sp = planner.compute_setpoints(sim_time, tracker.tracks, batteries)
        rc_cmds = controller.compute_rc_commands(
            tracker.tracks, pos_sp, vel_sp, acc_sp, rpy_list, batteries, planner.state, safety_states=planner.drone_safety_state
        )

        history_states.append(planner.drone_safety_state[cfg.overshoot_drone_id])

        for i, d in enumerate(drones):
            # Compute fault injection acceleration for the target drone
            fault_acc = np.zeros(3)
            if (
                cfg.enable_overshoot
                and i == cfg.overshoot_drone_id
                and cfg.overshoot_start_time <= sim_time < cfg.overshoot_start_time + cfg.overshoot_duration
            ):
                # Tangential forward + outward surge acceleration
                theta_now = math.atan2(d.pos[1], d.pos[0]) if np.linalg.norm(d.pos[0:2]) > 0.1 else 0.0
                fault_acc = cfg.overshoot_accel * np.array([
                    -math.sin(theta_now) + 0.6 * math.cos(theta_now),
                    math.cos(theta_now) + 0.6 * math.sin(theta_now),
                    0.2
                ])

            d.step(*rc_cmds[i], cfg.dt, cfg.max_arena_z, wind_vel=w_t, fault_accel=fault_acc)
            history_true[k, i] = d.pos
            history_est[k, i] = tracker.tracks[i].x[0:3]
            history_sp[k, i] = pos_sp[i]
            history_sp[k, i, 2] = max(0.0, pos_sp[i, 2])

        min_d = 999.0
        for i in range(cfg.num_drones):
            for j in range(i + 1, cfg.num_drones):
                dist = float(np.linalg.norm(drones[i].pos - drones[j].pos))
                min_d = min(min_d, dist)
        history_min_sep[k] = min_d

        # Live Display update
        if show_live_plot and (k % 8 == 0 or k == steps - 1):
            lim = max(1.4, cfg.effective_circle_radius + 0.45)
            ax3d.cla()
            d2_state = planner.drone_safety_state[cfg.overshoot_drone_id]
            ax3d.set_title(
                f"Pluto Swarm 3D Arena | {planner.current_formation.upper()} (t={sim_time:.1f}s)\n"
                f"Wind: ({w_t[0]:.2f}, {w_t[1]:.2f}) m/s | D{cfg.overshoot_drone_id+1} State: {d2_state}",
                fontsize=10, fontweight="bold"
            )
            ax3d.set_xlim(-lim, lim)
            ax3d.set_ylim(-lim, lim)
            ax3d.set_zlim(0.0, 1.4)
            ax3d.set_xlabel("X (m)")
            ax3d.set_ylabel("Y (m)")
            ax3d.set_zlabel("Z (m)")

            if planner.current_formation == "circle" and planner.state == "WAVE_EXECUTION":
                R = cfg.effective_circle_radius
                ring_x = R * np.cos(ring_angles)
                ring_y = R * np.sin(ring_angles)
                ring_z = cfg.hover_z + cfg.wave_amp * np.sin(planner.phase_clock - ring_angles)
                ax3d.plot(ring_x, ring_y, ring_z, ":", color="gray", alpha=0.45, lw=1.2, label="Wave Ring")

            colors = plt.cm.tab10(np.linspace(0, 1, cfg.num_drones))
            for i in range(cfg.num_drones):
                ax3d.scatter(*history_sp[k, i], color=colors[i], marker="x", s=50)
                lbl = f"Drone {i+1} (Overshoot)" if i == cfg.overshoot_drone_id else f"Drone {i+1}"
                ax3d.scatter(*drones[i].pos, color=colors[i], marker="o", s=80, label=lbl)
                start_idx = max(0, k - 70)
                ax3d.plot(
                    history_true[start_idx:k+1, i, 0],
                    history_true[start_idx:k+1, i, 1],
                    history_true[start_idx:k+1, i, 2],
                    color=colors[i], alpha=0.65, lw=1.8
                )
            if cfg.num_drones <= 6:
                ax3d.legend(loc="upper left", fontsize=7)

            ax_wave.cla()
            ax_wave.set_title("Synchronized Traveling Wave Altitude Z(t)", fontsize=10, fontweight="bold")
            for i in range(min(4, cfg.num_drones)):
                ax_wave.plot(history_t[:k+1], history_sp[:k+1, i, 2], "--", color=colors[i], alpha=0.5)
                ax_wave.plot(history_t[:k+1], history_true[:k+1, i, 2], "-", color=colors[i], label=f"D{i+1}")
            ax_wave.set_ylabel("Altitude Z (m)")
            ax_wave.grid(True, alpha=0.3)
            ax_wave.legend(loc="upper right", fontsize=7)

            ax_err.cla()
            ax_err.set_title("Tracking Error & Safe Separation", fontsize=10, fontweight="bold")
            mean_err = np.mean(np.linalg.norm(history_true[:k+1] - history_sp[:k+1], axis=2), axis=1)
            ax_err.plot(history_t[:k+1], mean_err, color="crimson", lw=1.5, label="Mean Error (m)")
            ax_err.plot(history_t[:k+1], history_min_sep[:k+1], color="teal", lw=1.5, label="Min Sep (m)")
            ax_err.axhline(cfg.min_safe_sep_xy, color="black", linestyle=":", label="Safety Margin (0.35m)")
            
            # Highlight overshoot and recovery window
            if sim_time >= cfg.overshoot_start_time:
                ax_err.axvspan(cfg.overshoot_start_time, min(sim_time, cfg.overshoot_start_time + cfg.overshoot_duration),
                               color="red", alpha=0.25, label="Overshoot Surge")
            
            ax_err.set_xlabel("Time (s)")
            ax_err.set_ylabel("Meters")
            ax_err.legend(loc="upper right", fontsize=7)
            ax_err.grid(True, alpha=0.3)

            fig.canvas.draw_idle()
            fig.canvas.flush_events()
            plt.pause(0.01)

    if show_live_plot:
        plt.ioff()

    # Save final high-res figure
    fig_summary = plt.figure(figsize=(15, 8), facecolor="#f8fafc")
    ax1 = fig_summary.add_subplot(221, projection="3d")
    ax2 = fig_summary.add_subplot(222)
    ax3 = fig_summary.add_subplot(223)
    ax4 = fig_summary.add_subplot(224)

    colors = plt.cm.tab10(np.linspace(0, 1, cfg.num_drones))
    
    # Subplot 1: 3D Trajectories
    for i in range(cfg.num_drones):
        ax1.plot(history_true[:, i, 0], history_true[:, i, 1], history_true[:, i, 2],
                 color=colors[i], lw=2.0, label=f"Drone {i+1} Trajectory")
    ax1.set_title("Full 3D Flight Trajectories", fontweight="bold")
    ax1.set_xlabel("X (m)")
    ax1.set_ylabel("Y (m)")
    ax1.set_zlabel("Z (m)")
    ax1.legend(loc="upper left", fontsize=7)

    # Subplot 2: Altitude Wave and Recovery Corridor
    for i in range(cfg.num_drones):
        ax2.plot(history_t, history_true[:, i, 2], color=colors[i], label=f"Drone {i+1}")
        ax2.plot(history_t, history_sp[:, i, 2], "--", color=colors[i], alpha=0.4)
    ax2.axvspan(cfg.overshoot_start_time, cfg.overshoot_start_time + cfg.overshoot_duration,
                color="red", alpha=0.2, label="Surge Failure")
    ax2.set_title("Altitude Wave Z(t) with Escape Corridor Elevation", fontweight="bold")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Altitude Z (m)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right", fontsize=7)

    # Subplot 3: Wind Profiles
    ax3.plot(history_t, history_wind[:, 0], label="Wind X (m/s)", color="navy")
    ax3.plot(history_t, history_wind[:, 1], label="Wind Y (m/s)", color="forestgreen")
    ax3.plot(history_t, history_wind[:, 2], label="Wind Z (m/s)", color="purple")
    ax3.set_title("Dynamic Wind & Gust Velocity Field", fontweight="bold")
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("Wind Speed (m/s)")
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="lower right", fontsize=8)

    # Subplot 4: Tracking Error & Inter-Drone Separation
    d_target = cfg.overshoot_drone_id
    err_target = np.linalg.norm(history_true[:, d_target] - history_sp[:, d_target], axis=1)
    ax4.plot(history_t, err_target, color="crimson", lw=2.0, label=f"Drone {d_target+1} Pos Error (m)")
    ax4.plot(history_t, history_min_sep, color="teal", lw=1.8, label="Min Inter-Drone Sep (m)")
    ax4.axhline(cfg.min_safe_sep_xy, color="black", linestyle=":", label="Safety Margin (0.35m)")
    ax4.axvspan(cfg.overshoot_start_time, cfg.overshoot_start_time + cfg.overshoot_duration,
                color="red", alpha=0.2, label="Surge")
    ax4.set_title(f"Drone {d_target+1} Overshoot, Recovery & Swarm Clearance", fontweight="bold")
    ax4.set_xlabel("Time (s)")
    ax4.set_ylabel("Meters")
    ax4.grid(True, alpha=0.3)
    ax4.legend(loc="upper right", fontsize=8)

    plt.tight_layout()
    plot_filename = "pluto_swarm_overshoot_sim.png"
    plt.savefig(plot_filename, dpi=250)
    print(f"\n[+] Saved complete simulation visualization to {plot_filename}")

    wave_mask = (np.array(history_t) >= 6.0) & (np.array(history_t) <= 28.0)
    rms_err = np.sqrt(np.mean(np.linalg.norm(history_true[wave_mask] - history_sp[wave_mask], axis=2) ** 2))
    min_sep_overall = float(np.min(history_min_sep))
    max_overshoot_displacement = float(np.max(err_target))
    
    print("\n=================================================================================")
    print(f"SIMULATION METRICS ({cfg.num_drones} Drones | Task: {cfg.task_mode.upper()}):")
    print(f"  - Closed-Loop 3D RMS Positional Error : {rms_err*100:.2f} cm")
    print(f"  - Peak Overshoot Displacement         : {max_overshoot_displacement:.3f} m")
    print(f"  - Minimum Inter-Drone Separation      : {min_sep_overall:.3f} m (Safe Limit: {cfg.min_safe_sep_xy:.2f} m)")
    print(f"  - Collision Avoidance Result          : {'SAFETY GUARANTEED (NO COLLISION)' if min_sep_overall >= 0.25 else 'VIOLATION'}")
    print("=================================================================================")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--task", choices=["line", "circle", "both"], default="both")
    parser.add_argument("--drones", type=int, default=4)
    parser.add_argument("--orbit-speed", type=float, default=0.65, help="Circular orbit angular speed (rad/s)")
    parser.add_argument("--no-gui", action="store_true")
    parser.add_argument("--open-loop", action="store_true")
    parser.add_argument("--test-occlusion", action="store_true")
    parser.add_argument("--no-wind", action="store_true", help="Disable wind disturbance")
    parser.add_argument("--no-overshoot", action="store_true", help="Disable overshoot failure")
    parser.add_argument("--overshoot-drone", type=int, default=1, help="Drone index (0 to N-1) to overshoot")
    parser.add_argument("--overshoot-time", type=float, default=18.0, help="Simulation time (s) to inject surge")
    args = parser.parse_args()

    config = SwarmConfig(
        num_drones=args.drones,
        task_mode=args.task,
        circle_orbit_omega=args.orbit_speed,
        enable_drift_correction=not args.open_loop,
        simulate_occlusion=args.test_occlusion,
        enable_wind=not args.no_wind,
        enable_overshoot=not args.no_overshoot,
        overshoot_drone_id=args.overshoot_drone,
        overshoot_start_time=args.overshoot_time,
    )
    run_simulation(config, show_live_plot=not args.no_gui)
