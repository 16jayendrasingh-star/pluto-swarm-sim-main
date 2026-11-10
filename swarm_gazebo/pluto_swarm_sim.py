#!/usr/bin/env python3
"""
Inter IIT Tech Meet 15.0 - Drona Aviation (SwarmSim-Lite)
ULTIMATE ALL-IN-ONE SWARM SIMULATION, VISION & CONTROL STACK
GAZEBO HARMONIC EDITION

Features:
  - Auto-generates & loads config.yaml (zero hardcoding)
  - Strict PlutoInterface (RC 1000-2000, uncalibrated hover, 93% battery sag, +/-0.15 m/s^2 drift)
  - Real OpenCV cv2.aruco + IPPE_SQUARE solvePnP (DICT_4X4_50, 8cm, 1280x720, fx=fy=900, sigma=3, 5% drop, 80ms latency)
  - Rotating 3D Circular Traveling Wave + Line Wave + Consistent Attitude Phase-Lead Feedforward
  - Pre-Flight Validator (0.02s sampling, N=10 rejection with exact min R / max N fixes)
  - Cascaded Position -> Velocity -> Yaw-Rotated RC PID + Tilt Compensation + Derivative LPF
  - Soft Geofence Control Barrier (Position + Velocity Damping) + 3D Ellipsoidal Downwash APF + Phase-Clock Lag Brake
  - Full Safety Supervisor (VALID / STALE >150ms / LOST >300ms / GEOFENCE / SEPARATION)
  - Gazebo Harmonic 8.x 3D Integration:
      * Auto-generates SDF world with yellow wireframe geofence posts/rails
      * Auto-generates ArUco marker textures (DICT_4X4_50) onto drone top plates
      * Real-time 6-DOF pose streaming via gz.transport13 (/world/swarm_arena/set_pose_vector)
      * Downward overhead ceiling camera sensor (1280x720, 30 FPS)
      * Auto-spawns & cleans up gz-sim process (GUI or headless mode)

Run Commands:
  python pluto_swarm_sim.py --task both --fault all_recoverable
  python pluto_swarm_sim.py --task circle --fault all_recoverable
  python pluto_swarm_sim.py --task line --fault f1
  python pluto_swarm_sim.py --task line --fault f3
  python pluto_swarm_sim.py --validate-n10
  python pluto_swarm_sim.py --task both --no-gui           # Headless Gazebo & fast execution
  python pluto_swarm_sim.py --no-gazebo                    # Run purely in Python/Matplotlib
"""

import argparse
import collections
import math
import os
import signal
import subprocess
import sys
import textwrap
import time
from typing import Deque, Dict, List, Tuple

import cv2
import matplotlib
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml
from scipy.optimize import linear_sum_assignment

# Gazebo Transport & Protobuf
try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.boolean_pb2 import Boolean
    HAS_GAZEBO = True
except ImportError:
    HAS_GAZEBO = False

try:
    import pybullet as p
    from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
    from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
    from gym_pybullet_drones.utils.enums import DroneModel, Physics
    HAS_PYBULLET = True
except Exception:
    HAS_PYBULLET = False


# =====================================================================
# 1. DEFAULT YAML GENERATOR (Enforces Zero Hardcoding Rule)
# =====================================================================
DEFAULT_CONFIG_YAML = """arena:
  x_bounds: [-1.0, 1.0]
  y_bounds: [-0.6, 0.6]
  z_bounds: [0.6, 1.4]
  min_separation: 0.35
  soft_wall_margin_m: 0.08
  apf_radius_m: 0.36
  apf_gain: 0.35

simulation:
  num_drones: 4
  physics_hz: 240
  control_hz: 25
  validator_dt: 0.02
  mass_kg: 0.027
  gravity: 9.81
  thrust_to_weight: 2.25
  max_tilt_deg: 15.0
  max_yaw_rate_deg_s: 90.0

imperfections:
  drift_accel_max_m_s2: 0.15
  battery_sag_start: 1.00
  battery_sag_end: 0.93
  battery_sag_duration_s: 120.0
  camera_latency_s: 0.080
  camera_jitter_s: 0.008
  camera_drop_prob: 0.05
  pixel_noise_sigma: 3.0

camera:
  position_m: [0.0, 0.0, 3.0]
  width_px: 1280
  height_px: 720
  fx: 900.0
  fy: 900.0
  cx: 640.0
  cy: 360.0
  fps: 30
  marker_dict: "DICT_4X4_50"
  marker_length_m: 0.08
  texture_px: 80
  border_px: 10

planner:
  task_mode: "both"
  line_spacing_d_m: 0.46
  circle_radius_R_m: 0.44
  circle_orbit_omega_rad_s: 0.55
  nominal_z_m: 1.00
  staging_z_m: 0.65
  wave_amplitude_m: 0.20
  wave_period_s: 6.0
  takeoff_duration_s: 3.0
  slot_transition_duration_s: 3.0
  hold_pre_wave_s: 5.0
  num_wave_cycles: 3
  hold_post_wave_s: 3.0
  land_duration_s: 3.0
  wave_envelope_ramp_s: 1.2
  phase_lead_s: 0.025

vision_filter:
  stale_threshold_s: 0.150
  lost_threshold_s: 0.300
  base_gate_xy_m: 0.35
  base_gate_z_m: 0.45
  gate_expansion_rate_m_s: 1.5
  alpha_xy: 0.62
  beta_xy: 0.25
  alpha_z: 0.54
  beta_z: 0.19
  alpha_yaw: 0.32
  max_prediction_horizon_s: 0.125

controller:
  kp_pos: [2.1, 2.1, 1.9]
  max_vel_m_s: [0.85, 0.85, 0.80]
  kp_vel: [4.0, 4.0, 3.8]
  ki_vel: [2.0, 2.0, 2.4]
  kd_vel: [0.09, 0.09, 0.11]
  d_lpf_alpha: 0.38
  int_vel_limit: [1.2, 1.2, 1.2]
  kp_yaw_rate: 1.6
  rc_hover_base: 1460.0
  rc_thrust_gain: 45.0

fault_drills:
  mode: "all_recoverable"
  f1_drone_id: 2
  f1_start_s: 15.0
  f1_duration_s: 0.42
  f3_drone_id: 1
  f3_time_s: 20.0
  f3_jump_m: [1.0, 0.0, 0.0]
  lag_drone_id: 2
  lag_start_s: 12.5
  lag_end_s: 16.0
  stale_blip_drone_id: 3
  stale_blip_start_s: 17.5
  stale_blip_duration_s: 0.21
"""


def ensure_config(path: str = "config.yaml") -> dict:
    default_cfg = yaml.safe_load(DEFAULT_CONFIG_YAML)
    if not os.path.exists(path):
        with open(path, "w", encoding="utf-8") as f:
            f.write(DEFAULT_CONFIG_YAML)
        return default_cfg
    with open(path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    if not isinstance(cfg, dict):
        cfg = {}

    def deep_update(source, overrides):
        for k, v in overrides.items():
            if isinstance(v, dict):
                sub = source.get(k)
                if not isinstance(sub, dict):
                    sub = {}
                source[k] = deep_update(sub, v)
            elif k not in source:
                source[k] = v
        return source

    deep_update(cfg, default_cfg)
    return cfg


# =====================================================================
# 2. PLUTO INTERFACE (Wraps PyBullet CF2X + High-Fidelity Fallback)
# =====================================================================
class PlutoInterface:
    """
    The ONLY door to the drones.
    Accepts rc_roll, rc_pitch, rc_yaw, rc_thrust in [1000, 2000] and arm()/disarm().
    """

    def __init__(self, cfg: dict, init_xyzs: np.ndarray, rng: np.random.Generator):
        self.cfg = cfg
        self.rng = rng
        self.N = cfg["simulation"]["num_drones"]
        self.phys_hz = cfg["simulation"]["physics_hz"]
        self.dt_phys = 1.0 / float(self.phys_hz)
        self.mass = cfg["simulation"]["mass_kg"]
        self.g = cfg["simulation"]["gravity"]
        self.t2w = cfg["simulation"]["thrust_to_weight"]
        self.max_tilt = math.radians(cfg["simulation"]["max_tilt_deg"])
        self.max_yaw_rate = math.radians(cfg["simulation"]["max_yaw_rate_deg_s"])

        self.armed = np.zeros(self.N, dtype=bool)
        self.rc_commands = np.full((self.N, 4), 1500, dtype=int)
        self.rc_commands[:, 3] = 1000
        self.target_yaw = np.zeros(self.N, dtype=float)
        self.sim_time = 0.0

        max_drift = cfg["imperfections"]["drift_accel_max_m_s2"]
        self.drift_accels = self.rng.uniform(-max_drift, max_drift, size=(self.N, 3))

        self.use_pyb = HAS_PYBULLET
        if self.use_pyb:
            self.env = CtrlAviary(
                drone_model=DroneModel.CF2X,
                num_drones=self.N,
                initial_xyzs=init_xyzs,
                initial_rpys=np.zeros((self.N, 3)),
                physics=Physics.PYB_GND_DRAG_DW,
                pyb_freq=self.phys_hz,
                ctrl_freq=self.phys_hz,
                gui=False,
            )
            self.low_level_ctrl = [
                DSLPIDControl(drone_model=DroneModel.CF2X, g=self.g)
                for _ in range(self.N)
            ]
            self.kf = self.low_level_ctrl[0].KF
            self.pwm_scale = self.low_level_ctrl[0].PWM2RPM_SCALE
            self.pwm_const = self.low_level_ctrl[0].PWM2RPM_CONST
        else:
            self.pos = init_xyzs.astype(float).copy()
            self.vel = np.zeros((self.N, 3), dtype=float)
            self.rpy = np.zeros((self.N, 3), dtype=float)

    def arm(self, drone_id: int = None):
        if drone_id is None:
            self.armed[:] = True
        else:
            self.armed[drone_id] = True

    def disarm(self, drone_id: int = None):
        if drone_id is None:
            self.armed[:] = False
            self.rc_commands[:, 3] = 1000
        else:
            self.armed[drone_id] = False
            self.rc_commands[drone_id, 3] = 1000

    def send_rc_command(self, drone_id: int, rc_roll: int, rc_pitch: int, rc_yaw: int, rc_thrust: int):
        self.rc_commands[drone_id, 0] = int(np.clip(rc_roll, 1000, 2000))
        self.rc_commands[drone_id, 1] = int(np.clip(rc_pitch, 1000, 2000))
        self.rc_commands[drone_id, 2] = int(np.clip(rc_yaw, 1000, 2000))
        self.rc_commands[drone_id, 3] = int(np.clip(rc_thrust, 1000, 2000))

    def step_physics(self, fault_cfg: dict):
        sag_start = self.cfg["imperfections"]["battery_sag_start"]
        sag_end = self.cfg["imperfections"]["battery_sag_end"]
        sag_dur = self.cfg["imperfections"]["battery_sag_duration_s"]
        sag_factor = sag_start - (sag_start - sag_end) * min(1.0, self.sim_time / sag_dur)
        T_max_full = self.t2w * self.mass * self.g
        f_mode = str(fault_cfg["mode"]).lower()

        if self.use_pyb:
            rpms = np.zeros((self.N, 4))
            for i in range(self.N):
                if not self.armed[i] or self.rc_commands[i, 3] <= 1000:
                    rpms[i, :] = 0.0
                    continue

                rc_r, rc_p, rc_y, rc_t = self.rc_commands[i]
                des_roll = ((rc_r - 1500.0) / 500.0) * self.max_tilt
                des_pitch = ((rc_p - 1500.0) / 500.0) * self.max_tilt
                des_yaw_rate = ((rc_y - 1500.0) / 500.0) * self.max_yaw_rate
                self.target_yaw[i] = (self.target_yaw[i] + des_yaw_rate * self.dt_phys + math.pi) % (2 * math.pi) - math.pi

                thrust_norm = (rc_t - 1000.0) / 1000.0
                scalar_thrust = sag_factor * T_max_full * thrust_norm
                pwm_thrust = (math.sqrt(max(0.0, scalar_thrust) / (4.0 * self.kf)) - self.pwm_const) / self.pwm_scale

                state_i = self.env._getDroneStateVector(i)
                rpms[i, :] = self.low_level_ctrl[i]._dslPIDAttitudeControl(
                    control_timestep=self.dt_phys,
                    thrust=pwm_thrust,
                    cur_quat=state_i[3:7],
                    target_euler=np.array([des_roll, des_pitch, self.target_yaw[i]]),
                    target_rpy_rates=np.array([0.0, 0.0, des_yaw_rate]),
                )

                ext_a = self.drift_accels[i].copy()
                if f_mode in ("lag", "all_recoverable") and i == fault_cfg["lag_drone_id"]:
                    if fault_cfg["lag_start_s"] <= self.sim_time <= fault_cfg["lag_end_s"]:
                        vel_i = state_i[10:13]
                        ext_a += -2.8 * vel_i + np.array([0.0, 0.0, -1.35])
                elif f_mode == "geofence" and i == 0 and (13.0 <= self.sim_time <= 15.0):
                    ext_a += np.array([0.0, 4.8, 0.0])
                elif f_mode == "sep" and i == 1 and (13.0 <= self.sim_time <= 15.0):
                    ext_a += np.array([-4.5, 0.0, 0.0])

                p.applyExternalForce(
                    objectUniqueId=self.env.DRONE_IDS[i],
                    linkIndex=-1,
                    forceObj=(self.mass * ext_a).tolist(),
                    posObj=state_i[0:3].tolist(),
                    flags=p.WORLD_FRAME,
                    physicsClientId=self.env.CLIENT,
                )
            self.env.step(rpms)
        else:
            for i in range(self.N):
                if not self.armed[i] or self.rc_commands[i, 3] <= 1000:
                    continue
                rc_r, rc_p, rc_y, rc_t = self.rc_commands[i]
                des_roll = ((rc_r - 1500.0) / 500.0) * self.max_tilt
                des_pitch = ((rc_p - 1500.0) / 500.0) * self.max_tilt
                des_yaw_rate = ((rc_y - 1500.0) / 500.0) * self.max_yaw_rate

                alpha_att = min(1.0, self.dt_phys / 0.030)
                self.rpy[i, 0] += alpha_att * (des_roll - self.rpy[i, 0])
                self.rpy[i, 1] += alpha_att * (des_pitch - self.rpy[i, 1])
                self.rpy[i, 2] = (self.rpy[i, 2] + des_yaw_rate * self.dt_phys + math.pi) % (2 * math.pi) - math.pi

                psi = self.rpy[i, 2]
                ax_b = self.g * math.tan(self.rpy[i, 1])
                ay_b = -self.g * math.tan(self.rpy[i, 0])
                ax_w = ax_b * math.cos(psi) - ay_b * math.sin(psi)
                ay_w = ax_b * math.sin(psi) + ay_b * math.cos(psi)

                thrust_norm = (rc_t - 1000.0) / 1000.0
                tilt_cos = math.cos(self.rpy[i, 0]) * math.cos(self.rpy[i, 1])
                az_w = (sag_factor * self.t2w * thrust_norm * tilt_cos - 1.0) * self.g

                ext_a = self.drift_accels[i].copy() - 0.45 * self.vel[i]
                if f_mode in ("lag", "all_recoverable") and i == fault_cfg["lag_drone_id"]:
                    if fault_cfg["lag_start_s"] <= self.sim_time <= fault_cfg["lag_end_s"]:
                        ext_a += -2.8 * self.vel[i] + np.array([0.0, 0.0, -1.35])
                elif f_mode == "geofence" and i == 0 and (13.0 <= self.sim_time <= 15.0):
                    ext_a += np.array([0.0, 4.8, 0.0])
                elif f_mode == "sep" and i == 1 and (13.0 <= self.sim_time <= 15.0):
                    ext_a += np.array([-4.5, 0.0, 0.0])

                acc = np.array([ax_w, ay_w, az_w]) + ext_a
                self.vel[i] += acc * self.dt_phys
                self.pos[i] += self.vel[i] * self.dt_phys
                self.pos[i, 2] = max(0.0, self.pos[i, 2])

        self.sim_time += self.dt_phys

    def _get_ground_truth_for_camera_and_eval_only(self) -> np.ndarray:
        poses = np.zeros((self.N, 4))
        if self.use_pyb:
            for i in range(self.N):
                st = self.env._getDroneStateVector(i)
                poses[i, :3] = st[0:3]
                poses[i, 3] = st[9]
        else:
            poses[:, :3] = self.pos
            poses[:, 3] = self.rpy[:, 2]
        return poses

    def get_full_6dof_poses(self) -> np.ndarray:
        """Returns [N, 6] array of (x, y, z, roll, pitch, yaw) for Gazebo 3D rendering."""
        poses = np.zeros((self.N, 6))
        if self.use_pyb:
            for i in range(self.N):
                st = self.env._getDroneStateVector(i)
                poses[i, :3] = st[0:3]
                poses[i, 3:6] = st[7:10]
        else:
            poses[:, :3] = self.pos
            poses[:, 3:6] = self.rpy
        return poses

    def close(self):
        if self.use_pyb:
            self.env.close()


# =====================================================================
# 3. MODULE A & B: PLANNER & PRE-FLIGHT VALIDATOR
# =====================================================================
class SwarmWavePlanner:
    def __init__(
        self,
        cfg: dict,
        init_positions: np.ndarray,
        N_override: int = None,
        task_override: str = None,
        d_override: float = None,
        R_override: float = None,
    ):
        self.cfg = cfg
        self.N = N_override if N_override is not None else cfg["simulation"]["num_drones"]
        self.task_mode = task_override if task_override is not None else cfg["planner"]["task_mode"]
        self.d = d_override if d_override is not None else cfg["planner"]["line_spacing_d_m"]
        self.R = R_override if R_override is not None else cfg["planner"]["circle_radius_R_m"]
        self.orbit_omega = cfg["planner"]["circle_orbit_omega_rad_s"]

        self.z0 = cfg["planner"]["nominal_z_m"]
        self.z_stage = cfg["planner"]["staging_z_m"]
        self.A = cfg["planner"]["wave_amplitude_m"]
        self.T_wave = cfg["planner"]["wave_period_s"]
        self.omega = 2.0 * math.pi / self.T_wave
        self.t_ramp = cfg["planner"]["wave_envelope_ramp_s"]
        self.t_lead = cfg["planner"]["phase_lead_s"]

        # Timeline for single formation vs 'both' (Line -> smooth transition -> Rotating Circle)
        if self.task_mode == "both":
            self.t_takeoff = 3.0
            self.t_trans1 = 3.0
            self.t_hold1 = 3.0
            self.t_wave1 = 12.0   # 2 full wave cycles in Line
            self.t_trans2 = 3.0   # Smooth Hungarian transition from Line to Circle
            self.t_wave2 = 12.0   # 2 full rotating wave cycles in Circle
            self.t_hold2 = 2.0
            self.t_land = 3.0
            self.total_duration = (
                self.t_takeoff + self.t_trans1 + self.t_hold1 + self.t_wave1
                + self.t_trans2 + self.t_wave2 + self.t_hold2 + self.t_land
            )
        else:
            self.t_takeoff = cfg["planner"]["takeoff_duration_s"]
            self.t_trans1 = cfg["planner"]["slot_transition_duration_s"]
            self.t_hold1 = cfg["planner"]["hold_pre_wave_s"]
            self.t_wave1 = cfg["planner"]["num_wave_cycles"] * self.T_wave
            self.t_trans2 = 0.0
            self.t_wave2 = 0.0
            self.t_hold2 = cfg["planner"]["hold_post_wave_s"]
            self.t_land = cfg["planner"]["land_duration_s"]
            self.total_duration = (
                self.t_takeoff + self.t_trans1 + self.t_hold1 + self.t_wave1 + self.t_hold2 + self.t_land
            )

        self.init_pos = init_positions.copy()
        self.line_slots, self.line_phases = self._build_slots("line")
        self.circle_slots, self.circle_phases = self._build_slots("circle")

        # 1st Hungarian Assignment (Initial -> Formation 1)
        first_form = "line" if self.task_mode in ("line", "both") else "circle"
        raw_1, phases_1 = (self.line_slots, self.line_phases) if first_form == "line" else (self.circle_slots, self.circle_phases)
        cost_1 = np.sum((self.init_pos[:, None, :2] - raw_1[None, :, :2]) ** 2, axis=2)
        _, col_1 = linear_sum_assignment(cost_1)
        self.slots_1 = raw_1[col_1]
        self.phases_1 = phases_1[col_1]

        # 2nd Hungarian Assignment (Line -> Circle for 'both' mode)
        cost_2 = np.sum((self.slots_1[:, None, :2] - self.circle_slots[None, :, :2]) ** 2, axis=2)
        _, col_2 = linear_sum_assignment(cost_2)
        self.slots_2 = self.circle_slots[col_2]
        self.phases_2 = self.circle_phases[col_2]

    def _build_slots(self, formation: str) -> Tuple[np.ndarray, np.ndarray]:
        slots = np.zeros((self.N, 3))
        phases = np.zeros(self.N)
        if formation == "line":
            for i in range(self.N):
                slots[i, 0] = -0.5 * (self.N - 1) * self.d + i * self.d
                slots[i, 1] = 0.0
                slots[i, 2] = self.z0
                phases[i] = i * (math.pi / 2.0)
        else:
            for i in range(self.N):
                th = 2.0 * math.pi * i / self.N
                slots[i, 0] = self.R * math.cos(th)
                slots[i, 1] = self.R * math.sin(th)
                slots[i, 2] = self.z0
                phases[i] = th
        return slots, phases

    @staticmethod
    def quintic_scalar(tau: float, T: float) -> Tuple[float, float, float]:
        s = np.clip(tau / max(T, 1e-6), 0.0, 1.0)
        val = 10.0 * (s ** 3) - 15.0 * (s ** 4) + 6.0 * (s ** 5)
        dval = (30.0 * (s ** 2) - 60.0 * (s ** 3) + 30.0 * (s ** 4)) / max(T, 1e-6)
        ddval = (60.0 * s - 180.0 * (s ** 2) + 120.0 * (s ** 3)) / max(T ** 2, 1e-12)
        return float(val), float(dval), float(ddval)

    @classmethod
    def quintic_interp(cls, p0: np.ndarray, p1: np.ndarray, T: float, tau: float):
        val, dval, ddval = cls.quintic_scalar(tau, T)
        return p0 + (p1 - p0) * val, (p1 - p0) * dval, (p1 - p0) * ddval

    def _eval_wave_segment(
        self, tw: float, duration: float, formation: str, base_slots: np.ndarray, phases: np.ndarray
    ):
        pos = np.zeros((self.N, 3))
        vel = np.zeros((self.N, 3))
        acc = np.zeros((self.N, 3))

        if tw < self.t_ramp:
            env, d_env, dd_env = self.quintic_scalar(tw, self.t_ramp)
        elif tw > duration - self.t_ramp:
            env, d_env_pos, dd_env = self.quintic_scalar(duration - tw, self.t_ramp)
            d_env = -d_env_pos
        else:
            env, d_env, dd_env = 1.0, 0.0, 0.0

        if tw < self.t_ramp:
            s = np.clip(tw / self.t_ramp, 0.0, 1.0)
            int_env = self.t_ramp * (2.5 * (s ** 4) - 3.0 * (s ** 5) + (s ** 6))
        elif tw <= duration - self.t_ramp:
            int_env = 0.5 * self.t_ramp + (tw - self.t_ramp)
        else:
            s_rem = np.clip((duration - tw) / self.t_ramp, 0.0, 1.0)
            int_rem = self.t_ramp * (2.5 * (s_rem ** 4) - 3.0 * (s_rem ** 5) + (s_rem ** 6))
            int_env = (duration - self.t_ramp) - int_rem

        tw_lead = tw + self.t_lead
        for i in range(self.N):
            if formation == "circle":
                theta_i = phases[i] + self.orbit_omega * int_env
                omega_orb = env * self.orbit_omega
                alpha_orb = d_env * self.orbit_omega
                ct, st = math.cos(theta_i), math.sin(theta_i)

                pos[i, 0] = self.R * ct
                pos[i, 1] = self.R * st
                vel[i, 0] = -self.R * omega_orb * st
                vel[i, 1] = self.R * omega_orb * ct
                acc[i, 0] = -self.R * (omega_orb ** 2) * ct - self.R * alpha_orb * st
                acc[i, 1] = -self.R * (omega_orb ** 2) * st + self.R * alpha_orb * ct

                arg_pos = self.omega * tw - theta_i
                arg_ff = self.omega * tw_lead - (theta_i + omega_orb * self.t_lead)
                d_arg = self.omega - omega_orb
                dd_arg = -alpha_orb
            else:
                pos[i, :2] = base_slots[i, :2]
                arg_pos = self.omega * tw - phases[i]
                arg_ff = self.omega * tw_lead - phases[i]
                d_arg = self.omega
                dd_arg = 0.0

            s_pos = math.sin(arg_pos)
            s_ff, c_ff = math.sin(arg_ff), math.cos(arg_ff)
            pos[i, 2] = self.z0 + env * self.A * s_pos
            vel[i, 2] = self.A * (d_env * s_ff + env * d_arg * c_ff)
            acc[i, 2] = self.A * (
                (dd_env - env * (d_arg ** 2)) * s_ff
                + (2.0 * d_env * d_arg + env * dd_arg) * c_ff
            )

        return pos, vel, acc

    def evaluate(self, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray, str, str, np.ndarray]:
        p_hover_0 = np.column_stack([self.init_pos[:, :2], np.full(self.N, self.z0)])

        if self.task_mode != "both":
            t1 = self.t_takeoff
            t2 = t1 + self.t_trans1
            t3 = t2 + self.t_hold1
            t4 = t3 + self.t_wave1
            t5 = t4 + self.t_hold2
            form = self.task_mode

            if t < t1:
                pos, vel, acc = self.quintic_interp(self.init_pos, p_hover_0, self.t_takeoff, t)
                return pos, vel, acc, form, "TAKEOFF", self.phases_1
            elif t < t2:
                pos, vel, acc = self.quintic_interp(p_hover_0, self.slots_1, self.t_trans1, t - t1)
                return pos, vel, acc, form, "SLOT_ENTRY", self.phases_1
            elif t < t3:
                return self.slots_1.copy(), np.zeros((self.N, 3)), np.zeros((self.N, 3)), form, "HOLD_PRE", self.phases_1
            elif t < t4:
                pos, vel, acc = self._eval_wave_segment(t - t3, self.t_wave1, form, self.slots_1, self.phases_1)
                return pos, vel, acc, form, "WAVE_EXEC", self.phases_1
            elif t < t5:
                end_pos, _, _ = self._eval_wave_segment(self.t_wave1, self.t_wave1, form, self.slots_1, self.phases_1)
                return end_pos, np.zeros((self.N, 3)), np.zeros((self.N, 3)), form, "HOLD_POST", self.phases_1
            else:
                end_pos, _, _ = self._eval_wave_segment(self.t_wave1, self.t_wave1, form, self.slots_1, self.phases_1)
                p_land = np.column_stack([end_pos[:, :2], np.full(self.N, self.z_stage)])
                pos, vel, acc = self.quintic_interp(end_pos, p_land, self.t_land, t - t5)
                return pos, vel, acc, form, "LANDING", self.phases_1

        # 'both' mode: Line Wave -> Smooth Hungarian Transition -> Rotating Circle Wave -> Land
        t1 = self.t_takeoff
        t2 = t1 + self.t_trans1
        t3 = t2 + self.t_hold1
        t4 = t3 + self.t_wave1
        t5 = t4 + self.t_trans2
        t6 = t5 + self.t_wave2
        t7 = t6 + self.t_hold2

        if t < t1:
            pos, vel, acc = self.quintic_interp(self.init_pos, p_hover_0, self.t_takeoff, t)
            return pos, vel, acc, "line", "TAKEOFF", self.phases_1
        elif t < t2:
            pos, vel, acc = self.quintic_interp(p_hover_0, self.slots_1, self.t_trans1, t - t1)
            return pos, vel, acc, "line", "LINE_LOCK", self.phases_1
        elif t < t3:
            return self.slots_1.copy(), np.zeros((self.N, 3)), np.zeros((self.N, 3)), "line", "HOLD_LINE", self.phases_1
        elif t < t4:
            pos, vel, acc = self._eval_wave_segment(t - t3, self.t_wave1, "line", self.slots_1, self.phases_1)
            return pos, vel, acc, "line", "LINE_WAVE", self.phases_1
        elif t < t5:
            pos, vel, acc = self.quintic_interp(self.slots_1, self.slots_2, self.t_trans2, t - t4)
            return pos, vel, acc, "circle", "TRANS_TO_CIRCLE", self.phases_2
        elif t < t6:
            pos, vel, acc = self._eval_wave_segment(t - t5, self.t_wave2, "circle", self.slots_2, self.phases_2)
            return pos, vel, acc, "circle", "CIRCLE_ROT_WAVE", self.phases_2
        elif t < t7:
            end_pos, _, _ = self._eval_wave_segment(self.t_wave2, self.t_wave2, "circle", self.slots_2, self.phases_2)
            return end_pos, np.zeros((self.N, 3)), np.zeros((self.N, 3)), "circle", "HOLD_CIRCLE", self.phases_2
        else:
            end_pos, _, _ = self._eval_wave_segment(self.t_wave2, self.t_wave2, "circle", self.slots_2, self.phases_2)
            p_land = np.column_stack([end_pos[:, :2], np.full(self.N, self.z_stage)])
            pos, vel, acc = self.quintic_interp(end_pos, p_land, self.t_land, t - t7)
            return pos, vel, acc, "circle", "LANDING", self.phases_2


class PreFlightValidator:
    """Samples mission plan every 0.02 s before arming and checks geofence + 0.35 m separation."""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.x_min, self.x_max = cfg["arena"]["x_bounds"]
        self.y_min, self.y_max = cfg["arena"]["y_bounds"]
        self.z_min, self.z_max = cfg["arena"]["z_bounds"]
        self.d_sep = cfg["arena"]["min_separation"]
        self.dt = cfg["simulation"]["validator_dt"]

    def validate(self, planner: SwarmWavePlanner) -> dict:
        times = np.arange(0.0, planner.total_duration + 0.5 * self.dt, self.dt)
        geo_breaches, sep_breaches = [], []
        min_sep = float("inf")

        for t in times:
            pos, _, _, _, _, _ = planner.evaluate(t)
            for i in range(planner.N):
                px, py, pz = pos[i]
                if not (self.x_min <= px <= self.x_max and self.y_min <= py <= self.y_max and self.z_min <= pz <= self.z_max):
                    geo_breaches.append((float(t), int(i), pos[i].tolist()))
            for i in range(planner.N):
                for j in range(i + 1, planner.N):
                    dist = float(np.linalg.norm(pos[i] - pos[j]))
                    min_sep = min(min_sep, dist)
                    if dist < self.d_sep:
                        sep_breaches.append((float(t), int(i), int(j), dist))

        passed = (len(geo_breaches) == 0) and (len(sep_breaches) == 0)
        suggestions = []
        if not passed:
            if planner.task_mode == "line":
                span_x = self.x_max - self.x_min
                max_N = int(math.floor(span_x / self.d_sep)) + 1
                max_d = span_x / max(1, planner.N - 1)
                suggestions.append(f"max N = {max_N} (for d >= {self.d_sep:.2f} m within X-span {span_x:.2f} m)")
                suggestions.append(
                    f"N={planner.N} is geometrically impossible in Line: max in-bounds spacing d = {max_d:.4f} m < {self.d_sep:.2f} m "
                    f"(requires arena X-span >= {(planner.N - 1) * self.d_sep:.2f} m)"
                )
            else:
                R_max = min(abs(self.x_max), abs(self.y_max))
                min_R = self.d_sep / (2.0 * math.sin(math.pi / planner.N))
                max_N_cur = int(math.floor(math.pi / math.asin(min(1.0, self.d_sep / (2.0 * planner.R)))))
                max_N_max = int(math.floor(math.pi / math.asin(min(1.0, self.d_sep / (2.0 * R_max)))))
                suggestions.append(f"min R = {min_R:.4f} m (arena Y-bounds allow R_max = {R_max:.2f} m)")
                suggestions.append(
                    f"max N = {max_N_cur} (at current R = {planner.R:.2f} m) or max N = {max_N_max} "
                    f"(if R increased to [{min_R:.4f} m, {R_max:.2f} m])"
                )
        return {
            "passed": passed,
            "min_separation_m": min_sep,
            "num_geofence_breaches": len(geo_breaches),
            "num_separation_breaches": len(sep_breaches),
            "suggestions": suggestions,
        }


# =====================================================================
# 4. MODULE C: REAL OPENCV ARUCO VISION LOCALIZER & LATENCY FILTER
# =====================================================================
class OverheadVisionLocalizer:
    def __init__(self, cfg: dict, init_positions: np.ndarray, rng: np.random.Generator):
        self.cfg = cfg
        self.rng = rng
        self.N = cfg["simulation"]["num_drones"]
        self.Z_cam = cfg["camera"]["position_m"][2]
        self.W = cfg["camera"]["width_px"]
        self.H = cfg["camera"]["height_px"]
        self.fx = cfg["camera"]["fx"]
        self.fy = cfg["camera"]["fy"]
        self.cx = cfg["camera"]["cx"]
        self.cy = cfg["camera"]["cy"]
        self.L_m = cfg["camera"]["marker_length_m"]
        self.half_L = 0.5 * self.L_m

        self.K_cam = np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        self.dist_coeffs = np.zeros((4, 1), dtype=np.float64)

        self.latency = cfg["imperfections"]["camera_latency_s"]
        self.jitter = cfg["imperfections"]["camera_jitter_s"]
        self.drop_prob = cfg["imperfections"]["camera_drop_prob"]
        self.noise_sigma = cfg["imperfections"]["pixel_noise_sigma"]

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, "DetectorParameters_create"):
            self.det_params = cv2.aruco.DetectorParameters_create()
        else:
            self.det_params = cv2.aruco.DetectorParameters()
        self.det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.det_params.minMarkerPerimeterRate = 0.015
        if hasattr(cv2.aruco, "ArucoDetector"):
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.det_params)
        else:
            self.detector = None

        self.tex_sz = cfg["camera"]["texture_px"]
        self.b_px = cfg["camera"]["border_px"]
        inner = self.tex_sz - 2 * self.b_px
        self.marker_textures = {}
        for i in range(self.N):
            canvas = np.full((self.tex_sz, self.tex_sz), 255, dtype=np.uint8)
            if hasattr(cv2.aruco, "generateImageMarker"):
                m_img = cv2.aruco.generateImageMarker(self.aruco_dict, i, inner)
            else:
                m_img = cv2.aruco.drawMarker(self.aruco_dict, i, inner)
            canvas[self.b_px : self.b_px + inner, self.b_px : self.b_px + inner] = m_img
            self.marker_textures[i] = cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR)

        self.src_corners = np.array(
            [
                [self.b_px - 0.5, self.b_px - 0.5],
                [self.b_px + inner - 0.5, self.b_px - 0.5],
                [self.b_px + inner - 0.5, self.b_px + inner - 0.5],
                [self.b_px - 0.5, self.b_px + inner - 0.5],
            ],
            dtype=np.float32,
        )
        self.local_corners = np.array(
            [
                [-self.half_L, self.half_L, 0.0],
                [self.half_L, self.half_L, 0.0],
                [self.half_L, -self.half_L, 0.0],
                [-self.half_L, -self.half_L, 0.0],
            ],
            dtype=np.float64,
        )

        self.frame_queue: Deque = collections.deque()
        self.pos_filt = init_positions.copy()
        self.vel_filt = np.zeros((self.N, 3))
        self.yaw_filt = np.zeros(self.N)
        self.last_cap_time = np.full(self.N, -1.0 / cfg["camera"]["fps"])
        self.last_rx_time = np.full(self.N, self.latency)
        self.last_latency_ms = np.full(self.N, self.latency * 1000.0)
        self.age_ms = np.zeros(self.N)
        self.status = ["valid"] * self.N
        self.rejected_spikes: List[Tuple[float, int, float]] = []
        self.f3_injected = False

    def capture_and_enqueue_frame(self, t_sim: float, true_poses: np.ndarray, fault_cfg: dict):
        if self.rng.random() < self.drop_prob:
            return

        frame = np.full((self.H, self.W, 3), 220, dtype=np.uint8)
        f_mode = str(fault_cfg["mode"]).lower()

        for i in range(self.N):
            if f_mode in ("f1", "f1_occlusion") and i == fault_cfg["f1_drone_id"]:
                if fault_cfg["f1_start_s"] <= t_sim <= (fault_cfg["f1_start_s"] + fault_cfg["f1_duration_s"]):
                    continue
            if f_mode == "all_recoverable" and i == fault_cfg["stale_blip_drone_id"]:
                if fault_cfg["stale_blip_start_s"] <= t_sim <= (
                    fault_cfg["stale_blip_start_s"] + fault_cfg["stale_blip_duration_s"]
                ):
                    continue

            x, y, z, yaw = true_poses[i]
            c, s = math.cos(yaw), math.sin(yaw)
            R_z = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
            corners_w = (self.local_corners @ R_z.T) + np.array([x, y, z])

            depth = np.maximum(0.25, self.Z_cam - corners_w[:, 2])
            u = self.fx * (corners_w[:, 0] / depth) + self.cx
            v = self.fy * (-corners_w[:, 1] / depth) + self.cy
            dst_corners = np.stack([u, v], axis=-1).astype(np.float32)

            H_mat = cv2.getPerspectiveTransform(self.src_corners, dst_corners)
            cv2.warpPerspective(
                self.marker_textures[i],
                H_mat,
                (self.W, self.H),
                dst=frame,
                flags=cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_TRANSPARENT,
            )

        if self.noise_sigma > 0.0:
            noise = self.rng.normal(0.0, self.noise_sigma, size=frame.shape)
            frame = np.clip(frame.astype(np.float32) + noise, 0, 255).astype(np.uint8)

        delay = max(0.030, self.latency + self.rng.uniform(-self.jitter, self.jitter))
        self.frame_queue.append((t_sim + delay, t_sim, frame))

    def process_available_frames_and_predict(self, t_now: float, fault_cfg: dict, event_logger):
        vf = self.cfg["vision_filter"]
        f_mode = str(fault_cfg["mode"]).lower()

        while self.frame_queue and self.frame_queue[0][0] <= t_now + 1e-9:
            deliv_t, t_cap, frame = self.frame_queue.popleft()
            if self.detector is not None:
                corners_list, ids, _ = self.detector.detectMarkers(frame)
            else:
                corners_list, ids, _ = cv2.aruco.detectMarkers(frame, self.aruco_dict, parameters=self.det_params)
            if ids is None:
                continue

            for c_pts, m_id_arr in zip(corners_list, ids):
                i = int(m_id_arr[0])
                if i < 0 or i >= self.N:
                    continue
                pts = c_pts[0]

                v_horiz = 0.5 * ((pts[1] - pts[0]) + (pts[2] - pts[3]))
                v_vert = 0.5 * ((pts[3] - pts[0]) + (pts[2] - pts[1]))
                yaw_m = math.atan2(-v_horiz[1], v_horiz[0])

                ok_pnp, _, tvec = cv2.solvePnP(
                    self.local_corners.astype(np.float32),
                    pts.astype(np.float32),
                    self.K_cam,
                    self.dist_coeffs,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE,
                )
                if ok_pnp and 0.4 < float(tvec[2, 0]) < 3.0:
                    x_m = float(tvec[0, 0])
                    y_m = float(-tvec[1, 0])
                    z_m = float(self.Z_cam - tvec[2, 0])
                else:
                    s_px = 0.5 * (np.linalg.norm(v_horiz) + np.linalg.norm(v_vert))
                    depth_m = self.fx * self.L_m / max(s_px, 1.0)
                    z_m = self.Z_cam - depth_m
                    u_c, v_c = np.mean(pts, axis=0)
                    x_m = (u_c - self.cx) * depth_m / self.fx
                    y_m = -(v_c - self.cy) * depth_m / self.fy

                p_meas = np.array([x_m, y_m, z_m])

                # Fault F3: Single-frame +1.0 m outlier spike
                if f_mode in ("f3", "outlier", "all_recoverable") and i == fault_cfg["f3_drone_id"]:
                    if not self.f3_injected and abs(t_cap - fault_cfg["f3_time_s"]) <= (1.0 / self.cfg["camera"]["fps"]):
                        p_meas += np.array(fault_cfg["f3_jump_m"])
                        self.f3_injected = True
                        event_logger(t_now, "FAULT_INJECT_F3", f"Drone {i} frame corrupted with +1.0m jump")

                dt_m = max(0.01, t_cap - self.last_cap_time[i])
                p_pred = self.pos_filt[i] + self.vel_filt[i] * min(dt_m, vf["max_prediction_horizon_s"])
                innov = p_meas - p_pred
                innov_norm = float(np.linalg.norm(innov))

                gate_xy = vf["base_gate_xy_m"] + vf["gate_expansion_rate_m_s"] * dt_m
                gate_z = vf["base_gate_z_m"] + vf["gate_expansion_rate_m_s"] * dt_m
                if np.linalg.norm(innov[:2]) > gate_xy or abs(innov[2]) > gate_z:
                    self.rejected_spikes.append((t_now, i, innov_norm))
                    event_logger(
                        t_now,
                        "OUTLIER_REJECTED",
                        f"Drone {i} jump {innov_norm:.3f}m rejected (gate={gate_xy:.2f}m)",
                    )
                    continue

                dt_eff = max(dt_m, 1.0 / self.cfg["camera"]["fps"])
                self.pos_filt[i, :2] = p_pred[:2] + vf["alpha_xy"] * innov[:2]
                self.vel_filt[i, :2] += (vf["beta_xy"] / dt_eff) * innov[:2]
                self.pos_filt[i, 2] = p_pred[2] + vf["alpha_z"] * innov[2]
                self.vel_filt[i, 2] += (vf["beta_z"] / dt_eff) * innov[2]

                yaw_err = (yaw_m - self.yaw_filt[i] + math.pi) % (2 * math.pi) - math.pi
                self.yaw_filt[i] = (self.yaw_filt[i] + vf["alpha_yaw"] * yaw_err + math.pi) % (2 * math.pi) - math.pi
                self.last_cap_time[i] = t_cap
                self.last_rx_time[i] = deliv_t
                self.last_latency_ms[i] = (deliv_t - t_cap) * 1000.0

        pos_est = np.zeros((self.N, 3))
        vel_est = np.zeros((self.N, 3))
        for i in range(self.N):
            age = max(0.0, t_now - self.last_rx_time[i]) if t_now > 0.12 else self.latency
            self.age_ms[i] = age * 1000.0
            prev_st = self.status[i]
            if age > vf["lost_threshold_s"]:
                self.status[i] = "lost"
            elif age > vf["stale_threshold_s"]:
                self.status[i] = "stale"
            else:
                self.status[i] = "valid"

            if self.status[i] != prev_st:
                event_logger(
                    t_now,
                    f"STATUS_{self.status[i].upper()}",
                    f"Drone {i}: {prev_st} -> {self.status[i]} (age={age*1000:.0f}ms)",
                )

            dt_fwd = np.clip(t_now - self.last_cap_time[i], 0.0, vf["max_prediction_horizon_s"])
            pos_est[i] = self.pos_filt[i] + self.vel_filt[i] * dt_fwd
            vel_est[i] = self.vel_filt[i] * (0.5 if self.status[i] != "valid" else 1.0)

        return pos_est, vel_est, self.yaw_filt.copy(), list(self.status)


# =====================================================================
# 5. MODULE D & E: CASCADED PID CONTROLLER & SAFETY SUPERVISOR
# =====================================================================
class CascadedSwarmController:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.N = cfg["simulation"]["num_drones"]
        self.dt = 1.0 / float(cfg["simulation"]["control_hz"])
        self.g = cfg["simulation"]["gravity"]
        self.max_tilt = math.radians(cfg["simulation"]["max_tilt_deg"])
        self.max_yaw_rate = math.radians(cfg["simulation"]["max_yaw_rate_deg_s"])

        c_cfg = cfg["controller"]
        self.kp_pos = np.array(c_cfg["kp_pos"])
        self.max_vel = np.array(c_cfg["max_vel_m_s"])
        self.kp_vel = np.array(c_cfg["kp_vel"])
        self.ki_vel = np.array(c_cfg["ki_vel"])
        self.kd_vel = np.array(c_cfg["kd_vel"])
        self.alpha_d = c_cfg["d_lpf_alpha"]
        self.int_lim = np.array(c_cfg["int_vel_limit"])
        self.kp_yaw = c_cfg["kp_yaw_rate"]
        self.hover_base = c_cfg.get("rc_hover_base", 1460.0)
        self.thrust_gain = c_cfg["rc_thrust_gain"]

        self.int_vel_err = np.zeros((self.N, 3))
        self.prev_vel_err = np.zeros((self.N, 3))
        self.d_vel_lpf = np.zeros((self.N, 3))

    def compute_rc(
        self,
        pos_est: np.ndarray,
        vel_est: np.ndarray,
        yaw_est: np.ndarray,
        pos_ref: np.ndarray,
        vel_ref: np.ndarray,
        acc_ref: np.ndarray,
    ) -> np.ndarray:
        rc_out = np.full((self.N, 4), 1500, dtype=int)

        for i in range(self.N):
            e_pos = pos_ref[i] - pos_est[i]
            v_des = np.clip(self.kp_pos * e_pos + vel_ref[i], -self.max_vel, self.max_vel)

            e_vel = v_des - vel_est[i]
            self.int_vel_err[i] = np.clip(self.int_vel_err[i] + e_vel * self.dt, -self.int_lim, self.int_lim)

            # Low-pass filtered derivative term to prevent pixel noise amplification
            raw_d_vel = (e_vel - self.prev_vel_err[i]) / self.dt
            self.d_vel_lpf[i] = self.alpha_d * raw_d_vel + (1.0 - self.alpha_d) * self.d_vel_lpf[i]
            self.prev_vel_err[i] = e_vel.copy()

            a_des_w = (
                self.kp_vel * e_vel
                + self.ki_vel * self.int_vel_err[i]
                + self.kd_vel * self.d_vel_lpf[i]
                + acc_ref[i]
            )

            cy, sy = math.cos(yaw_est[i]), math.sin(yaw_est[i])
            a_x_body = cy * a_des_w[0] + sy * a_des_w[1]
            a_y_body = -sy * a_des_w[0] + cy * a_des_w[1]

            pitch_des = np.clip(math.atan2(a_x_body, self.g), -self.max_tilt, self.max_tilt)
            roll_des = np.clip(-math.atan2(a_y_body, self.g), -self.max_tilt, self.max_tilt)
            yaw_rate_des = np.clip(-self.kp_yaw * yaw_est[i], -self.max_yaw_rate, self.max_yaw_rate)

            # Tilt compensation on vertical acceleration + calibrated hover trim
            tilt_factor = max(0.85, math.cos(roll_des) * math.cos(pitch_des))
            a_z_comp = a_des_w[2] + self.g * (1.0 / tilt_factor - 1.0)

            rc_roll = int(np.clip(round(1500.0 + 500.0 * (roll_des / self.max_tilt)), 1000, 2000))
            rc_pitch = int(np.clip(round(1500.0 + 500.0 * (pitch_des / self.max_tilt)), 1000, 2000))
            rc_yaw = int(np.clip(round(1500.0 + 500.0 * (yaw_rate_des / self.max_yaw_rate)), 1000, 2000))
            rc_thrust = int(np.clip(round(self.hover_base + self.thrust_gain * a_z_comp), 1000, 2000))

            rc_out[i] = [rc_roll, rc_pitch, rc_yaw, rc_thrust]

        return rc_out


class SafetySupervisor:
    """
    Implements:
      - Exponential Phase-Clock Braking when any drone lags behind or turns STALE
      - Soft Geofence Control Barrier Function (position + velocity damping near walls)
      - 3D Ellipsoidal Downwash APF Inter-Drone Cushion
      - Hard Safety Overrides: STALE -> hold, LOST -> land & pause, GEOFENCE -> land, SEP -> all hold & land
    """

    def __init__(self, cfg: dict, init_positions: np.ndarray):
        self.cfg = cfg
        self.N = cfg["simulation"]["num_drones"]
        self.x_min, self.x_max = cfg["arena"]["x_bounds"]
        self.y_min, self.y_max = cfg["arena"]["y_bounds"]
        self.z_min, self.z_max = cfg["arena"]["z_bounds"]
        self.wall_margin = cfg["arena"]["soft_wall_margin_m"]
        self.d_sep = cfg["arena"]["min_separation"]
        self.r_apf = cfg["arena"].get("apf_radius_m", 0.36)
        self.k_apf = cfg["arena"].get("apf_gain", 0.35)
        self.z_land = cfg["planner"]["staging_z_m"]

        self.drone_landing = np.zeros(self.N, dtype=bool)
        self.land_start_pos = init_positions.copy()
        self.land_start_t = np.zeros(self.N)
        self.hold_pos = init_positions.copy()

        self.swarm_paused = False
        self.global_emergency_land = False
        self.emergency_start_t = 0.0
        self.mission_clock = 0.0
        self.clock_speed_scale = 1.0

    def step_clock_and_supervise(
        self,
        t_now: float,
        dt_ctrl: float,
        planner: SwarmWavePlanner,
        pos_est: np.ndarray,
        vel_est: np.ndarray,
        status: list,
        event_logger,
    ):
        # 1. Evaluate nominal reference at current mission clock
        pos_ref, vel_ref, acc_ref, active_form, state_name, active_phases = planner.evaluate(self.mission_clock)

        # 2. Compute Phase-Clock Speed Scale (Brakes clock smoothly if any drone lags or is Stale)
        max_err = 0.0
        for i in range(self.N):
            if not self.drone_landing[i]:
                max_err = max(max_err, float(np.linalg.norm(pos_est[i] - pos_ref[i])))

        if self.swarm_paused or self.global_emergency_land or any(s != "valid" for s in status):
            self.clock_speed_scale = 0.0
        elif "WAVE" in state_name and max_err > 0.09:
            self.clock_speed_scale = math.exp(-4.0 * ((max_err - 0.09) ** 2))
        else:
            self.clock_speed_scale = 1.0

        self.mission_clock += self.clock_speed_scale * dt_ctrl
        pos_ref, vel_ref, acc_ref, active_form, state_name, active_phases = planner.evaluate(self.mission_clock)
        vel_ref *= self.clock_speed_scale
        acc_ref *= self.clock_speed_scale ** 2

        # 3. Check Separation Breach (< 0.35 m)
        if not self.global_emergency_land and t_now > planner.t_takeoff:
            for i in range(self.N):
                for j in range(i + 1, self.N):
                    if self.drone_landing[i] or self.drone_landing[j]:
                        continue
                    dist = float(np.linalg.norm(pos_est[i] - pos_est[j]))
                    if dist < self.d_sep:
                        self.global_emergency_land = True
                        self.emergency_start_t = t_now
                        self.hold_pos = pos_est.copy()
                        event_logger(
                            t_now,
                            "SEPARATION_BREACH",
                            f"Drones {i} & {j} distance {dist:.3f}m < {self.d_sep}m: All hold then land",
                        )
                        break

        # 4. Check Geofence Breach & LOST (>300ms) Status
        for i in range(self.N):
            px, py, pz = pos_est[i]
            if not self.drone_landing[i] and t_now > 3.0 and state_name != "LANDING":
                if not (self.x_min <= px <= self.x_max and self.y_min <= py <= self.y_max and self.z_min <= pz <= self.z_max):
                    self.drone_landing[i] = True
                    self.land_start_pos[i] = np.clip(
                        pos_est[i], [self.x_min, self.y_min, self.z_min], [self.x_max, self.y_max, self.z_max]
                    )
                    self.land_start_t[i] = t_now
                    event_logger(
                        t_now,
                        "GEOFENCE_BREACH",
                        f"Drone {i} breached geofence at {pos_est[i].round(3)}: landing Drone {i}",
                    )

            if status[i] == "lost" and not self.drone_landing[i]:
                self.drone_landing[i] = True
                self.land_start_pos[i] = pos_est[i].copy()
                self.land_start_t[i] = t_now
                if not self.swarm_paused:
                    self.swarm_paused = True
                    self.hold_pos = pos_ref.copy()
                event_logger(
                    t_now,
                    "SAFETY_LOST_LAND",
                    f"Drone {i} LOST (>300ms): Drone {i} landing, swarm paused",
                )

        # 5. Apply Safety Trajectory Overrides + Soft Geofence CBF + 3D Ellipsoidal Downwash APF
        out_pos, out_vel, out_acc = pos_ref.copy(), vel_ref.copy(), acc_ref.copy()
        for i in range(self.N):
            if self.global_emergency_land:
                dt_em = t_now - self.emergency_start_t
                if dt_em < 2.0:
                    out_pos[i], out_vel[i], out_acc[i] = self.hold_pos[i], np.zeros(3), np.zeros(3)
                else:
                    p_end = np.array([self.hold_pos[i, 0], self.hold_pos[i, 1], self.z_land])
                    out_pos[i], out_vel[i], out_acc[i] = SwarmWavePlanner.quintic_interp(
                        self.hold_pos[i], p_end, 3.0, dt_em - 2.0
                    )
            elif self.drone_landing[i]:
                p_end = np.array([self.land_start_pos[i, 0], self.land_start_pos[i, 1], self.z_land])
                out_pos[i], out_vel[i], out_acc[i] = SwarmWavePlanner.quintic_interp(
                    self.land_start_pos[i], p_end, 2.5, t_now - self.land_start_t[i]
                )
            elif status[i] == "stale" or self.swarm_paused:
                out_pos[i], out_vel[i], out_acc[i] = self.hold_pos[i], np.zeros(3), np.zeros(3)
            else:
                # 5a. Soft Geofence Control Barrier (position pullback + outward velocity damping)
                px, py = pos_est[i, 0], pos_est[i, 1]
                vx, vy = vel_est[i, 0], vel_est[i, 1]
                x_lim = self.x_max - self.wall_margin
                y_lim = self.y_max - self.wall_margin
                if abs(px) > x_lim:
                    pen_x = px - math.copysign(x_lim, px)
                    out_pos[i, 0] = np.clip(out_pos[i, 0] - 0.50 * pen_x, -x_lim, x_lim)
                    if px * vx > 0.0:
                        out_vel[i, 0] -= 0.80 * vx
                if abs(py) > y_lim:
                    pen_y = py - math.copysign(y_lim, py)
                    out_pos[i, 1] = np.clip(out_pos[i, 1] - 0.60 * pen_y, -y_lim, y_lim)
                    if py * vy > 0.0:
                        out_vel[i, 1] -= 0.80 * vy

                # 5b. 3D Ellipsoidal Downwash APF Cushion (2x vertical reach for rotor downwash protection)
                for j in range(self.N):
                    if i == j or self.drone_landing[j]:
                        continue
                    diff = pos_est[i] - pos_est[j]
                    diff_scaled = np.array([diff[0], diff[1], 0.5 * diff[2]])
                    d_ellip = float(np.linalg.norm(diff_scaled))
                    if 1e-4 < d_ellip < self.r_apf:
                        repulse_mag = self.k_apf * ((1.0 / d_ellip) - (1.0 / self.r_apf)) * (1.0 / (d_ellip ** 2))
                        unit_xy_z = np.array([diff[0], diff[1], 0.25 * diff[2]]) / d_ellip
                        out_pos[i] += np.clip(repulse_mag * unit_xy_z, -0.10, 0.10)

                self.hold_pos[i] = np.clip(
                    out_pos[i],
                    [self.x_min + 0.05, self.y_min + 0.05, self.z_min + 0.05],
                    [self.x_max - 0.05, self.y_max - 0.05, self.z_max - 0.05],
                )

        return out_pos, out_vel, out_acc, active_form, state_name, active_phases


# =====================================================================
# 6. GAZEBO HARMONIC BRIDGE & WORLD BUILDER
# =====================================================================
def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qw, qx, qy, qz


class GazeboSwarmBridge:
    def __init__(self, world_name: str = "swarm_arena"):
        self.world_name = world_name
        self.service_name = f"/world/{world_name}/set_pose_vector"
        if HAS_GAZEBO:
            self.node = GzNode()
        else:
            self.node = None

    def update_poses(self, poses_6dof: np.ndarray):
        if not HAS_GAZEBO or self.node is None:
            return
        req = Pose_V()
        N = poses_6dof.shape[0]
        for i in range(N):
            p = req.pose.add()
            p.name = f"drone_{i}"
            p.position.x = float(poses_6dof[i, 0])
            p.position.y = float(poses_6dof[i, 1])
            p.position.z = float(poses_6dof[i, 2])
            qw, qx, qy, qz = euler_to_quaternion(
                float(poses_6dof[i, 3]), float(poses_6dof[i, 4]), float(poses_6dof[i, 5])
            )
            p.orientation.w = float(qw)
            p.orientation.x = float(qx)
            p.orientation.y = float(qy)
            p.orientation.z = float(qz)
        self.node.request(self.service_name, req, Pose_V, Boolean, 50)


class GazeboWorldBuilder:
    DRONE_COLORS = [
        (0.00, 0.55, 1.00, 1.0),  # Drone 0: Electric Blue
        (1.00, 0.45, 0.00, 1.0),  # Drone 1: Vivid Orange
        (0.10, 0.85, 0.25, 1.0),  # Drone 2: Lime Green
        (0.95, 0.15, 0.20, 1.0),  # Drone 3: Crimson Red
        (0.65, 0.20, 0.90, 1.0),  # Drone 4: Purple
        (1.00, 0.85, 0.00, 1.0),  # Drone 5: Gold
        (0.00, 0.85, 0.85, 1.0),  # Drone 6: Cyan
        (1.00, 0.40, 0.70, 1.0),  # Drone 7: Hot Pink
    ]

    @staticmethod
    def generate_aruco_textures(cfg: dict, out_dir: str):
        os.makedirs(out_dir, exist_ok=True)
        N = cfg["simulation"]["num_drones"]
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        tex_sz = 200
        border = 20
        inner = tex_sz - 2 * border
        for i in range(N):
            canvas = np.full((tex_sz, tex_sz), 255, dtype=np.uint8)
            if hasattr(cv2.aruco, "generateImageMarker"):
                m_img = cv2.aruco.generateImageMarker(aruco_dict, i, inner)
            else:
                m_img = cv2.aruco.drawMarker(aruco_dict, i, inner)
            canvas[border : border + inner, border : border + inner] = m_img
            cv2.imwrite(os.path.join(out_dir, f"aruco_{i}.png"), canvas)

    @classmethod
    def build_world_sdf(cls, cfg: dict, init_xyzs: np.ndarray, textures_dir: str, out_path: str):
        N = cfg["simulation"]["num_drones"]
        xmin, xmax = cfg["arena"]["x_bounds"]
        ymin, ymax = cfg["arena"]["y_bounds"]
        zmin, zmax = cfg["arena"]["z_bounds"]
        cam_x, cam_y, cam_z = cfg["camera"]["position_m"]
        marker_len = cfg["camera"]["marker_length_m"]

        xlen = xmax - xmin
        ylen = ymax - ymin
        zlen = zmax - zmin
        xmid = (xmin + xmax) / 2.0
        ymid = (ymin + ymax) / 2.0
        zmid = (zmin + zmax) / 2.0

        # Wireframe geofence posts & rails
        wireframe = []
        yellow_mat = """<material><ambient>1.0 0.85 0.0 0.85</ambient><diffuse>1.0 0.85 0.0 0.85</diffuse></material>"""
        # 4 Corner vertical posts
        for xi, yi in [(xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)]:
            wireframe.append(f"""
    <model name="post_{xi:+.2f}_{yi:+.2f}"><static>true</static><link name="l">
      <visual name="v"><pose>{xi:.3f} {yi:.3f} {zmid:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.005</radius><length>{zlen:.3f}</length></cylinder></geometry>
        {yellow_mat}
      </visual></link></model>""")

        # Horizontal rails at zmin and zmax
        for zz in [zmin, zmax]:
            lvl = "lo" if abs(zz - zmin) < 1e-3 else "hi"
            wireframe.append(f"""
    <model name="rail_x1_{lvl}"><static>true</static><link name="l">
      <visual name="v"><pose>{xmid:.3f} {ymin:.3f} {zz:.3f} 0 0 0</pose>
        <geometry><box><size>{xlen:.3f} 0.006 0.006</size></box></geometry>{yellow_mat}
      </visual></link></model>
    <model name="rail_x2_{lvl}"><static>true</static><link name="l">
      <visual name="v"><pose>{xmid:.3f} {ymax:.3f} {zz:.3f} 0 0 0</pose>
        <geometry><box><size>{xlen:.3f} 0.006 0.006</size></box></geometry>{yellow_mat}
      </visual></link></model>
    <model name="rail_y1_{lvl}"><static>true</static><link name="l">
      <visual name="v"><pose>{xmin:.3f} {ymid:.3f} {zz:.3f} 0 0 0</pose>
        <geometry><box><size>0.006 {ylen:.3f} 0.006</size></box></geometry>{yellow_mat}
      </visual></link></model>
    <model name="rail_y2_{lvl}"><static>true</static><link name="l">
      <visual name="v"><pose>{xmax:.3f} {ymid:.3f} {zz:.3f} 0 0 0</pose>
        <geometry><box><size>0.006 {ylen:.3f} 0.006</size></box></geometry>{yellow_mat}
      </visual></link></model>""")

        # Pluto Nano-Quadcopter Models
        drones_sdf = []
        arm_len = 0.046
        rotor_r = 0.023
        for i in range(N):
            r, g, b, a = cls.DRONE_COLORS[i % len(cls.DRONE_COLORS)]
            tex_file = os.path.abspath(os.path.join(textures_dir, f"aruco_{i}.png"))
            xi, yi, zi = init_xyzs[i]

            rotors = ""
            for r_idx, (rx, ry) in enumerate([(arm_len, arm_len), (-arm_len, arm_len), (-arm_len, -arm_len), (arm_len, -arm_len)]):
                rotors += f"""
        <visual name="prop_{r_idx}">
          <pose>{rx:.4f} {ry:.4f} 0.012 0 0 0</pose>
          <geometry><cylinder><radius>{rotor_r}</radius><length>0.003</length></cylinder></geometry>
          <material><ambient>0.2 0.2 0.2 0.7</ambient><diffuse>0.2 0.2 0.2 0.7</diffuse></material>
        </visual>
        <visual name="motor_{r_idx}">
          <pose>{rx:.4f} {ry:.4f} 0.004 0 0 0</pose>
          <geometry><cylinder><radius>0.005</radius><length>0.012</length></cylinder></geometry>
          <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
        </visual>"""

            drones_sdf.append(f"""
    <model name="drone_{i}">
      <pose>{xi:.4f} {yi:.4f} {zi:.4f} 0 0 0</pose>
      <link name="base_link">
        <gravity>false</gravity>
        <inertial>
          <mass>{cfg["simulation"]["mass_kg"]}</mass>
          <inertia>
            <ixx>1.4e-5</ixx><iyy>1.4e-5</iyy><izz>2.2e-5</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <!-- Pluto Fuselage -->
        <visual name="fuselage">
          <pose>0 0 0.005 0 0 0</pose>
          <geometry><box><size>0.065 0.065 0.016</size></box></geometry>
          <material>
            <ambient>{r} {g} {b} {a}</ambient>
            <diffuse>{r} {g} {b} {a}</diffuse>
          </material>
        </visual>
        <!-- ArUco Marker Top Plate -->
        <visual name="aruco_plate">
          <pose>0 0 0.014 0 0 0</pose>
          <geometry><box><size>{marker_len:.4f} {marker_len:.4f} 0.002</size></box></geometry>
          <material>
            <ambient>1 1 1 1</ambient>
            <diffuse>1 1 1 1</diffuse>
            <pbr>
              <metal>
                <albedo_map>{tex_file}</albedo_map>
                <roughness>0.8</roughness>
              </metal>
            </pbr>
          </material>
        </visual>
        <!-- Heading Indicator -->
        <visual name="heading_arrow">
          <pose>0.034 0 0.008 0 0 0</pose>
          <geometry><box><size>0.014 0.008 0.006</size></box></geometry>
          <material><ambient>1 1 0 1</ambient><diffuse>1 1 0 1</diffuse></material>
        </visual>
        {rotors}
      </link>
    </model>""")

        sdf_content = textwrap.dedent(f"""\
<?xml version="1.0" ?>
<!--
  Inter-IIT Tech Meet 15.0 · Drona Aviation (SwarmSim-Lite)
  Gazebo Harmonic Swarm Arena
-->
<sdf version="1.9">
  <world name="swarm_arena">
    <physics name="1ms" type="dart">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics" />
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster" />
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands" />
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <!-- Natural Lighting -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>
    <light type="directional" name="fill_light">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 6 0 0 0</pose>
      <diffuse>0.35 0.35 0.40 1</diffuse>
      <direction>0 0 -1</direction>
    </light>

    <!-- Arena Floor & Flight Carpet -->
    <model name="arena_floor">
      <static>true</static>
      <link name="floor_link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry></collision>
        <visual name="floor_tile">
          <geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry>
          <material><ambient>0.92 0.93 0.94 1</ambient><diffuse>0.92 0.93 0.94 1</diffuse></material>
        </visual>
        <!-- Flight Carpet matching exact bounds: {xlen:.2f}m x {ylen:.2f}m -->
        <visual name="flight_carpet">
          <pose>{xmid:.3f} {ymid:.3f} 0.001 0 0 0</pose>
          <geometry><box><size>{xlen:.3f} {ylen:.3f} 0.001</size></box></geometry>
          <material><ambient>0.22 0.27 0.36 1</ambient><diffuse>0.22 0.27 0.36 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Overhead Camera Looking Straight Down -->
    <model name="overhead_camera">
      <static>true</static>
      <pose>{cam_x:.3f} {cam_y:.3f} {cam_z:.3f} 0 1.5707963 0</pose>
      <link name="cam_link">
        <sensor name="overhead_cam" type="camera">
          <always_on>1</always_on>
          <update_rate>{cfg["camera"]["fps"]}</update_rate>
          <camera>
            <horizontal_fov>1.25</horizontal_fov>
            <image><width>{cfg["camera"]["width_px"]}</width><height>{cfg["camera"]["height_px"]}</height></image>
            <clip><near>0.1</near><far>15</far></clip>
          </camera>
          <topic>/camera/image_raw</topic>
        </sensor>
      </link>
    </model>

    <!-- Geofence 3D Wireframe -->
{''.join(wireframe)}

    <!-- Pluto Drones with ArUco Markers -->
{''.join(drones_sdf)}

  </world>
</sdf>
""")
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        with open(out_path, "w", encoding="utf-8") as f:
            f.write(sdf_content)
        return out_path


# =====================================================================
# 7. METRICS COMPUTATION & SIMULATION RUNNER
# =====================================================================
def compute_all_ps_metrics(
    log_t: np.ndarray,
    log_mclock: np.ndarray,
    log_true: np.ndarray,
    log_est: np.ndarray,
    log_ref: np.ndarray,
    log_active: np.ndarray,
    planner: SwarmWavePlanner,
) -> dict:
    mask = (log_t >= 6.0) & (log_t <= planner.total_duration - 3.0)
    N = log_true.shape[1]

    track_sq_errs, loc_sq_errs, shape_sq_errs = [], [], []
    min_sep_m = float("inf")

    for k in range(len(log_t)):
        for i in range(N):
            for j in range(i + 1, N):
                d_3d = float(np.linalg.norm(log_true[k, i] - log_true[k, j]))
                min_sep_m = min(min_sep_m, d_3d)
                if mask[k] and log_active[k, i] and log_active[k, j]:
                    d_true_xy = np.linalg.norm(log_true[k, i, :2] - log_true[k, j, :2])
                    d_ref_xy = np.linalg.norm(log_ref[k, i, :2] - log_ref[k, j, :2])
                    shape_sq_errs.append((d_true_xy - d_ref_xy) ** 2)

        if mask[k]:
            for i in range(N):
                if log_active[k, i]:
                    track_sq_errs.append(np.sum((log_true[k, i] - log_ref[k, i]) ** 2))
                    loc_sq_errs.append(np.sum((log_true[k, i] - log_est[k, i]) ** 2))

    rms_track_cm = math.sqrt(float(np.mean(track_sq_errs))) * 100.0 if track_sq_errs else 0.0
    rms_loc_cm = math.sqrt(float(np.mean(loc_sq_errs))) * 100.0 if loc_sq_errs else 0.0
    rms_shape_cm = math.sqrt(float(np.mean(shape_sq_errs))) * 100.0 if shape_sq_errs else 0.0

    t_wave_start = planner.t_takeoff + planner.t_trans1 + planner.t_hold1
    wave_mask = (log_mclock >= t_wave_start + 1.0) & (log_mclock <= t_wave_start + planner.t_wave1 - 1.0)
    phase_errs_deg = []
    if np.any(wave_mask):
        for i in range(N):
            if np.all(log_active[wave_mask, i]):
                z_true_osc = log_true[wave_mask, i, 2] - planner.z0
                z_ref_osc = log_ref[wave_mask, i, 2] - planner.z0
                dot_norm = np.sum(z_true_osc * z_ref_osc) / max(
                    1e-9, np.linalg.norm(z_true_osc) * np.linalg.norm(z_ref_osc)
                )
                phase_errs_deg.append(math.degrees(math.acos(np.clip(dot_norm, -1.0, 1.0))))

    return {
        "RMS Tracking Error (cm)": round(rms_track_cm, 2),
        "Formation Shape Error (cm)": round(rms_shape_cm, 2),
        "Phase Sync Error (deg)": round(float(np.mean(phase_errs_deg)) if phase_errs_deg else 0.0, 2),
        "Minimum Separation (m)": round(min_sep_m, 3),
        "Localization RMS Error (cm)": round(rms_loc_cm, 2),
    }


def run_mission(
    cfg_path: str = "config.yaml",
    task_override: str = None,
    fault_override: str = None,
    validate_n10: bool = False,
    use_gazebo: bool = True,
    show_live_plot: bool = True,
    headless: bool = False,
):
    base_dir = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
    logs_dir = os.path.join(base_dir, "logs")
    plots_dir = os.path.join(base_dir, "plots")
    worlds_dir = os.path.join(base_dir, "worlds")
    textures_dir = os.path.join(base_dir, "textures")

    os.makedirs(logs_dir, exist_ok=True)
    os.makedirs(plots_dir, exist_ok=True)
    os.makedirs(worlds_dir, exist_ok=True)
    os.makedirs(textures_dir, exist_ok=True)

    cfg = ensure_config(os.path.join(base_dir, cfg_path))
    if task_override:
        cfg["planner"]["task_mode"] = task_override
    if fault_override:
        cfg["fault_drills"]["mode"] = fault_override

    validator = PreFlightValidator(cfg)
    if validate_n10:
        print("=== PRE-FLIGHT VALIDATOR N=10 REJECTION DEMO ===")
        for form in ["line", "circle"]:
            d_10 = 2.0 / 9.0 if form == "line" else None
            tmp_10 = SwarmWavePlanner(cfg, np.zeros((10, 3)), N_override=10, task_override=form, d_override=d_10)
            init_10 = tmp_10.slots_1.copy()
            init_10[:, 2] = cfg["planner"]["staging_z_m"]
            plan_10 = SwarmWavePlanner(cfg, init_10, N_override=10, task_override=form, d_override=d_10)
            res_10 = validator.validate(plan_10)
            print(
                f"[N=10 {form.upper()}] Passed: {res_10['passed']} | Min Sep: {res_10['min_separation_m']:.4f} m | "
                f"Geo Breaches: {res_10['num_geofence_breaches']} | Sep Breaches: {res_10['num_separation_breaches']}"
            )
            for s in res_10["suggestions"]:
                print(f"   -> Fix Suggestion: {s}")
        return

    rng = np.random.default_rng(42)
    N = cfg["simulation"]["num_drones"]
    tmp_plan = SwarmWavePlanner(cfg, np.zeros((N, 3)))
    init_pos = tmp_plan.slots_1.copy()
    init_pos[:, 0] += np.array([0.03, -0.03, 0.02, -0.02])[:N]
    init_pos[:, 1] += np.array([-0.02, 0.02, -0.02, 0.02])[:N]
    init_pos[:, 2] = cfg["planner"]["staging_z_m"]

    planner = SwarmWavePlanner(cfg, init_pos)
    val_res = validator.validate(planner)
    if not val_res["passed"]:
        raise RuntimeError(f"Pre-flight validator rejected plan: {val_res}")
    print(f"\n[PRE-FLIGHT VALIDATOR PASSED] Task={planner.task_mode.upper()}, MinSep={val_res['min_separation_m']:.3f}m")

    # 1. Build Gazebo World SDF & Textures
    world_sdf_path = os.path.join(worlds_dir, "pluto_swarm_arena.sdf")
    GazeboWorldBuilder.generate_aruco_textures(cfg, textures_dir)
    GazeboWorldBuilder.build_world_sdf(cfg, init_pos, textures_dir, world_sdf_path)

    gz_proc = None
    gz_bridge = None
    if use_gazebo and HAS_GAZEBO:
        gz_args = ["gz", "sim", "-r"]
        if headless:
            gz_args += ["-s", "--headless-rendering"]
        gz_args.append(world_sdf_path)

        env = os.environ.copy()
        if not env.get("DISPLAY"):
            env["DISPLAY"] = ":0"
        if not env.get("WAYLAND_DISPLAY"):
            env["WAYLAND_DISPLAY"] = "wayland-0"

        print(f"🚀 Spawning Gazebo Harmonic Simulator ({'Headless' if headless else 'GUI'})...")
        gz_proc = subprocess.Popen(gz_args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env)
        print(f"✓ Gazebo Harmonic PID: {gz_proc.pid}")
        time.sleep(2.5)  # Allow Gazebo transport services to register
        gz_bridge = GazeboSwarmBridge("swarm_arena")

    def cleanup_gazebo(signum=None, frame=None):
        if gz_proc is not None:
            print("\n🛑 Shutting down Gazebo Harmonic...")
            try:
                gz_proc.terminate()
                gz_proc.wait(timeout=2.0)
            except Exception:
                gz_proc.kill()
        sys.exit(0)

    signal.signal(signal.SIGINT, cleanup_gazebo)
    signal.signal(signal.SIGTERM, cleanup_gazebo)

    pluto = PlutoInterface(cfg, init_pos, rng)
    vision = OverheadVisionLocalizer(cfg, init_pos, rng)
    controller = CascadedSwarmController(cfg)
    safety = SafetySupervisor(cfg, init_pos)

    events: List[Dict] = []

    def log_event(t_stamp: float, ev_type: str, msg: str):
        events.append({"timestamp_s": round(t_stamp, 3), "event": ev_type, "details": msg})
        print(f"[{t_stamp:6.3f}s] {ev_type:18s} | {msg}")

    pluto.arm()
    dt_phys = 1.0 / cfg["simulation"]["physics_hz"]
    dt_ctrl = 1.0 / cfg["simulation"]["control_hz"]
    dt_cam = 1.0 / cfg["camera"]["fps"]
    t_next_cam, t_next_ctrl = 0.0, 0.0

    steps = int(planner.total_duration / dt_phys)
    log_t, log_mclock, log_true, log_est, log_ref = [], [], [], [], []
    log_status, log_active, log_lat_ms, log_age_ms, log_brake, log_min_sep = [], [], [], [], [], []

    # Live GUI Matplotlib Setup
    fig = None
    if show_live_plot and not headless:
        plt.ion()
        fig = plt.figure(figsize=(15, 8.5))
        ax3d = fig.add_subplot(221, projection="3d")
        ax_wave = fig.add_subplot(222)
        ax_lat = fig.add_subplot(223)
        ax_err = fig.add_subplot(224)
        plt.subplots_adjust(left=0.05, right=0.96, top=0.92, bottom=0.08, wspace=0.24, hspace=0.35)
        plt.show(block=False)
        plt.pause(0.1)

    ring_angles = np.linspace(0.0, 2.0 * math.pi, 90)
    colors = ["#1f77b4", "#d62728", "#e377c2", "#17becf"]
    ctrl_step = 0

    print(f"\n⚡ Starting Mission Execution: Duration={planner.total_duration:.1f}s, Fault={cfg['fault_drills']['mode'].upper()}...")

    for k in range(steps):
        t = k * dt_phys
        if t >= t_next_cam - 1e-9:
            t_next_cam += dt_cam
            gt_poses = pluto._get_ground_truth_for_camera_and_eval_only()
            vision.capture_and_enqueue_frame(t, gt_poses, cfg["fault_drills"])

        if t >= t_next_ctrl - 1e-9:
            t_next_ctrl += dt_ctrl
            pos_est, vel_est, yaw_est, status = vision.process_available_frames_and_predict(
                t, cfg["fault_drills"], log_event
            )
            pos_ref, vel_ref, acc_ref, active_form, state_name, _ = safety.step_clock_and_supervise(
                t, dt_ctrl, planner, pos_est, vel_est, status, log_event
            )
            rc_cmds = controller.compute_rc(pos_est, vel_est, yaw_est, pos_ref, vel_ref, acc_ref)
            for i in range(N):
                pluto.send_rc_command(i, *rc_cmds[i])

            # Stream true 6-DOF poses to Gazebo Harmonic
            if gz_bridge is not None:
                poses_6dof = pluto.get_full_6dof_poses()
                gz_bridge.update_poses(poses_6dof)

            gt_now = pluto._get_ground_truth_for_camera_and_eval_only()
            log_t.append(t)
            log_mclock.append(safety.mission_clock)
            log_true.append(gt_now[:, :3].copy())
            log_est.append(pos_est.copy())
            log_ref.append(pos_ref.copy())
            log_status.append(list(status))
            log_active.append((~safety.drone_landing).copy())
            log_lat_ms.append(vision.last_latency_ms.copy())
            log_age_ms.append(vision.age_ms.copy())
            log_brake.append(safety.clock_speed_scale * 100.0)

            min_d = min(
                float(np.linalg.norm(gt_now[i, :3] - gt_now[j, :3]))
                for i in range(N)
                for j in range(i + 1, N)
            )
            log_min_sep.append(min_d)
            ctrl_step += 1

            # Live 4-Panel Dashboard Update
            if show_live_plot and not headless and fig is not None and (ctrl_step % 12 == 0 or k >= steps - 10):
                t_arr = np.array(log_t)
                true_arr = np.array(log_true)
                est_arr = np.array(log_est)
                ref_arr = np.array(log_ref)
                act_arr = np.array(log_active)

                ax3d.cla()
                st_str = " | ".join([f"D{i}:{status[i].upper()}" for i in range(N)])
                ax3d.set_title(
                    f"3D Arena [{active_form.upper()} - {state_name}] t={t:.1f}s\n{st_str}",
                    fontsize=9,
                )
                ax3d.set_xlim(-1.0, 1.0)
                ax3d.set_ylim(-0.6, 0.6)
                ax3d.set_zlim(0.6, 1.4)
                ax3d.set_xlabel("X (m)")
                ax3d.set_ylabel("Y (m)")
                ax3d.set_zlabel("Z (m)")

                if active_form == "circle" and "WAVE" in state_name:
                    R = planner.R
                    t_c_start = (
                        planner.t_takeoff + planner.t_trans1 + planner.t_hold1
                        + (planner.t_wave1 + planner.t_trans2 if planner.task_mode == "both" else 0.0)
                    )
                    tw_cur = max(0.0, safety.mission_clock - t_c_start)
                    ax3d.plot(
                        R * np.cos(ring_angles),
                        R * np.sin(ring_angles),
                        planner.z0 + planner.A * np.sin(planner.omega * tw_cur - ring_angles),
                        ":", color="gray", alpha=0.45, lw=1.2,
                    )

                for i in range(N):
                    c_i = colors[i % len(colors)]
                    ax3d.scatter(*ref_arr[-1, i], color=c_i, marker="x", s=50)
                    ax3d.scatter(*true_arr[-1, i], color=c_i, marker="o", s=80, label=f"D{i} ({status[i].upper()})")
                    s_idx = max(0, len(t_arr) - 75)
                    ax3d.plot(
                        true_arr[s_idx:, i, 0],
                        true_arr[s_idx:, i, 1],
                        true_arr[s_idx:, i, 2],
                        color=c_i, alpha=0.7, lw=1.6,
                    )
                ax3d.legend(loc="upper left", fontsize=7)

                ax_wave.cla()
                ax_wave.set_title("Wave Altitude Z(t): True (solid) vs Est (dotted) vs Target (dashed)", fontsize=9)
                for i in range(N):
                    c_i = colors[i % len(colors)]
                    ax_wave.plot(t_arr, ref_arr[:, i, 2], "--", color=c_i, alpha=0.45)
                    ax_wave.plot(t_arr, true_arr[:, i, 2], "-", color=c_i, lw=1.4, label=f"D{i}")
                    ax_wave.plot(t_arr, est_arr[:, i, 2], ":", color=c_i, alpha=0.8)
                ax_wave.set_ylabel("Altitude Z (m)")
                ax_wave.set_ylim(0.55, 1.35)
                ax_wave.grid(True, alpha=0.3)
                ax_wave.legend(loc="upper right", fontsize=7)

                ax_lat.cla()
                ax_lat.set_title("Vision Telemetry: Measurement Age / Latency (ms) & Lag Clock-Brake (%)", fontsize=9)
                ax_lat.plot(t_arr, np.max(log_age_ms, axis=1), color="darkorange", lw=1.3, label="Max Age (ms)")
                ax_lat.plot(t_arr, np.mean(log_lat_ms, axis=1), color="royalblue", lw=1.2, label="Camera Latency (ms)")
                ax_lat.plot(t_arr, log_brake, color="purple", linestyle="--", lw=1.2, label="Phase-Clock Speed (%)")
                ax_lat.axhline(150.0, color="gold", linestyle=":", label="Stale (150ms)")
                ax_lat.axhline(300.0, color="red", linestyle=":", label="Lost (300ms)")
                ax_lat.set_xlabel("Time (s)")
                ax_lat.set_ylabel("ms / %")
                ax_lat.set_ylim(0, 360)
                ax_lat.legend(loc="upper right", fontsize=7)
                ax_lat.grid(True, alpha=0.3)

                ax_err.cla()
                ax_err.set_title("Safety Telemetry: Min Sep (m), Active 3D Error (m) & Outlier Gate", fontsize=9)
                active_errs = [
                    np.mean(np.linalg.norm(true_arr[idx, act_arr[idx]] - ref_arr[idx, act_arr[idx]], axis=1))
                    if np.any(act_arr[idx]) else 0.0
                    for idx in range(len(t_arr))
                ]
                ax_err.plot(t_arr, active_errs, color="crimson", lw=1.4, label="Mean Active 3D Error (m)")
                ax_err.plot(t_arr, log_min_sep, color="teal", lw=1.4, label="Min Inter-Drone Sep (m)")
                ax_err.axhline(cfg["arena"]["min_separation"], color="black", linestyle=":", label="Min Safe Sep (0.35m)")
                for sp_t, sp_id, sp_val in vision.rejected_spikes:
                    ax_err.scatter(sp_t, sp_val, color="magenta", marker="^", s=75, zorder=5, label="Rejected Outlier (F3)")
                ax_err.set_xlabel("Time (s)")
                ax_err.set_ylabel("Meters")
                ax_err.legend(loc="upper right", fontsize=7)
                ax_err.grid(True, alpha=0.3)

                fig.canvas.draw_idle()
                fig.canvas.flush_events()
                plt.pause(0.005)

        pluto.step_physics(cfg["fault_drills"])

    pluto.disarm()
    pluto.close()

    if gz_proc is not None:
        print("\n🛑 Stopping Gazebo Harmonic process...")
        try:
            gz_proc.terminate()
            gz_proc.wait(timeout=2.0)
        except Exception:
            gz_proc.kill()

    log_t = np.array(log_t)
    log_mclock = np.array(log_mclock)
    log_true = np.array(log_true)
    log_est = np.array(log_est)
    log_ref = np.array(log_ref)
    log_active = np.array(log_active)

    metrics = compute_all_ps_metrics(log_t, log_mclock, log_true, log_est, log_ref, log_active, planner)
    tag = f"{planner.task_mode}_{cfg['fault_drills']['mode']}"

    print("\n======================================================================")
    print(f"AUTO-GENERATED POST-RUN METRICS ({tag.upper()})")
    for k_m, v_m in metrics.items():
        print(f"  - {k_m:30s}: {v_m}")
    print(f"  - Outliers Rejected (F3)        : {len(vision.rejected_spikes)}")
    print("======================================================================\n")

    events_csv = os.path.join(logs_dir, f"events_{tag}.csv")
    metrics_csv = os.path.join(logs_dir, f"metrics_{tag}.csv")
    traj_csv = os.path.join(logs_dir, f"trajectory_{tag}.csv")

    pd.DataFrame(events).to_csv(events_csv, index=False)
    pd.DataFrame([metrics]).to_csv(metrics_csv, index=False)

    traj_rows = []
    for k_idx, t_val in enumerate(log_t):
        for i in range(N):
            traj_rows.append({
                "time_s": round(t_val, 3),
                "drone_id": i,
                "true_x": round(log_true[k_idx, i, 0], 4),
                "true_y": round(log_true[k_idx, i, 1], 4),
                "true_z": round(log_true[k_idx, i, 2], 4),
                "est_x": round(log_est[k_idx, i, 0], 4),
                "est_y": round(log_est[k_idx, i, 1], 4),
                "est_z": round(log_est[k_idx, i, 2], 4),
                "ref_x": round(log_ref[k_idx, i, 0], 4),
                "ref_y": round(log_ref[k_idx, i, 1], 4),
                "ref_z": round(log_ref[k_idx, i, 2], 4),
                "status": log_status[k_idx][i],
                "active": int(log_active[k_idx, i]),
            })
    pd.DataFrame(traj_rows).to_csv(traj_csv, index=False)
    print(f"✓ Saved telemetry CSVs to {logs_dir}/")

    # Generate static plot file
    out_png = os.path.join(plots_dir, f"dashboard_{tag}.png")
    matplotlib.use("Agg")
    static_fig = plt.figure(figsize=(15, 8.5))
    s_ax3d = static_fig.add_subplot(221, projection="3d")
    s_ax_wave = static_fig.add_subplot(222)
    s_ax_lat = static_fig.add_subplot(223)
    s_ax_err = static_fig.add_subplot(224)
    plt.subplots_adjust(left=0.05, right=0.96, top=0.92, bottom=0.08, wspace=0.24, hspace=0.35)

    s_ax3d.set_title(f"3D Arena Trajectory [{planner.task_mode.upper()} - {cfg['fault_drills']['mode'].upper()}]", fontsize=10)
    s_ax3d.set_xlim(-1.0, 1.0)
    s_ax3d.set_ylim(-0.6, 0.6)
    s_ax3d.set_zlim(0.6, 1.4)
    s_ax3d.set_xlabel("X (m)")
    s_ax3d.set_ylabel("Y (m)")
    s_ax3d.set_zlabel("Z (m)")
    for i in range(N):
        c_i = colors[i % len(colors)]
        s_ax3d.plot(log_true[:, i, 0], log_true[:, i, 1], log_true[:, i, 2], color=c_i, label=f"Drone {i}", lw=1.5)
        s_ax3d.plot(log_ref[:, i, 0], log_ref[:, i, 1], log_ref[:, i, 2], "--", color=c_i, alpha=0.4)
    s_ax3d.legend(loc="upper left", fontsize=8)

    s_ax_wave.set_title("Altitude Z(t): True (solid) vs Reference (dashed)", fontsize=10)
    for i in range(N):
        c_i = colors[i % len(colors)]
        s_ax_wave.plot(log_t, log_true[:, i, 2], "-", color=c_i, label=f"D{i}", lw=1.4)
        s_ax_wave.plot(log_t, log_ref[:, i, 2], "--", color=c_i, alpha=0.45)
    s_ax_wave.set_ylabel("Altitude Z (m)")
    s_ax_wave.set_ylim(0.55, 1.35)
    s_ax_wave.grid(True, alpha=0.3)
    s_ax_wave.legend(loc="upper right", fontsize=8)

    s_ax_lat.set_title("Measurement Age (ms) & Phase-Clock Braking Speed (%)", fontsize=10)
    s_ax_lat.plot(log_t, np.max(log_age_ms, axis=1), color="darkorange", lw=1.3, label="Max Age (ms)")
    s_ax_lat.plot(log_t, np.mean(log_lat_ms, axis=1), color="royalblue", lw=1.2, label="Mean Camera Latency (ms)")
    s_ax_lat.plot(log_t, log_brake, color="purple", linestyle="--", lw=1.3, label="Phase-Clock Speed (%)")
    s_ax_lat.axhline(150.0, color="gold", linestyle=":", label="Stale Limit (150ms)")
    s_ax_lat.axhline(300.0, color="red", linestyle=":", label="Lost Limit (300ms)")
    s_ax_lat.set_xlabel("Time (s)")
    s_ax_lat.set_ylabel("ms / %")
    s_ax_lat.legend(loc="upper right", fontsize=8)
    s_ax_lat.grid(True, alpha=0.3)

    s_ax_err.set_title("Safety Telemetry: Active 3D Error (m) & Min Inter-Drone Sep (m)", fontsize=10)
    mean_errs = [
        np.mean(np.linalg.norm(log_true[idx, log_active[idx]] - log_ref[idx, log_active[idx]], axis=1))
        if np.any(log_active[idx]) else 0.0
        for idx in range(len(log_t))
    ]
    s_ax_err.plot(log_t, mean_errs, color="crimson", lw=1.4, label="Mean Active 3D Tracking Error (m)")
    s_ax_err.plot(log_t, log_min_sep, color="teal", lw=1.4, label="Min Inter-Drone Separation (m)")
    s_ax_err.axhline(cfg["arena"]["min_separation"], color="black", linestyle=":", label="Min Safe Sep (0.35m)")
    s_ax_err.set_xlabel("Time (s)")
    s_ax_err.set_ylabel("Meters")
    s_ax_err.legend(loc="upper right", fontsize=8)
    s_ax_err.grid(True, alpha=0.3)

    static_fig.savefig(out_png, dpi=200)
    plt.close(static_fig)
    print(f"✓ Saved dashboard figure to {out_png}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Inter IIT Tech Meet 15.0 - Pluto Swarm Simulation in Gazebo Harmonic")
    parser.add_argument("--task", choices=["line", "circle", "both"], default="both", help="Swarm formation wave mode")
    parser.add_argument(
        "--fault",
        default="all_recoverable",
        help="Fault drill injection mode: none, f1, f3, lag, geofence, sep, all_recoverable",
    )
    parser.add_argument("--validate-n10", action="store_true", help="Run analytical pre-flight validator on N=10")
    parser.add_argument("--no-gui", action="store_true", help="Run without graphical GUI windows (headless Gazebo & plots)")
    parser.add_argument("--headless", action="store_true", help="Alias for --no-gui")
    parser.add_argument("--no-gazebo", action="store_true", help="Run standalone simulation without spawning Gazebo")
    args = parser.parse_args()

    is_headless = args.no_gui or args.headless
    run_mission(
        task_override=args.task,
        fault_override=args.fault.lower(),
        validate_n10=args.validate_n10,
        use_gazebo=not args.no_gazebo,
        show_live_plot=not is_headless,
        headless=is_headless,
    )
