#!/usr/bin/env python3
"""
gz_swarm_controller.py — Gazebo Harmonic Swarm Controller
Inter-IIT Tech Meet · Drona Aviation (SwarmSim-Lite)

Replaces PyBullet + Matplotlib with Gazebo Harmonic's native Python transport.

Architecture:
  ┌──────────────┐     Twist      ┌──────────────────────┐
  │  This script │ ──────────────▶│ MulticopterVelocity  │
  │  (planner +  │ /drone_i/cmd  │ Control plugin in gz │
  │   PID ctrl)  │◀──────────────│ (motor allocation)   │
  └──────────────┘ Pose_V from   └──────────────────────┘
                   SceneBroadcaster

Usage:
    python3 gz_swarm_controller.py                           # line formation
    python3 gz_swarm_controller.py --formation circle        # circle formation
    python3 gz_swarm_controller.py --formation line --realtime-factor 0.5
"""

import argparse
import math
import os
import sys
import time
import threading
import signal
import yaml
import numpy as np
from scipy.optimize import linear_sum_assignment

# ── Gazebo Harmonic Python bindings ────────────────────────────────────
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V

# ═══════════════════════════════════════════════════════════════════════
# 1.  PLANNER  — ported from SwarmSim-Lite planner.py
# ═══════════════════════════════════════════════════════════════════════

class SwarmWavePlanner:
    """Generates quintic-smooth trajectories for takeoff → formation →
    wave cycles → hold → land, using the exact same math as the
    Matplotlib/PyBullet version."""

    def __init__(self, cfg: dict, init_positions: np.ndarray,
                 formation_override: str = None):
        self.N = cfg["simulation"]["num_drones"]
        self.formation = formation_override or cfg["planner"]["formation"]
        self.d = cfg["planner"]["line_spacing_d_m"]
        self.R = cfg["planner"]["circle_radius_R_m"]
        self.z0 = cfg["planner"]["nominal_z_m"]
        self.z_stage = cfg["planner"]["staging_z_m"]
        self.A = cfg["planner"]["wave_amplitude_m"]
        self.T_wave = cfg["planner"]["wave_period_s"]
        self.omega = 2.0 * math.pi / self.T_wave

        self.t_takeoff = cfg["planner"]["takeoff_duration_s"]
        self.t_trans   = cfg["planner"]["slot_transition_duration_s"]
        self.t_hold1   = cfg["planner"]["hold_pre_wave_s"]
        self.t_wave    = cfg["planner"]["num_wave_cycles"] * self.T_wave
        self.t_hold2   = cfg["planner"]["hold_post_wave_s"]
        self.t_land    = cfg["planner"]["land_duration_s"]
        self.t_ramp    = cfg["planner"]["wave_envelope_ramp_s"]

        self.t1 = self.t_takeoff
        self.t2 = self.t1 + self.t_trans
        self.t3 = self.t2 + self.t_hold1
        self.t4 = self.t3 + self.t_wave
        self.t5 = self.t4 + self.t_hold2
        self.total_duration = self.t5 + self.t_land

        self.raw_slots, self.raw_phases = self._formation_geometry()
        self.init_pos = init_positions.copy()

        # Hungarian slot assignment (minimise total XY travel)
        cost = np.linalg.norm(
            self.init_pos[:, None, :2] - self.raw_slots[None, :, :2], axis=2
        )
        _, col = linear_sum_assignment(cost)
        self.assigned_slots  = self.raw_slots[col]
        self.assigned_phases = self.raw_phases[col]

    # ── formation geometry ──────────────────────────────────────────
    def _formation_geometry(self):
        slots  = np.zeros((self.N, 3))
        phases = np.zeros(self.N)
        if self.formation == "line":
            for i in range(self.N):
                slots[i] = [
                    -0.5 * (self.N - 1) * self.d + i * self.d,
                    0.0,
                    self.z0,
                ]
                phases[i] = i * (math.pi / 2.0)
        elif self.formation == "circle":
            for i in range(self.N):
                theta = 2.0 * math.pi * i / self.N
                slots[i]  = [self.R * math.cos(theta),
                             self.R * math.sin(theta), self.z0]
                phases[i] = theta
        else:
            raise ValueError(f"Unknown formation: {self.formation}")
        return slots, phases

    # ── quintic minimum-jerk interpolation ──────────────────────────
    @staticmethod
    def quintic(p0, p1, T, tau):
        s = np.clip(tau / max(T, 1e-6), 0.0, 1.0)
        poly   = 10*s**3 - 15*s**4 + 6*s**5
        dpoly  = (30*s**2 - 60*s**3 + 30*s**4) / max(T, 1e-6)
        ddpoly = (60*s - 180*s**2 + 120*s**3) / max(T**2, 1e-12)
        delta = np.asarray(p1) - np.asarray(p0)
        return (np.asarray(p0) + delta * poly,
                delta * dpoly,
                delta * ddpoly)

    # ── evaluate reference at mission time t ────────────────────────
    def evaluate(self, t: float):
        pos = np.zeros((self.N, 3))
        vel = np.zeros((self.N, 3))
        acc = np.zeros((self.N, 3))

        for i in range(self.N):
            p_init = self.init_pos[i]
            p_hover = np.array([p_init[0], p_init[1], self.z0])
            p_slot  = self.assigned_slots[i]
            p_land  = np.array([p_slot[0], p_slot[1], self.z_stage])

            if t < self.t1:
                pos[i], vel[i], acc[i] = self.quintic(
                    p_init, p_hover, self.t_takeoff, t)
            elif t < self.t2:
                pos[i], vel[i], acc[i] = self.quintic(
                    p_hover, p_slot, self.t_trans, t - self.t1)
            elif t < self.t3:
                pos[i] = p_slot.copy()
            elif t < self.t4:
                tw = t - self.t3
                # envelope ramp
                env = 1.0
                if tw < self.t_ramp:
                    env, _, _ = self.quintic(0.0, 1.0, self.t_ramp, tw)
                elif tw > self.t_wave - self.t_ramp:
                    env, _, _ = self.quintic(
                        1.0, 0.0, self.t_ramp,
                        tw - (self.t_wave - self.t_ramp))
                arg = self.omega * tw - self.assigned_phases[i]
                pos[i] = [p_slot[0], p_slot[1],
                          self.z0 + float(env) * self.A * math.sin(arg)]
                vel[i] = [0, 0,
                          float(env) * self.A * self.omega * math.cos(arg)]
                acc[i] = [0, 0,
                          -float(env) * self.A * self.omega**2 * math.sin(arg)]
            elif t < self.t5:
                pos[i] = p_slot.copy()
            else:
                pos[i], vel[i], acc[i] = self.quintic(
                    p_slot, p_land, self.t_land, t - self.t5)

        return pos, vel, acc


# ═══════════════════════════════════════════════════════════════════════
# 2.  SAFETY SUPERVISOR  — geofence + separation monitoring
# ═══════════════════════════════════════════════════════════════════════

class SafetySupervisor:
    def __init__(self, cfg):
        arena = cfg["arena"]
        self.x_min, self.x_max = arena["x_bounds"]
        self.y_min, self.y_max = arena["y_bounds"]
        self.z_min, self.z_max = arena["z_bounds"]
        self.d_sep = arena["min_separation"]
        self.N = cfg["simulation"]["num_drones"]

    def check(self, positions: np.ndarray, t: float):
        """Return list of warning strings (empty = all clear)."""
        warnings = []
        for i in range(self.N):
            px, py, pz = positions[i]
            if not (self.x_min <= px <= self.x_max and
                    self.y_min <= py <= self.y_max and
                    0.0 <= pz <= self.z_max + 0.2):
                warnings.append(
                    f"[{t:.2f}s] GEOFENCE drone_{i} at "
                    f"({px:.3f},{py:.3f},{pz:.3f})")
        for i in range(self.N):
            for j in range(i + 1, self.N):
                d = float(np.linalg.norm(positions[i] - positions[j]))
                if d < self.d_sep:
                    warnings.append(
                        f"[{t:.2f}s] SEPARATION drone_{i}-drone_{j} "
                        f"= {d:.3f}m < {self.d_sep}m")
        return warnings


# ═══════════════════════════════════════════════════════════════════════
# 3.  MAIN CONTROLLER — gz.transport13 interface
# ═══════════════════════════════════════════════════════════════════════

class GazeboSwarmController:
    """Subscribes to Gazebo pose broadcasts, runs the planner + PID,
    and publishes Twist velocity commands to each drone."""

    def __init__(self, cfg, formation_override=None):
        self.cfg = cfg
        self.N = cfg["simulation"]["num_drones"]
        self.dt = 1.0 / cfg["simulation"]["control_hz"]
        self.formation = formation_override or cfg["planner"]["formation"]

        # PID gains  (position → velocity)
        ctrl = cfg["controller"]
        self.Kp = np.array(ctrl["kp_pos"])
        self.max_vel = np.array(ctrl["max_vel"])

        # Drone state  (filled by pose callback)
        self.positions  = np.zeros((self.N, 3))
        self.orientations = np.zeros((self.N, 4))  # w, x, y, z
        self.orientations[:, 0] = 1.0
        self.pose_received = np.zeros(self.N, dtype=bool)
        self.pose_lock = threading.Lock()

        # Safety
        self.safety = SafetySupervisor(cfg)

        # Transport
        self.node = Node()
        self.cmd_pubs = []
        self.enable_pubs = []

        # Logging
        self.log_t    = []
        self.log_pos  = []
        self.log_ref  = []

        self.running = True
        self.mission_started = False

    # ── setup gz.transport publishers / subscribers ─────────────────
    def setup_transport(self):
        # Subscribe to dynamic poses  (all models)
        self.node.subscribe(
            Pose_V,
            "/world/swarm_arena/dynamic_pose/info",
            self._on_pose,
        )

        # Per-drone publishers
        for i in range(self.N):
            ns = f"drone_{i}"
            cmd_pub = self.node.advertise(f"/{ns}/cmd_vel", Twist())
            en_pub  = self.node.advertise(f"/{ns}/enable",  Boolean())
            self.cmd_pubs.append(cmd_pub)
            self.enable_pubs.append(en_pub)

    # ── pose callback (runs in transport thread) ───────────────────
    def _on_pose(self, msg: Pose_V):
        with self.pose_lock:
            for pose in msg.pose:
                name = pose.name
                if not name.startswith("drone_"):
                    continue
                try:
                    idx = int(name.split("_")[1])
                except (IndexError, ValueError):
                    continue
                if 0 <= idx < self.N:
                    self.positions[idx] = [
                        pose.position.x,
                        pose.position.y,
                        pose.position.z,
                    ]
                    self.orientations[idx] = [
                        pose.orientation.w,
                        pose.orientation.x,
                        pose.orientation.y,
                        pose.orientation.z,
                    ]
                    self.pose_received[idx] = True

    # ── enable all drones ──────────────────────────────────────────
    def enable_drones(self):
        for i in range(self.N):
            msg = Boolean()
            msg.data = True
            self.enable_pubs[i].publish(msg)

    # ── disable all drones ─────────────────────────────────────────
    def disable_drones(self):
        for i in range(self.N):
            msg = Boolean()
            msg.data = False
            self.enable_pubs[i].publish(msg)

    # ── send velocity command to one drone ─────────────────────────
    def send_velocity(self, drone_idx: int,
                      vx: float, vy: float, vz: float,
                      wz: float = 0.0):
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.linear.z = vz
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = wz
        self.cmd_pubs[drone_idx].publish(msg)

    # ── position PID → velocity command ────────────────────────────
    def position_pid(self, pos_actual: np.ndarray,
                     pos_ref: np.ndarray,
                     vel_ff: np.ndarray) -> np.ndarray:
        """Simple P-controller with feedforward velocity.
        Returns world-frame velocity command."""
        e = pos_ref - pos_actual
        v_cmd = self.Kp * e + vel_ff
        return np.clip(v_cmd, -self.max_vel, self.max_vel)

    # ── wait for Gazebo to start publishing poses ──────────────────
    def wait_for_poses(self, timeout=15.0):
        print("⏳ Waiting for Gazebo pose data...", flush=True)
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.pose_lock:
                if self.pose_received.all():
                    print("✓ All drone poses received!", flush=True)
                    return True
            time.sleep(0.1)
        with self.pose_lock:
            missing = [i for i in range(self.N) if not self.pose_received[i]]
        print(f"✗ Timeout — missing poses for drones: {missing}", flush=True)
        return False

    # ── main control loop ──────────────────────────────────────────
    def run_mission(self):
        # Determine initial positions from Gazebo
        with self.pose_lock:
            init_pos = self.positions.copy()

        print(f"\n{'='*60}")
        print(f"  SWARM MISSION — {self.formation.upper()} formation, "
              f"{self.N} drones")
        print(f"{'='*60}")
        for i in range(self.N):
            print(f"  drone_{i} start: ({init_pos[i,0]:+.3f}, "
                  f"{init_pos[i,1]:+.3f}, {init_pos[i,2]:+.3f})")

        # Build planner
        planner = SwarmWavePlanner(
            self.cfg, init_pos, formation_override=self.formation)

        print(f"\n  Mission duration: {planner.total_duration:.1f} s")
        print(f"  Phases: takeoff({planner.t1:.0f}s) → fly-to-slot"
              f"({planner.t2:.0f}s) → hold({planner.t3:.0f}s)"
              f" → wave({planner.t4:.0f}s) → hold({planner.t5:.0f}s)"
              f" → land({planner.total_duration:.0f}s)")
        print(f"  Wave: A={planner.A}m, T={planner.T_wave}s, "
              f"ω={planner.omega:.3f} rad/s")
        print(f"  Assigned phases: "
              f"{[f'{math.degrees(p):.0f}°' for p in planner.assigned_phases]}")
        print(f"{'='*60}\n")

        # Enable velocity controllers
        time.sleep(0.3)
        self.enable_drones()
        time.sleep(0.3)
        self.enable_drones()  # send twice for reliability

        mission_t0 = time.time()
        last_print = -1.0
        last_safety_check = -1.0

        while self.running:
            loop_start = time.time()
            t_mission = time.time() - mission_t0

            if t_mission > planner.total_duration + 1.0:
                print("\n✓ Mission complete!")
                break

            # Get references
            pos_ref, vel_ref, acc_ref = planner.evaluate(t_mission)

            # Get current positions
            with self.pose_lock:
                pos_now = self.positions.copy()

            # Safety check (every 0.5 s)
            if t_mission - last_safety_check > 0.5:
                last_safety_check = t_mission
                warnings = self.safety.check(pos_now, t_mission)
                for w in warnings:
                    print(f"  ⚠ {w}", flush=True)

            # PID → velocity commands
            for i in range(self.N):
                v_cmd = self.position_pid(pos_now[i], pos_ref[i], vel_ref[i])
                self.send_velocity(i, v_cmd[0], v_cmd[1], v_cmd[2])

            # Log
            self.log_t.append(t_mission)
            self.log_pos.append(pos_now.copy())
            self.log_ref.append(pos_ref.copy())

            # Print status every 2 seconds
            if t_mission - last_print >= 2.0:
                last_print = t_mission
                phase = "?"
                if   t_mission < planner.t1: phase = "TAKEOFF"
                elif t_mission < planner.t2: phase = "GO_TO_SLOT"
                elif t_mission < planner.t3: phase = "HOLD_PRE"
                elif t_mission < planner.t4: phase = "🌊 WAVE"
                elif t_mission < planner.t5: phase = "HOLD_POST"
                else:                        phase = "LANDING"

                errs = [np.linalg.norm(pos_now[i] - pos_ref[i])
                        for i in range(self.N)]
                avg_err = np.mean(errs) * 100  # cm
                print(f"  [{t_mission:6.1f}s] {phase:12s}  "
                      f"avg_err={avg_err:5.2f}cm  "
                      f"z=[{', '.join(f'{pos_now[i,2]:.3f}' for i in range(self.N))}]",
                      flush=True)

            # Rate limit
            elapsed = time.time() - loop_start
            sleep_time = self.dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

        # Land: zero velocity + disable
        for i in range(self.N):
            self.send_velocity(i, 0, 0, 0)
        time.sleep(0.5)
        self.disable_drones()

        self._save_logs()

    # ── save CSV logs ──────────────────────────────────────────────
    def _save_logs(self):
        if not self.log_t:
            return

        log_t   = np.array(self.log_t)
        log_pos = np.array(self.log_pos)
        log_ref = np.array(self.log_ref)

        os.makedirs("logs", exist_ok=True)
        tag = self.formation

        import csv
        csv_path = f"logs/gazebo_trajectory_{tag}.csv"
        with open(csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "time_s", "drone_id",
                "pos_x", "pos_y", "pos_z",
                "ref_x", "ref_y", "ref_z",
                "err_cm"
            ])
            for k in range(len(log_t)):
                for i in range(self.N):
                    err = np.linalg.norm(log_pos[k, i] - log_ref[k, i]) * 100
                    writer.writerow([
                        f"{log_t[k]:.3f}", i,
                        f"{log_pos[k,i,0]:.4f}", f"{log_pos[k,i,1]:.4f}",
                        f"{log_pos[k,i,2]:.4f}",
                        f"{log_ref[k,i,0]:.4f}", f"{log_ref[k,i,1]:.4f}",
                        f"{log_ref[k,i,2]:.4f}",
                        f"{err:.2f}",
                    ])
        print(f"  📊 Saved trajectory log → {csv_path}")

        # Compute quick metrics
        mask = log_t > 6.0
        if mask.any():
            errs = np.linalg.norm(
                log_pos[mask] - log_ref[mask], axis=-1)  # (T, N)
            rms = np.sqrt(np.mean(errs**2)) * 100
            print(f"  📐 RMS tracking error (t>6s): {rms:.2f} cm")

            # Min separation
            min_sep = float("inf")
            for k in range(len(log_t)):
                for i in range(self.N):
                    for j in range(i+1, self.N):
                        d = float(np.linalg.norm(
                            log_pos[k, i] - log_pos[k, j]))
                        if d < min_sep:
                            min_sep = d
            print(f"  📏 Min separation: {min_sep:.3f} m "
                  f"(req ≥ {self.safety.d_sep} m)")


# ═══════════════════════════════════════════════════════════════════════
# 4.  ENTRY POINT
# ═══════════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(
        description="Gazebo Harmonic Swarm Controller")
    parser.add_argument(
        "--formation", type=str, default=None,
        choices=["line", "circle"],
        help="Override formation (default: from config.yaml)")
    parser.add_argument(
        "--config", type=str, default="config.yaml",
        help="Path to config.yaml")
    args = parser.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)

    ctrl = GazeboSwarmController(cfg, formation_override=args.formation)
    ctrl.setup_transport()

    # Handle Ctrl+C
    def signal_handler(sig, frame):
        print("\n🛑 Interrupted — disabling drones...")
        ctrl.running = False
        for i in range(ctrl.N):
            ctrl.send_velocity(i, 0, 0, 0)
        ctrl.disable_drones()
        sys.exit(0)
    signal.signal(signal.SIGINT, signal_handler)

    if not ctrl.wait_for_poses(timeout=20.0):
        print("ERROR: Could not get poses from Gazebo. Is the sim running?")
        print("  Launch Gazebo first:  gz sim -r worlds/swarm_arena.sdf")
        sys.exit(1)

    ctrl.run_mission()


if __name__ == "__main__":
    main()
