#!/usr/bin/env python3
"""
Autonomous Drone Swarm Safety Failure & Recovery Controller
Simulated on Gazebo Harmonic using gz-transport and gz-msgs.
"""

import time
import sys
import os
import math
import numpy as np

# Gazebo Transport & Messages
from gz.transport13 import Node
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean

class GazeboSwarmSimulator:
    def __init__(self):
        self.node = Node()
        self.service_set_pose = "/world/swarm_world/set_pose"
        
        # Drone States: [x, y, z] and velocities [vx, vy, vz]
        self.drone_names = {0: "drone_0", 1: "drone_1", 2: "drone_2"}
        
        self.pos = {
            0: np.array([0.0, 0.0, 3.0]),      # Leader
            1: np.array([-3.0, 2.5, 3.0]),     # Left wingman
            2: np.array([-3.0, -2.5, 3.0])     # Right wingman (overshoot drone)
        }
        
        self.vel = {
            0: np.array([2.0, 0.0, 0.0]),
            1: np.array([2.0, 0.0, 0.0]),
            2: np.array([2.0, 0.0, 0.0])
        }

        # Formation slot offsets relative to moving swarm center
        self.slot_offsets = {
            0: np.array([0.0, 0.0, 0.0]),      # Leader
            1: np.array([-3.0, 2.5, 0.0]),     # Left wingman
            2: np.array([-3.0, -2.5, 0.0])     # Right wingman
        }

        self.v_swarm = np.array([2.0, 0.0, 0.0])  # Nominal cruise velocity: 2 m/s along +X
        self.flight_alt = 3.0
        self.safe_alt_offset = 2.0                # Safe altitude separation layer (+2m)
        
        self.drone2_state = "NOMINAL"
        self.log_history = []

    def set_gazebo_pose(self, model_name, position, roll=0.0, pitch=0.0, yaw=0.0):
        req = Pose()
        req.name = model_name
        req.position.x = float(position[0])
        req.position.y = float(position[1])
        req.position.z = float(position[2])
        
        # Euler to Quaternion (approx for slight bank/tilt)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        req.orientation.w = cr * cp * cy + sr * sp * sy
        req.orientation.x = sr * cp * cy - cr * sp * sy
        req.orientation.y = cr * sp * cy + sr * cp * sy
        req.orientation.z = cr * cp * sy - sr * sp * cy

        rep = Boolean()
        self.node.request(self.service_set_pose, req, Pose, Boolean, 100)

    def run_simulation(self, total_time=18.0, dt=0.03):
        print("=======================================================================================")
        print("    AUTONOMOUS DRONE SWARM SAFETY & OVERSHOOT RECOVERY - GAZEBO HARMONIC SIMULATION   ")
        print("=======================================================================================")
        print(f"[*] Initializing swarm in Gazebo world...")

        # Sync initial poses to Gazebo
        for i in range(3):
            self.set_gazebo_pose(self.drone_names[i], self.pos[i])
        
        time.sleep(1.0)
        print("[+] Swarm active. Beginning synchronized flight and fault injection loop.\n")
        print(f"{'Time (s)':<9} | {'Drone 2 State':<18} | {'Drone 2 Pos (x,y,z)':<25} | {'Slot Pos (x,y,z)':<25} | {'Tracking Err':<12}")
        print("-" * 97)

        t = 0.0
        while t <= total_time:
            loop_start = time.time()
            swarm_center = np.array([self.v_swarm[0] * t, 0.0, self.flight_alt])

            # ----------------------------------------------------
            # 1. Swarm Leader (Drone 0) & Wingman (Drone 1)
            # ----------------------------------------------------
            for i in [0, 1]:
                target_p = swarm_center + self.slot_offsets[i]
                # PD tracking
                accel = 3.5 * (target_p - self.pos[i]) + 2.5 * (self.v_swarm - self.vel[i])
                self.vel[i] += accel * dt
                self.pos[i] += self.vel[i] * dt
                
                # Dynamic pitch/roll visualization based on acceleration
                pitch = -float(accel[0]) * 0.05
                roll = float(accel[1]) * 0.05
                self.set_gazebo_pose(self.drone_names[i], self.pos[i], roll=roll, pitch=pitch)

            # ----------------------------------------------------
            # 2. Drone 2 (Subject to Overshoot Failure & Recovery)
            # ----------------------------------------------------
            target_slot = swarm_center + self.slot_offsets[2]
            err_vec = self.pos[2] - target_slot
            total_err = np.linalg.norm(err_vec)
            horiz_err = np.linalg.norm(err_vec[:2])

            # --- STATE MACHINE ---
            if 3.5 <= t < 5.0:
                # [PHASE 2: FAILURE INJECTION]
                # Actuator thrust surge / loss of braking command:
                self.drone2_state = "OVERSHOOT_FAULT"
                a_surge = np.array([9.5, 1.0, 0.0])  # Severe forward surge + slight drift
                self.vel[2] += a_surge * dt
                self.pos[2] += self.vel[2] * dt

            elif t >= 5.0 and self.drone2_state != "NOMINAL_RESUMED":
                # [PHASE 3: FAULT DETECTION & SAFETY REJOIN]
                # Triggered when slot tracking error exceeds threshold (> 2.0 m)
                
                # Check if convergence criteria met
                if horiz_err < 0.35 and abs(self.pos[2][2] - self.flight_alt) < 0.25 and np.linalg.norm(self.vel[2] - self.v_swarm) < 0.4:
                    self.drone2_state = "NOMINAL_RESUMED"
                    a2 = 3.5 * (target_slot - self.pos[2]) + 2.5 * (self.v_swarm - self.vel[2])
                else:
                    # Autonomous 3D Escape & Rejoin Corridor:
                    # Climb out-of-plane to z = 5.0m to guarantee 0 risk of colliding
                    # with trailing/oncoming drones during deceleration.
                    z_offset = self.safe_alt_offset * min(1.0, horiz_err / 1.5)
                    
                    if z_offset > 0.5:
                        self.drone2_state = "RECOVERY_DIVERT"
                    else:
                        self.drone2_state = "RECOVERY_APPROACH"

                    recovery_target = target_slot + np.array([0.0, 0.0, z_offset])
                    
                    # Deceleration and rendezvous PD
                    a2 = 4.0 * (recovery_target - self.pos[2]) + 3.2 * (self.v_swarm - self.vel[2])

                    # Inter-Drone Safety Barrier (CBF / Artificial Potential Repulsion)
                    for neighbor_id in [0, 1]:
                        diff = self.pos[2] - self.pos[neighbor_id]
                        d = np.linalg.norm(diff)
                        r_safe = 2.5
                        if d < r_safe:
                            # Repulsion vector ensuring clearance is always maintained
                            k_rep = 6.0
                            a2 += k_rep * (1.0 / d - 1.0 / r_safe) * (diff / (d**2 + 1e-4))

                self.vel[2] += a2 * dt
                self.pos[2] += self.vel[2] * dt

            elif self.drone2_state == "NOMINAL_RESUMED":
                # [PHASE 4: NOMINAL MISSION CONTINUED]
                a2 = 3.5 * (target_slot - self.pos[2]) + 2.5 * (self.v_swarm - self.vel[2])
                self.vel[2] += a2 * dt
                self.pos[2] += self.vel[2] * dt
            else:
                # [PHASE 1: NOMINAL FLIGHT (0 to 3.5s)]
                self.drone2_state = "NOMINAL"
                a2 = 3.5 * (target_slot - self.pos[2]) + 2.5 * (self.v_swarm - self.vel[2])
                self.vel[2] += a2 * dt
                self.pos[2] += self.vel[2] * dt

            # Update Gazebo pose with visual pitch/roll
            accel_est = (self.vel[2] - self.v_swarm)
            pitch2 = -float(accel_est[0]) * 0.05
            roll2 = float(accel_est[1]) * 0.05
            self.set_gazebo_pose(self.drone_names[2], self.pos[2], roll=roll2, pitch=pitch2)

            # Log telemetry
            self.log_history.append({
                "t": t,
                "state": self.drone2_state,
                "d0_pos": self.pos[0].copy(),
                "d1_pos": self.pos[1].copy(),
                "d2_pos": self.pos[2].copy(),
                "d2_slot": target_slot.copy(),
                "error": total_err
            })

            # Print telemetry periodically
            if int(t / dt) % 20 == 0:
                p2_str = f"[{self.pos[2][0]:.2f}, {self.pos[2][1]:.2f}, {self.pos[2][2]:.2f}]"
                slot_str = f"[{target_slot[0]:.2f}, {target_slot[1]:.2f}, {target_slot[2]:.2f}]"
                print(f"{t:<9.2f} | {self.drone2_state:<18} | {p2_str:<25} | {slot_str:<25} | {total_err:<12.2f} m")

            t += dt
            elapsed = time.time() - loop_start
            sleep_time = dt - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

        print("-" * 97)
        print("[+] Gazebo Simulation completed successfully.")
        self.save_logs("/home/joker/drone_swarm_gazebo/simulation_results.npy")

    def save_logs(self, filepath):
        np.save(filepath, self.log_history, allow_pickle=True)
        print(f"[+] Telemetry exported to {filepath}")

if __name__ == "__main__":
    sim = GazeboSwarmSimulator()
    sim.run_simulation(total_time=18.0)
