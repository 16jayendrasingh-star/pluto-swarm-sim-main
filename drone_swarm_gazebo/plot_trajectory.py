#!/usr/bin/env python3
"""
Visualize Gazebo Simulation Results:
- 3D Flight paths of the swarm
- Failure overshoot, vertical separation corridor, and rejoin
- Inter-drone distances & safety guarantees
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def plot_simulation(data_file="/home/joker/drone_swarm_gazebo/simulation_results.npy", output_img="/home/joker/drone_swarm_gazebo/swarm_safety_simulation.png"):
    data = np.load(data_file, allow_pickle=True)
    
    t = np.array([d["t"] for d in data])
    d0_pos = np.array([d["d0_pos"] for d in data])
    d1_pos = np.array([d["d1_pos"] for d in data])
    d2_pos = np.array([d["d2_pos"] for d in data])
    d2_slot = np.array([d["d2_slot"] for d in data])
    errors = np.array([d["error"] for d in data])
    states = [d["state"] for d in data]

    dist_d2_d0 = np.linalg.norm(d2_pos - d0_pos, axis=1)
    dist_d2_d1 = np.linalg.norm(d2_pos - d1_pos, axis=1)

    fig = plt.figure(figsize=(16, 9), facecolor="#0e1117")
    plt.rcParams['text.color'] = '#f0f2f6'
    plt.rcParams['axes.labelcolor'] = '#f0f2f6'
    plt.rcParams['xtick.color'] = '#f0f2f6'
    plt.rcParams['ytick.color'] = '#f0f2f6'

    # --- 1. 3D Flight Path ---
    ax1 = fig.add_subplot(2, 2, (1, 3), projection='3d')
    ax1.set_facecolor("#161b22")
    
    # Leader
    ax1.plot(d0_pos[:, 0], d0_pos[:, 1], d0_pos[:, 2], label="Leader (Drone 0)", color="#38bdf8", linewidth=2.5)
    # Wingman
    ax1.plot(d1_pos[:, 0], d1_pos[:, 1], d1_pos[:, 2], label="Left Wingman (Drone 1)", color="#4ade80", linewidth=2.5)
    # Rogue Drone
    ax1.plot(d2_pos[:, 0], d2_pos[:, 1], d2_pos[:, 2], label="Drone 2 (Overshoot & Recovery)", color="#f87171", linewidth=3.0)
    # Nominal Slot reference
    ax1.plot(d2_slot[:, 0], d2_slot[:, 1], d2_slot[:, 2], label="Drone 2 Assigned Slot", color="#fbbf24", linestyle="--", linewidth=1.5, alpha=0.8)

    # Annotate critical events
    idx_fault = next((i for i, state in enumerate(states) if "FAULT" in state), None)
    idx_rec = next((i for i, state in enumerate(states) if "DIVERT" in state or "RECOVERY" in state), None)
    idx_res = next((i for i, state in enumerate(states) if "RESUMED" in state), None)

    if idx_fault is not None:
        ax1.scatter(d2_pos[idx_fault, 0], d2_pos[idx_fault, 1], d2_pos[idx_fault, 2], color="red", s=110, marker="X", label="Failure Injected (t=3.5s)")
    if idx_rec is not None:
        ax1.scatter(d2_pos[idx_rec, 0], d2_pos[idx_rec, 1], d2_pos[idx_rec, 2], color="orange", s=110, marker="^", label="Safety Corridor Ascent (t=5.0s)")
    if idx_res is not None:
        ax1.scatter(d2_pos[idx_res, 0], d2_pos[idx_res, 1], d2_pos[idx_res, 2], color="lime", s=110, marker="o", label=f"Rejoined Swarm (t={t[idx_res]:.1f}s)")

    ax1.set_title("Gazebo 3D Swarm Trajectory: Failure & Autonomous Rejoin", fontsize=14, fontweight="bold", pad=15)
    ax1.set_xlabel("X - Downrange (m)", labelpad=10)
    ax1.set_ylabel("Y - Crossrange (m)", labelpad=10)
    ax1.set_zlabel("Z - Altitude (m)", labelpad=10)
    ax1.grid(True, linestyle=":", alpha=0.3)
    ax1.legend(loc="upper left", facecolor="#161b22", edgecolor="#30363d")

    # --- 2. Tracking Error over Time ---
    ax2 = fig.add_subplot(2, 2, 2)
    ax2.set_facecolor("#161b22")
    ax2.plot(t, errors, color="#fbbf24", linewidth=2.0)
    ax2.axvspan(3.5, 5.0, color="red", alpha=0.25, label="Thrust Surge (Failure)")
    ax2.axvspan(5.0, t[idx_res] if idx_res is not None else 12.0, color="blue", alpha=0.2, label="Altitude Divergence & Recovery")
    ax2.axhline(0.5, color="lime", linestyle=":", label="Tolerance Band (< 0.5m)")
    ax2.set_title("Drone 2 Slot Tracking Error ||p - p_slot||", fontsize=12, fontweight="bold")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Error (m)")
    ax2.grid(True, linestyle=":", alpha=0.3)
    ax2.legend(loc="upper right", facecolor="#161b22", edgecolor="#30363d")

    # --- 3. Safety Clearance: Inter-Drone Distances ---
    ax3 = fig.add_subplot(2, 2, 4)
    ax3.set_facecolor("#161b22")
    ax3.plot(t, dist_d2_d0, label="Distance to Leader (Drone 0)", color="#38bdf8", linewidth=2.0)
    ax3.plot(t, dist_d2_d1, label="Distance to Wingman (Drone 1)", color="#4ade80", linewidth=2.0)
    ax3.axhline(1.5, color="red", linestyle="--", linewidth=1.5, label="Safety Threshold (1.5m)")
    ax3.set_title("Inter-Drone Distance (Collision Avoidance Guarantee)", fontsize=12, fontweight="bold")
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("Distance (m)")
    ax3.grid(True, linestyle=":", alpha=0.3)
    ax3.legend(loc="lower right", facecolor="#161b22", edgecolor="#30363d")

    plt.tight_layout()
    plt.savefig(output_img, dpi=300)
    print(f"[+] Saved visualization figure to {output_img}")

if __name__ == "__main__":
    plot_simulation()
