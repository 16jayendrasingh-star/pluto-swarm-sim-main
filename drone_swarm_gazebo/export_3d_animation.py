#!/usr/bin/env python3
"""
Render a 3D Animated Simulation of the 4-Drone Swarm with:
- Rotating Circular Traveling Wave
- Dynamic Wind Drift & Gusts
- Overshoot Failure Surge on Drone 2
- 3D Safe Escape Altitude Elevation & Rejoin
Saves high-quality animated GIF: pluto_swarm_3d_animation.gif
"""

import math
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.animation import FuncAnimation, PillowWriter

def generate_3d_animation(sim_data_file="/home/joker/drone_swarm_gazebo/simulation_results_pluto.npy",
                          output_gif="/home/joker/drone_swarm_gazebo/pluto_swarm_3d_animation.gif"):
    # Load simulation history
    data = np.load(sim_data_file, allow_pickle=True).item()
    t = data["t"]
    pos = data["pos"]        # (steps, N, 3)
    sp = data["sp"]          # (steps, N, 3)
    wind = data["wind"]      # (steps, 3)
    states = data["states"]  # (steps,) list of Drone 2 states

    total_steps = len(t)
    subsample = 4  # 40 Hz -> 10 FPS for smooth playback and fast rendering
    frame_indices = list(range(0, total_steps, subsample))

    fig = plt.figure(figsize=(12, 7), facecolor="#0f172a")
    ax = fig.add_subplot(111, projection="3d")
    ax.set_facecolor("#1e293b")

    # Visual styling
    ax.xaxis.pane.fill = False
    ax.yaxis.pane.fill = False
    ax.zaxis.pane.fill = False
    ax.xaxis.pane.set_edgecolor('#334155')
    ax.yaxis.pane.set_edgecolor('#334155')
    ax.zaxis.pane.set_edgecolor('#334155')
    ax.grid(True, linestyle=":", color="#475569", alpha=0.5)

    colors = ["#f43f5e", "#f59e0b", "#10b981", "#8b5cf6"]
    drone_names = ["Drone 1", "Drone 2 (Fault)", "Drone 3", "Drone 4"]

    # Pre-render static circle ring on ground
    theta_ring = np.linspace(0, 2*np.pi, 80)
    R = 0.65
    ax.plot(R * np.cos(theta_ring), R * np.sin(theta_ring), np.zeros_like(theta_ring),
            "--", color="#64748b", alpha=0.4, lw=1.2, label="Arena Circle (R=0.65m)")

    # Elements to update dynamically
    drone_scatters = [ax.scatter([], [], [], color=colors[i], s=110, edgecolors="white", lw=1.2) for i in range(4)]
    slot_scatters = [ax.scatter([], [], [], color=colors[i], marker="x", s=60, alpha=0.7) for i in range(4)]
    trail_lines = [ax.plot([], [], [], color=colors[i], lw=2.2, alpha=0.85)[0] for i in range(4)]
    wave_ring_line, = ax.plot([], [], [], ":", color="#94a3b8", alpha=0.6, lw=1.5, label="Traveling Wave")
    wind_quiver = None

    title_text = ax.text2D(0.05, 0.94, "", transform=ax.transAxes, color="#f8fafc", fontsize=11, fontweight="bold")
    banner_text = ax.text2D(0.05, 0.88, "", transform=ax.transAxes, color="#fbbf24", fontsize=10, fontweight="bold")

    lim = 1.4
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_zlim(0.0, 1.5)
    ax.set_xlabel("X (m)", color="#cbd5e1", labelpad=8)
    ax.set_ylabel("Y (m)", color="#cbd5e1", labelpad=8)
    ax.set_zlabel("Altitude Z (m)", color="#cbd5e1", labelpad=8)
    ax.tick_params(colors="#94a3b8")

    def update(frame_idx):
        k = frame_indices[frame_idx]
        cur_t = t[k]
        d2_state = states[k]
        w_cur = wind[k]

        # Dynamic camera azimuth for 3D cinematic tracking
        azim = 30 + (cur_t * 8.0) % 360
        ax.view_init(elev=24, azim=azim)

        # Update Traveling Wave reference ring
        wave_z = 0.80 + 0.25 * np.sin(2.0 * np.pi / 6.0 * cur_t - theta_ring)
        wave_ring_line.set_data(R * np.cos(theta_ring), R * np.sin(theta_ring))
        wave_ring_line.set_3d_properties(wave_z)

        # Update Drone positions & trails
        for i in range(4):
            cur_p = pos[k, i]
            drone_scatters[i]._offsets3d = ([cur_p[0]], [cur_p[1]], [cur_p[2]])
            
            cur_sp = sp[k, i]
            slot_scatters[i]._offsets3d = ([cur_sp[0]], [cur_sp[1]], [cur_sp[2]])

            start_k = max(0, k - 45)
            trail_lines[i].set_data(pos[start_k:k+1, i, 0], pos[start_k:k+1, i, 1])
            trail_lines[i].set_3d_properties(pos[start_k:k+1, i, 2])

        # Text banner
        title_text.set_text(f"Pluto Swarm 3D Flight  |  t = {cur_t:4.1f}s  |  Wind: ({w_cur[0]:+.2f}, {w_cur[1]:+.2f}) m/s")

        if d2_state == "OVERSHOOT_FAULT":
            banner_text.set_text(">>> [SAFETY FAULT] DRONE 2 MOTOR RUNAWAY / OVERSHOOT SURGE <<<")
            banner_text.set_color("#ef4444")
        elif d2_state == "RECOVERY_DIVERT":
            banner_text.set_text(">>> [RECOVERY] DRONE 2 ELEVATING TO SAFE ALTITUDE CORRIDOR (Z=1.35m) <<<")
            banner_text.set_color("#f59e0b")
        elif d2_state == "RECOVERY_APPROACH":
            banner_text.set_text(">>> [REJOIN] DESCENDING INTO ROTATING ORBITAL SLOT <<<")
            banner_text.set_color("#38bdf8")
        elif d2_state == "NOMINAL_RESUMED":
            banner_text.set_text(">>> [FORMATION LOCKED] DRONE 2 FULLY REJOINED TRAVELING WAVE <<<")
            banner_text.set_color("#10b981")
        else:
            banner_text.set_text(">>> [NOMINAL] ROTATING CIRCULAR TRAVELING WAVE EXECUTION <<<")
            banner_text.set_color("#94a3b8")

        return drone_scatters + trail_lines + [wave_ring_line, title_text, banner_text]

    print(f"[*] Rendering {len(frame_indices)} 3D frames into animated GIF...")
    anim = FuncAnimation(fig, update, frames=len(frame_indices), interval=100, blit=False)
    writer = PillowWriter(fps=10)
    anim.save(output_gif, writer=writer)
    plt.close(fig)
    print(f"[+] Successfully saved 3D animation to: {output_gif}")

if __name__ == "__main__":
    generate_3d_animation()
