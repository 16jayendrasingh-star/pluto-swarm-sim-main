#!/usr/bin/env python3
"""
generate_world.py — Generates swarm_arena.sdf for Gazebo Harmonic (gz-sim 8)
Inter-IIT Tech Meet 15.0 · Drona Aviation (PS E2)
UPGRADED Swarm Simulation Arena Generator

Creates:
  • N x Pluto nano-quadcopter models with distinct color markings and rotating visuals
  • Arena bounding box and geofence wireframe dynamically sized for swarm configuration
  • Flight floor grid and landing mat
  • Overhead WhyCon camera sensor looking down
"""

import argparse
import math
import os
import textwrap

# Nano-drone dimensions (Pluto X / Crazyflie 2.X)
BODY_W = 0.060       # 60 mm body width
BODY_D = 0.060       # 60 mm body length
BODY_H = 0.020       # 20 mm height
ARM_LENGTH = 0.046   # Center to motor
PROP_RADIUS = 0.023  # Propeller radius
PROP_THICK = 0.003

# High-contrast drone colors (RGBA)
DRONE_COLORS = [
    (0.00, 0.55, 1.00, 1.0),   # Drone 0: Electric Blue
    (1.00, 0.50, 0.00, 1.0),   # Drone 1: Vivid Orange
    (0.10, 0.85, 0.25, 1.0),   # Drone 2: Lime Green
    (0.95, 0.15, 0.20, 1.0),   # Drone 3: Crimson Red
    (0.65, 0.20, 0.90, 1.0),   # Drone 4: Purple
    (1.00, 0.85, 0.00, 1.0),   # Drone 5: Gold
    (0.00, 0.85, 0.85, 1.0),   # Drone 6: Cyan
    (1.00, 0.40, 0.70, 1.0),   # Drone 7: Hot Pink
    (0.40, 0.80, 0.60, 1.0),   # Drone 8: Mint
    (0.85, 0.65, 0.15, 1.0),   # Drone 9: Amber
]

ROTOR_OFFSETS = [
    ( ARM_LENGTH * math.cos(math.radians(45)),  ARM_LENGTH * math.sin(math.radians(45)),  0.012),
    (-ARM_LENGTH * math.cos(math.radians(45)),  ARM_LENGTH * math.sin(math.radians(45)),  0.012),
    (-ARM_LENGTH * math.cos(math.radians(45)), -ARM_LENGTH * math.sin(math.radians(45)),  0.012),
    ( ARM_LENGTH * math.cos(math.radians(45)), -ARM_LENGTH * math.sin(math.radians(45)),  0.012),
]


def make_drone_model(drone_idx: int, x: float, y: float, z: float) -> str:
    name = f"drone_{drone_idx}"
    r, g, b, a = DRONE_COLORS[drone_idx % len(DRONE_COLORS)]

    prop_visuals = ""
    for pi, (px, py, pz) in enumerate(ROTOR_OFFSETS):
        prop_color = "0.15 0.15 0.15 0.8" if pi % 2 == 0 else "0.9 0.9 0.9 0.8"
        prop_visuals += f"""
        <visual name="rotor_{pi}_vis">
          <pose>{px:.4f} {py:.4f} {pz:.4f} 0 0 0</pose>
          <geometry><cylinder><radius>{PROP_RADIUS}</radius><length>{PROP_THICK}</length></cylinder></geometry>
          <material>
            <ambient>{prop_color}</ambient>
            <diffuse>{prop_color}</diffuse>
          </material>
        </visual>
        <visual name="motor_{pi}_vis">
          <pose>{px:.4f} {py:.4f} {pz - 0.008:.4f} 0 0 0</pose>
          <geometry><cylinder><radius>0.005</radius><length>0.014</length></cylinder></geometry>
          <material>
            <ambient>0.2 0.2 0.2 1</ambient>
            <diffuse>0.2 0.2 0.2 1</diffuse>
          </material>
        </visual>"""

    arm_len = ARM_LENGTH * 2.0
    return textwrap.dedent(f"""\
    <model name="{name}">
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="base_link">
        <gravity>false</gravity>
        <inertial>
          <mass>0.048</mass>
          <inertia>
            <ixx>1.4e-5</ixx><iyy>1.4e-5</iyy><izz>2.2e-5</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>

        <!-- Central Fuselage -->
        <visual name="body_vis">
          <pose>0 0 0.005 0 0 0</pose>
          <geometry><box><size>{BODY_W} {BODY_D} {BODY_H}</size></box></geometry>
          <material>
            <ambient>{r} {g} {b} {a}</ambient>
            <diffuse>{r} {g} {b} {a}</diffuse>
            <specular>0.4 0.4 0.4 1</specular>
          </material>
        </visual>

        <!-- Drone ID Top Plate with High Visibility Indicator -->
        <visual name="id_plate">
          <pose>0 0 {BODY_H/2 + 0.006:.4f} 0 0 0</pose>
          <geometry><cylinder><radius>0.018</radius><length>0.002</length></cylinder></geometry>
          <material>
            <ambient>{min(1.0, r*1.2):.2f} {min(1.0, g*1.2):.2f} {min(1.0, b*1.2):.2f} 1</ambient>
            <diffuse>{min(1.0, r*1.2):.2f} {min(1.0, g*1.2):.2f} {min(1.0, b*1.2):.2f} 1</diffuse>
          </material>
        </visual>

        <!-- Forward Heading Indicator -->
        <visual name="heading_vis">
          <pose>0.022 0 0.008 0 0 0</pose>
          <geometry><box><size>0.012 0.006 0.006</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        </visual>

        <!-- X-arms -->
        <visual name="arm_diag1">
          <pose>0 0 0.004 0 0 0.785398</pose>
          <geometry><box><size>{arm_len:.4f} 0.004 0.004</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <visual name="arm_diag2">
          <pose>0 0 0.004 0 0 -0.785398</pose>
          <geometry><box><size>{arm_len:.4f} 0.004 0.004</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>

        {prop_visuals}

        <collision name="body_col">
          <geometry><sphere><radius>0.045</radius></sphere></geometry>
        </collision>
      </link>
    </model>
""")


def make_geofence_wireframe(xmin: float, xmax: float, ymin: float, ymax: float, zmin: float, zmax: float) -> str:
    zmid = (zmin + zmax) / 2.0
    zh   = zmax - zmin
    xlen = xmax - xmin
    ylen = ymax - ymin
    xmid = (xmin + xmax) / 2.0
    ymid = (ymin + ymax) / 2.0

    yellow_mat = """
          <material>
            <ambient>1.0 0.85 0.0 0.8</ambient>
            <diffuse>1.0 0.85 0.0 0.8</diffuse>
          </material>"""

    lines = []
    # 4 Corner Vertical Posts
    for xi, yi in [(xmin, ymin), (xmin, ymax), (xmax, ymin), (xmax, ymax)]:
        lines.append(f"""
    <model name="fence_post_{xi:+.2f}_{yi:+.2f}"><static>true</static><link name="l">
      <visual name="v"><pose>{xi:.3f} {yi:.3f} {zmid:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.005</radius><length>{zh:.3f}</length></cylinder></geometry>
        {yellow_mat}
      </visual></link></model>""")

    # Horizontal Rails at Lower and Upper Z levels
    for zz in [zmin, zmax]:
        lvl = "lo" if abs(zz - zmin) < 1e-3 else "hi"
        lines.append(f"""
    <model name="fence_x1_{lvl}"><static>true</static><link name="l">
      <visual name="v"><pose>{xmid:.3f} {ymin:.3f} {zz:.3f} 0 0 0</pose>
        <geometry><box><size>{xlen:.3f} 0.005 0.005</size></box></geometry>{yellow_mat}
      </visual></link></model>""")
        lines.append(f"""
    <model name="fence_x2_{lvl}"><static>true</static><link name="l">
      <visual name="v"><pose>{xmid:.3f} {ymax:.3f} {zz:.3f} 0 0 0</pose>
        <geometry><box><size>{xlen:.3f} 0.005 0.005</size></box></geometry>{yellow_mat}
      </visual></link></model>""")
        lines.append(f"""
    <model name="fence_y1_{lvl}"><static>true</static><link name="l">
      <visual name="v"><pose>{xmin:.3f} {ymid:.3f} {zz:.3f} 0 0 0</pose>
        <geometry><box><size>0.005 {ylen:.3f} 0.005</size></box></geometry>{yellow_mat}
      </visual></link></model>""")
        lines.append(f"""
    <model name="fence_y2_{lvl}"><static>true</static><link name="l">
      <visual name="v"><pose>{xmax:.3f} {ymid:.3f} {zz:.3f} 0 0 0</pose>
        <geometry><box><size>0.005 {ylen:.3f} 0.005</size></box></geometry>{yellow_mat}
      </visual></link></model>""")

    return "\n".join(lines)


def generate_world_sdf(
    num_drones: int = 4,
    task_mode: str = "both",
    circle_radius: float = 0.65,
    line_spacing: float = 0.60,
    out_path: str = "worlds/swarm_arena.sdf",
):
    init_z = 0.015

    # Determine effective circle radius
    min_r = 0.55 / (2.0 * math.sin(math.pi / max(2, num_drones)))
    eff_radius = max(circle_radius, round(min_r, 2))

    # Geofence dimensions scaled to swarm configuration
    half_line = ((num_drones - 1) * line_spacing) / 2.0
    half_x = max(1.4, half_line + 0.45, eff_radius + 0.45)
    half_y = max(1.1, eff_radius + 0.45)
    zmin = 0.40
    zmax = 1.45

    drone_elements = []
    if task_mode == "circle":
        for i in range(num_drones):
            theta = 2.0 * math.pi * i / num_drones
            xi = eff_radius * math.cos(theta)
            yi = eff_radius * math.sin(theta)
            drone_elements.append(make_drone_model(i, xi, yi, init_z))
    else:
        # Default or "both" starts in line formation
        for i in range(num_drones):
            xi = (i - (num_drones - 1) / 2.0) * line_spacing
            yi = 0.0
            drone_elements.append(make_drone_model(i, xi, yi, init_z))

    drones_sdf = "\n".join(drone_elements)
    wireframe_sdf = make_geofence_wireframe(-half_x, half_x, -half_y, half_y, zmin, zmax)

    mat_w = half_x * 2.0
    mat_d = half_y * 2.0
    floor_size = max(mat_w, mat_d) + 5.0
    cam_z = max(3.2, half_x * 1.5)

    sdf_content = textwrap.dedent(f"""\
<?xml version="1.0" ?>
<!--
  Inter-IIT Tech Meet 15.0 · Drona Aviation PS E2
  Gazebo Harmonic Swarm Arena
-->
<sdf version="1.9">
  <world name="swarm_arena">
    <physics name="1ms" type="dart">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <!-- Essential Gazebo Plugins -->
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
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <light type="directional" name="fill_light">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 6 0 0 0</pose>
      <diffuse>0.3 0.3 0.35 1</diffuse>
      <direction>0 0 -1</direction>
    </light>

    <!-- Flight Arena Floor with Origin Marker -->
    <model name="arena_floor">
      <static>true</static>
      <link name="floor_link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{floor_size:.1f} {floor_size:.1f}</size></plane></geometry>
        </collision>
        <visual name="ground_tile">
          <geometry><plane><normal>0 0 1</normal><size>{floor_size:.1f} {floor_size:.1f}</size></plane></geometry>
          <material>
            <ambient>0.92 0.93 0.94 1</ambient>
            <diffuse>0.92 0.93 0.94 1</diffuse>
          </material>
        </visual>
        <!-- Flight Area Boundary Carpet -->
        <visual name="arena_mat">
          <pose>0 0 0.001 0 0 0</pose>
          <geometry><box><size>{mat_w:.3f} {mat_d:.3f} 0.001</size></box></geometry>
          <material>
            <ambient>0.80 0.84 0.88 1</ambient>
            <diffuse>0.80 0.84 0.88 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Overhead Camera Mounted Looking Straight Down -->
    <model name="overhead_camera">
      <static>true</static>
      <pose>0 0 {cam_z:.2f} 0 1.5707963 0</pose>
      <link name="cam_link">
        <sensor name="overhead_cam" type="camera">
          <always_on>1</always_on>
          <update_rate>40</update_rate>
          <camera>
            <horizontal_fov>1.25</horizontal_fov>
            <image><width>1280</width><height>720</height></image>
            <clip><near>0.1</near><far>15</far></clip>
          </camera>
          <topic>/overhead_camera/image_raw</topic>
        </sensor>
      </link>
    </model>

    <!-- Yellow Geofence Wireframe Bounds -->
{wireframe_sdf}

    <!-- Nano-Quadcopter Swarm Models -->
{drones_sdf}

  </world>
</sdf>
""")

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w") as f:
        f.write(sdf_content)
    print(f"✓ Created Gazebo World SDF: {out_path} ({num_drones} drones, task={task_mode}, R={eff_radius:.2f}m)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--drones", type=int, default=4)
    parser.add_argument("--task", type=str, default="both", choices=["line", "circle", "both"])
    parser.add_argument("--circle-radius", type=float, default=0.65)
    parser.add_argument("--line-spacing", type=float, default=0.60)
    parser.add_argument("--out", type=str, default="worlds/swarm_arena.sdf")
    args = parser.parse_args()
    generate_world_sdf(args.drones, args.task, args.circle_radius, args.line_spacing, args.out)
