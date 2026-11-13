"""Gazebo (gz sim Harmonic) window for the v4 simulation. Render-only: it never feeds anything back.

WHAT THIS FILE DOES:
  Shows the running simulation in Gazebo: every Pluto drone (model://pluto_1_2) at its true pose, the arena, the
  world origin under the camera centre, the overhead camera, and per drone the same overlay as the PyBullet window:
      bright line = where the drone ACTUALLY went
      dark line   = the DESIRED path (setpoints the controller was told to track)
      dark ball   = the desired position right now
  The physics stays in v4_plant_node (the validated 6-DoF plant with link model and fault injection); Gazebo only
  draws it, exactly like PyBullet does. Gazebo's own physics is switched off (zero gravity, static models).

HOW IT WORKS:
  1. build_world_sdf() writes a world file: ground, arena outline, origin axes, camera, and one static copy of the
     drone model per drone. It is plain text generation (no Gazebo import), so it is unit tested anywhere.
  2. GazeboViewer starts `gz sim` on that world in its own process group and, every frame, moves all drones at once
     with the /world/<name>/set_pose_vector service.
  3. When the Gazebo window is up (its marker and camera services exist) the trails and target balls are sent as
     GUI markers a few times per second, and the window's camera is pointed at the arena. That happens once: after
     the camera has arrived the user is free to move the view.
  4. close() stops the whole Gazebo process group (server and GUI).
"""
from __future__ import annotations

import math
import os
import signal
import subprocess
import tempfile
import time
from dataclasses import dataclass

import numpy as np

from ..planner.models import PlannerConfig
from ..viz.palette import darker, drone_color
from ..viz.trails import TrailBuffer
from .pluto_dynamics import quat_to_R

WORLD_NAME = 'swarm'
DRONE_MODEL_URI = 'model://pluto_1_2'
# Trails and target balls are re-sent this often (seconds); drone poses go out every frame.
OVERLAY_PERIOD_S = 0.10
# How often to look again for the Gazebo window's services while they are not there yet (seconds).
GUI_RETRY_PERIOD_S = 2.0
# Moving the window's camera is animated (~3 s) and the service only answers when the animation ends, so the
# request is not waited for: the result is confirmed from the camera pose the window publishes instead.
CAMERA_RETRY_PERIOD_S = 6.0
CAMERA_MAX_ATTEMPTS = 3
CAMERA_IN_PLACE_TOL_M = 0.05
POSE_TIMEOUT_MS = 200
MARKER_TIMEOUT_MS = 100
# Where the window's camera starts: behind one arena corner, looking at the hover height above the origin.
VIEW_EYE_M = (-3.6, -4.4, 3.4)
VIEW_TARGET_M = (0.0, 0.0, 0.6)
# Diameter of the target ball (metres). Trails are drawn as 1-pixel lines: Gazebo applies a marker's scale to
# the whole line strip (not to its width), so line markers must keep scale 1.
TARGET_BALL_DIAMETER_M = 0.07
LINE_MARKER_SCALE = 1.0
# Window services the overlay needs: markers, and moving the window's camera.
WINDOW_SERVICES = ('/marker_array', '/gui/move_to/pose')
# Scene sizes (metres).
OUTLINE_WIDTH_M = 0.03
AXIS_LENGTH_M = 0.5
AXIS_THICKNESS_M = 0.025
CAMERA_BODY_M = (0.18, 0.12, 0.08)
CAMERA_DROP_LINE_M = 0.008


@dataclass(frozen=True)
class GazeboScene:
    """What the Gazebo world shows besides the drones. Defaults match PlannerConfig and the launch file."""
    x_min: float = PlannerConfig.x_min
    x_max: float = PlannerConfig.x_max
    y_min: float = PlannerConfig.y_min
    y_max: float = PlannerConfig.y_max
    boundary_margin: float = PlannerConfig.boundary_margin
    camera_height_m: float = 5.01


# ----------------------------------------------------------------------------------------------
# World file (pure text, no Gazebo import)
# ----------------------------------------------------------------------------------------------
def _rgba(color, alpha=1.0) -> str:
    return ' '.join(f'{c:.3f}' for c in (*color, alpha))


def _box_visual(name, center, size, color, emissive=False) -> str:
    """One box-shaped <visual>. `emissive` makes it readable regardless of lighting."""
    glow = f'<emissive>{_rgba(color)}</emissive>' if emissive else ''
    return (f'<visual name="{name}"><pose>{center[0]:.4f} {center[1]:.4f} {center[2]:.4f} 0 0 0</pose>'
            f'<geometry><box><size>{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}</size></box></geometry>'
            f'<material><ambient>{_rgba(color)}</ambient><diffuse>{_rgba(color)}</diffuse>{glow}</material>'
            f'</visual>')


def _rectangle_outline(name, x_min, x_max, y_min, y_max, width, color) -> list:
    """Four flat strips lying on the ground along the edges of a rectangle."""
    z = 0.002
    cx, cy = (x_min + x_max) / 2, (y_min + y_max) / 2
    length_x, length_y = x_max - x_min + width, y_max - y_min + width
    return [_box_visual(f'{name}_south', (cx, y_min, z), (length_x, width, 0.002), color, True),
            _box_visual(f'{name}_north', (cx, y_max, z), (length_x, width, 0.002), color, True),
            _box_visual(f'{name}_west', (x_min, cy, z), (width, length_y, 0.002), color, True),
            _box_visual(f'{name}_east', (x_max, cy, z), (width, length_y, 0.002), color, True)]


def _origin_axes() -> list:
    """Red X, green Y, blue Z at the world origin: the point on the ground under the camera centre."""
    half, thick = AXIS_LENGTH_M / 2, AXIS_THICKNESS_M
    return [_box_visual('axis_x', (half, 0, thick / 2), (AXIS_LENGTH_M, thick, thick), (0.9, 0.1, 0.1), True),
            _box_visual('axis_y', (0, half, thick / 2), (thick, AXIS_LENGTH_M, thick), (0.1, 0.8, 0.1), True),
            _box_visual('axis_z', (0, 0, half), (thick, thick, AXIS_LENGTH_M), (0.1, 0.3, 0.95), True)]


def _overhead_camera(height_m: float) -> list:
    """The overhead RGB-D camera and a thin line from it down to the origin it defines."""
    return [_box_visual('camera_body', (0, 0, height_m), CAMERA_BODY_M, (0.12, 0.12, 0.12)),
            _box_visual('camera_to_origin', (0, 0, height_m / 2),
                        (CAMERA_DROP_LINE_M, CAMERA_DROP_LINE_M, height_m), (0.55, 0.55, 0.55), True)]


def _drone_include(name: str, index: int) -> str:
    """One static drone, parked in a row until the first pose update moves it."""
    return (f'<include><uri>{DRONE_MODEL_URI}</uri><name>{name}</name><static>true</static>'
            f'<pose>{index * 0.6:.3f} -1 0.05 0 0 0</pose></include>')


def build_world_sdf(drone_ids, scene: GazeboScene = GazeboScene()) -> str:
    """Complete world file for the given drones."""
    flight_area = (scene.x_min + scene.boundary_margin, scene.x_max - scene.boundary_margin,
                   scene.y_min + scene.boundary_margin, scene.y_max - scene.boundary_margin)
    scene_visuals = (_rectangle_outline('arena_edge', scene.x_min, scene.x_max, scene.y_min, scene.y_max,
                                        OUTLINE_WIDTH_M, (0.95, 0.95, 0.95))
                     + _rectangle_outline('flight_limit', *flight_area, OUTLINE_WIDTH_M, (0.95, 0.75, 0.10))
                     + _origin_axes()
                     + _overhead_camera(scene.camera_height_m))
    drones = ''.join(_drone_include(d, k) for k, d in enumerate(drone_ids))
    return f'''<?xml version="1.0"?>
<sdf version="1.8">
<world name="{WORLD_NAME}">
  <!-- Render-only world: physics runs in v4_plant_node, so Gazebo has no gravity and every model is static. -->
  <gravity>0 0 0</gravity>
  <physics name="render_only" type="dart"><max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.75 0.82 0.9 1</background><grid>false</grid></scene>
  <light type="directional" name="sun">
    <pose>0 0 10 0 0 0</pose><visualize>false</visualize>
    <direction>-0.3 0.3 -1</direction><diffuse>1 1 1 1</diffuse><cast_shadows>true</cast_shadows>
  </light>
  <model name="ground"><static>true</static><link name="link">
    <visual name="floor"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
      <material><ambient>0.45 0.5 0.45 1</ambient><diffuse>0.45 0.5 0.45 1</diffuse></material></visual>
  </link></model>
  <model name="arena"><static>true</static><link name="link">
    {"".join(scene_visuals)}
  </link></model>
  {drones}
</world>
</sdf>
'''


def look_at_quaternion(eye, target):
    """(w, x, y, z) that turns a Gazebo camera (looking along +X, Z up) at eye towards target."""
    dx, dy, dz = (float(t) - float(e) for t, e in zip(target, eye))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))        # positive pitch tilts +X downwards
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return cp * cy, -sp * sy, sp * cy, cp * sy


# ----------------------------------------------------------------------------------------------
# The viewer
# ----------------------------------------------------------------------------------------------
def _gazebo_environment() -> dict:
    """Environment for `gz sim`: drone model on the resource path and a writable HOME (Gazebo caches there)."""
    from .pluto_viewer import models_dir
    env = dict(os.environ)
    home = os.path.expanduser('~')
    if not os.access(home, os.W_OK):
        env['HOME'] = tempfile.gettempdir()
    env['GZ_SIM_RESOURCE_PATH'] = models_dir() + os.pathsep + env.get('GZ_SIM_RESOURCE_PATH', '')
    return env


class GazeboViewer:
    """Gazebo window (or headless server) that mirrors the plant's drones; see the module docstring."""

    def __init__(self, ids, swarm, headless=False, show_paths=True, trail_len=150, scene: GazeboScene | None = None):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
        self.ids = list(ids)
        self.Boolean, self.Pose_V = Boolean, Pose_V
        self.node = Node()
        self.window_camera_position = None             # last camera position the window reported
        self.node.subscribe(Pose, '/gui/camera/pose', self._on_window_camera)
        self.com = np.asarray(swarm.sdf.get('com_offset', np.zeros(3)), float)
        self.show_paths = bool(show_paths)
        self.actual_trail = [TrailBuffer(max(2, int(trail_len))) for _ in self.ids]
        self.desired_trail = [TrailBuffer(max(2, int(trail_len))) for _ in self.ids]
        self.target = [None] * len(self.ids)
        self.pose_service = f'/world/{WORLD_NAME}/set_pose_vector'
        self.gui_ready = False
        self.camera_placed = False
        self.camera_attempts = 0
        self.next_gui_check = 0.0
        self.next_camera_request = 0.0
        self.next_overlay = 0.0

        self.world_file = os.path.join(tempfile.gettempdir(), f'pluto_swarm_world_{os.getpid()}.sdf')
        with open(self.world_file, 'w') as handle:
            handle.write(build_world_sdf(self.ids, scene or GazeboScene()))
        if not headless and not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
            print('[gazebo_viewer] no DISPLAY: running the Gazebo server without a window', flush=True)
            headless = True
        self.log_file = os.path.join(tempfile.gettempdir(), f'pluto_gazebo_{os.getpid()}.log')
        command = ['gz', 'sim', '-r', '-v', '2', self.world_file]
        if headless:
            command.insert(2, '-s')
        with open(self.log_file, 'w') as log:
            # own process group: `gz sim` starts the server and the GUI as children, close() stops them all
            self.proc = subprocess.Popen(command, env=_gazebo_environment(), stdout=log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
        print(f'[gazebo_viewer] started {" ".join(command)} (log: {self.log_file})', flush=True)

    def connected(self):
        """False once Gazebo has exited (for example the window was closed)."""
        return self.proc.poll() is None

    # ---------------------------------------------------------------- drones
    def _send_poses(self, positions, quaternions):
        request = self.Pose_V()
        rotations = quat_to_R(quaternions)
        for k, drone in enumerate(self.ids):
            origin = positions[k] - rotations[k] @ self.com          # model origin, not centre of mass
            pose = request.pose.add()
            pose.name = drone
            pose.position.x, pose.position.y, pose.position.z = map(float, origin)
            w, x, y, z = (float(v) for v in quaternions[k])
            pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = w, x, y, z
        self.node.request(self.pose_service, request, self.Pose_V, self.Boolean, POSE_TIMEOUT_MS)

    # ---------------------------------------------------------------- window overlay
    def _on_window_camera(self, pose):
        """Gazebo transport callback (its own thread): where the window's camera is now."""
        self.window_camera_position = (pose.position.x, pose.position.y, pose.position.z)

    def _window_available(self, now):
        """True once the Gazebo window is up (its services are checked at most every GUI_RETRY_PERIOD_S).
        Also places the window's camera once it is up."""
        if not self.gui_ready:
            if now < self.next_gui_check:
                return False
            self.next_gui_check = now + GUI_RETRY_PERIOD_S
            services = set(self.node.service_list())
            self.gui_ready = all(service in services for service in WINDOW_SERVICES)
            if not self.gui_ready:
                return False
        self._place_window_camera(now)
        return True

    def _place_window_camera(self, now):
        """Aim the window's camera at the arena, once. Confirmed from the pose the window reports, retried only a
        few times, and never again after it arrived (so it never fights a user who moves the view)."""
        if self.camera_placed:
            return
        position = self.window_camera_position
        if position is not None and math.dist(position, VIEW_EYE_M) < CAMERA_IN_PLACE_TOL_M:
            self.camera_placed = True
            return
        if now < self.next_camera_request or self.camera_attempts >= CAMERA_MAX_ATTEMPTS:
            return
        from gz.msgs10.gui_camera_pb2 import GUICamera
        request = GUICamera()
        request.pose.position.x, request.pose.position.y, request.pose.position.z = VIEW_EYE_M
        w, x, y, z = look_at_quaternion(VIEW_EYE_M, VIEW_TARGET_M)
        request.pose.orientation.w, request.pose.orientation.x = w, x
        request.pose.orientation.y, request.pose.orientation.z = y, z
        self.camera_attempts += 1
        self.next_camera_request = now + CAMERA_RETRY_PERIOD_S
        # The reply only comes when the ~3 s camera animation ends; do not wait for it (see CAMERA_RETRY_PERIOD_S).
        self.node.request('/gui/move_to/pose', request, GUICamera, self.Boolean, 1)

    def _marker(self, markers, marker_id, kind, color, scale, points=(), position=None):
        from gz.msgs10.marker_pb2 import Marker
        marker = markers.marker.add()
        marker.ns = 'swarm_paths'
        marker.id = marker_id
        marker.action = Marker.ADD_MODIFY
        marker.type = kind
        marker.scale.x = marker.scale.y = marker.scale.z = scale
        for channel in (marker.material.ambient, marker.material.diffuse, marker.material.emissive):
            channel.r, channel.g, channel.b, channel.a = (*color, 1.0)
        for point in points:
            vector = marker.point.add()
            vector.x, vector.y, vector.z = map(float, point)
        if position is not None:
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, position)
        return marker

    def _send_overlay(self):
        """Trails and target balls for every drone, in one request."""
        from gz.msgs10.marker_pb2 import Marker
        from gz.msgs10.marker_v_pb2 import Marker_V
        markers = Marker_V()
        for k in range(len(self.ids)):
            color = drone_color(k)
            actual, desired = list(self.actual_trail[k].points), list(self.desired_trail[k].points)
            if len(actual) >= 2:
                self._marker(markers, 3 * k, Marker.LINE_STRIP, color, LINE_MARKER_SCALE, actual)
            if len(desired) >= 2:
                self._marker(markers, 3 * k + 1, Marker.LINE_STRIP, darker(color), LINE_MARKER_SCALE, desired)
            if self.target[k] is not None:
                self._marker(markers, 3 * k + 2, Marker.SPHERE, darker(color), TARGET_BALL_DIAMETER_M,
                             position=self.target[k])
        if markers.marker:
            # Measured: ~1 ms median, but ~5% wait for the window's next render frame and time out. The markers
            # still arrive, so a timeout is ignored; a closed window is detected by connected() instead.
            self.node.request('/marker_array', markers, Marker_V, self.Boolean, MARKER_TIMEOUT_MS)

    # ---------------------------------------------------------------- per frame
    def update(self, p, q, om, dt, desired=None):
        """Called by the viewer process with the newest plant state. `om` (rotor speeds) is not drawn."""
        self._send_poses(np.asarray(p, float), np.asarray(q, float))
        if not self.show_paths:
            return
        for k in range(len(self.ids)):
            self.actual_trail[k].track(p[k])
            if desired is not None and np.all(np.isfinite(desired[k])):
                self.desired_trail[k].track(desired[k])
                self.target[k] = np.array(desired[k], float)
        now = time.monotonic()
        if now >= self.next_overlay and self._window_available(now):
            self.next_overlay = now + OVERLAY_PERIOD_S
            self._send_overlay()

    def close(self):
        """Stop Gazebo (server and window) and remove the generated world file."""
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
            self.proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        try:
            os.remove(self.world_file)
        except OSError:
            pass
