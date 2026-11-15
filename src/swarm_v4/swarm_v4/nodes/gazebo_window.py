"""Everything that talks to the Gazebo WINDOW: the drones' path trails and the initial camera view.

WHAT THIS FILE DOES:
  Draws, in the running Gazebo window, one bright line per drone (where it actually went) and one dark line (the path
  it was told to follow), and points the window's camera at the arena once. It never touches the drone poses.

WHY A SEPARATE PROCESS:
  The window answers marker requests on its own schedule. Measured with the GPU renderer, about half of them take
  100 ms or more, and gz's Python binding holds the GIL while a request waits, so nothing else in that Python process
  can run meanwhile, not even other threads. Sent from the pose loop (or from a thread next to it), they cut the rate
  at which drones were moved from 30 Hz to 4-12 Hz. So they are sent from a helper process of their own.

HOW IT WORKS:
  WindowOverlay (used by GazeboViewer) starts the helper, `python -m swarm_v4.nodes.gazebo_window`, and hands it the
  newest trails by atomically replacing one small file: no pipe that could fill up and block, and anything the helper
  did not pick up in time is simply replaced. The helper (run_window_painter) waits for the window's marker and camera
  services to appear (the window starts several seconds after the server), places the camera once, and sends every
  new set of trails as one marker request. It exits when its parent does.
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from types import SimpleNamespace

# Where the window's camera starts: behind one arena corner, looking at the hover height above the origin.
VIEW_EYE_M = (-3.6, -4.4, 3.4)
VIEW_TARGET_M = (0.0, 0.0, 0.6)
# Window services the painter needs: markers, and moving the camera.
WINDOW_SERVICES = ('/marker_array', '/gui/move_to/pose')
# How often to look again for those services while they are not there yet (seconds).
SERVICE_RETRY_PERIOD_S = 2.0
# Moving the camera is animated (~3 s) and the service only answers when the animation ends, so the request is not
# waited for: arrival is confirmed from the camera pose the window publishes instead.
CAMERA_RETRY_PERIOD_S = 6.0
CAMERA_MAX_ATTEMPTS = 3
CAMERA_IN_PLACE_TOL_M = 0.05
# Gazebo applies a marker's scale to the whole line strip (not to its width), so line markers must keep scale 1.
LINE_MARKER_SCALE = 1.0
# A marker request that is not answered within this time is given up on (the markers usually still arrive).
MARKER_TIMEOUT_MS = 300
# How often the helper looks for new trails (seconds).
POLL_PERIOD_S = 0.05
# Marker ids: two per drone.
ACTUAL_TRAIL_ID, DESIRED_TRAIL_ID, IDS_PER_DRONE = 0, 1, 2


@dataclass(frozen=True)
class DroneTrails:
    """One drone's drawn paths. Colours are RGB 0..1, points are (x, y, z) in metres."""
    actual_color: tuple
    desired_color: tuple
    actual_points: tuple
    desired_points: tuple


def encode_trails(trails) -> str:
    """Trails as JSON text (the file the helper reads)."""
    return json.dumps([{'actual_color': t.actual_color, 'desired_color': t.desired_color,
                        'actual_points': t.actual_points, 'desired_points': t.desired_points} for t in trails])


def decode_trails(text: str) -> tuple:
    """Inverse of encode_trails."""
    return tuple(DroneTrails(tuple(item['actual_color']), tuple(item['desired_color']),
                             tuple(tuple(p) for p in item['actual_points']),
                             tuple(tuple(p) for p in item['desired_points'])) for item in json.loads(text))


def look_at_quaternion(eye, target):
    """(w, x, y, z) that turns a Gazebo camera (looking along +X, Z up) at eye towards target."""
    dx, dy, dz = (float(t) - float(e) for t, e in zip(target, eye))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))        # positive pitch tilts +X downwards
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return cp * cy, -sp * sy, sp * cy, cp * sy


# ----------------------------------------------------------------------------------------------
# The helper process
# ----------------------------------------------------------------------------------------------
class WindowPainter:
    """Draws trails and places the camera. Lives in the helper process; single-threaded on purpose."""

    def __init__(self):
        # Imported in this order: importing gz message modules before the transport node exists produced
        # "No message class registered" errors in testing.
        from gz.transport13 import Node
        self.node = Node()
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.gui_camera_pb2 import GUICamera
        from gz.msgs10.marker_pb2 import Marker
        from gz.msgs10.marker_v_pb2 import Marker_V
        from gz.msgs10.pose_pb2 import Pose
        self.messages = SimpleNamespace(Boolean=Boolean, GUICamera=GUICamera, Marker=Marker, Marker_V=Marker_V)
        self.node.subscribe(Pose, '/gui/camera/pose', self._on_window_camera)
        self.window_ready = False
        self.camera_placed = False
        self.camera_attempts = 0
        self.window_camera_position = None
        self._next_service_check = 0.0
        self._next_camera_request = 0.0

    def _on_window_camera(self, pose):
        """gz transport callback: where the window's camera is now."""
        self.window_camera_position = (pose.position.x, pose.position.y, pose.position.z)

    def window_up(self) -> bool:
        """True once the window serves markers and camera moves; looked up at most every SERVICE_RETRY_PERIOD_S."""
        if self.window_ready:
            return True
        now = time.monotonic()
        if now < self._next_service_check:
            return False
        self._next_service_check = now + SERVICE_RETRY_PERIOD_S
        services = set(self.node.service_list())
        self.window_ready = all(service in services for service in WINDOW_SERVICES)
        return self.window_ready

    def place_camera(self):
        """Aim the window's camera at the arena, once. Confirmed from the pose the window reports, retried only a few
        times, and never again after it arrived (so it never fights a user who moves the view)."""
        if self.camera_placed:
            return
        position = self.window_camera_position
        if position is not None and math.dist(position, VIEW_EYE_M) < CAMERA_IN_PLACE_TOL_M:
            self.camera_placed = True
            return
        now = time.monotonic()
        if now < self._next_camera_request or self.camera_attempts >= CAMERA_MAX_ATTEMPTS:
            return
        request = self.messages.GUICamera()
        request.pose.position.x, request.pose.position.y, request.pose.position.z = VIEW_EYE_M
        w, x, y, z = look_at_quaternion(VIEW_EYE_M, VIEW_TARGET_M)
        request.pose.orientation.w, request.pose.orientation.x = w, x
        request.pose.orientation.y, request.pose.orientation.z = y, z
        self.camera_attempts += 1
        self._next_camera_request = now + CAMERA_RETRY_PERIOD_S
        self.node.request('/gui/move_to/pose', request, self.messages.GUICamera, self.messages.Boolean, 1)

    def send_trails(self, trails):
        """All drones' trails in one request. Measured: a timeout does not mean the markers were lost."""
        markers = self.messages.Marker_V()
        for index, trail in enumerate(trails):
            first_id = IDS_PER_DRONE * index
            if len(trail.actual_points) >= 2:
                self._add_line_strip(markers, first_id + ACTUAL_TRAIL_ID, trail.actual_color, trail.actual_points)
            if len(trail.desired_points) >= 2:
                self._add_line_strip(markers, first_id + DESIRED_TRAIL_ID, trail.desired_color, trail.desired_points)
        if markers.marker:
            self.node.request('/marker_array', markers, self.messages.Marker_V, self.messages.Boolean,
                              MARKER_TIMEOUT_MS)

    def _add_line_strip(self, markers, marker_id, color, points):
        marker = markers.marker.add()
        marker.ns = 'swarm_paths'
        marker.id = marker_id
        marker.action = self.messages.Marker.ADD_MODIFY
        marker.type = self.messages.Marker.LINE_STRIP
        marker.scale.x = marker.scale.y = marker.scale.z = LINE_MARKER_SCALE
        for channel in (marker.material.ambient, marker.material.diffuse, marker.material.emissive):
            channel.r, channel.g, channel.b, channel.a = (*color, 1.0)
        for point in points:
            vector = marker.point.add()
            vector.x, vector.y, vector.z = map(float, point)


def run_window_painter(trails_file: str, parent_pid: int):
    """Helper process body: paint every new set of trails found in `trails_file` until the parent exits."""
    painter = WindowPainter()
    last_seen = None
    trails = None
    while os.getppid() == parent_pid:
        try:
            stamp = os.stat(trails_file).st_mtime_ns
        except OSError:
            stamp = None
        if stamp is not None and stamp != last_seen:
            last_seen = stamp
            try:
                with open(trails_file) as handle:
                    trails = decode_trails(handle.read())
            except (OSError, ValueError, KeyError):
                trails = None                  # half-written or unreadable: wait for the next one
            else:
                if painter.window_up():
                    painter.send_trails(trails)
        if painter.window_up():
            painter.place_camera()
        time.sleep(POLL_PERIOD_S)


# ----------------------------------------------------------------------------------------------
# The viewer's side
# ----------------------------------------------------------------------------------------------
class WindowOverlay:
    """Starts the helper process and hands it the newest trails (see the module docstring)."""

    def __init__(self, log_file: str | None = None):
        self.trails_file = os.path.join(tempfile.gettempdir(), f'pluto_trails_{os.getpid()}_{id(self):x}.json')
        self.log_file = log_file
        self.process = None
        self._start()

    def _start(self):
        # The helper must find swarm_v4 wherever this process found it (installed, or put on the path by a test runner).
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(p for p in sys.path if p))
        log = open(self.log_file, 'a') if self.log_file else subprocess.DEVNULL
        try:
            self.process = subprocess.Popen(
                [sys.executable, '-W', 'ignore', '-m', 'swarm_v4.nodes.gazebo_window', self.trails_file,
                 str(os.getpid())], env=env, stdout=log, stderr=log)
        finally:
            if self.log_file:
                log.close()

    def submit(self, trails):
        """Hand over the newest trails: written to a temporary file that then replaces the real one in one step."""
        temporary = self.trails_file + '.tmp'
        with open(temporary, 'w') as handle:
            handle.write(encode_trails(trails))
        os.replace(temporary, self.trails_file)

    def reset(self):
        """The window was restarted: start a fresh helper, which waits for the new window and places its camera."""
        self._stop()
        self._start()

    def _stop(self):
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
        for path in (self.trails_file, self.trails_file + '.tmp'):
            try:
                os.remove(path)
            except OSError:
                pass

    def close(self):
        self._stop()


if __name__ == '__main__':
    run_window_painter(sys.argv[1], int(sys.argv[2]))
