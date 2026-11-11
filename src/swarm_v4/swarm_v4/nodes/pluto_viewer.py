"""Render-only viewers for the SDF plant. They never feed anything back into control.

  pybullet : PyBullet GUI, base_link.dae + 4 spinning rotor_N.dae from the supplied SDF.
  gazebo   : gz sim (Harmonic) world with N static copies of model://pluto_1_2; the true
             6-DoF pose is pushed with the set_pose_vector service.
"""
import os
import queue
import subprocess
import tempfile

import numpy as np

from .pluto_dynamics import quat_to_R
from ..viz.palette import PALETTE as _PALETTE, drone_color, darker
from ..viz.trails import TrailBuffer


def models_dir():
    from .pluto_dynamics import find_model_sdf
    sdf = find_model_sdf()
    if sdf is None:
        raise FileNotFoundError('pluto_1_2/model.sdf not found')
    return os.path.dirname(os.path.dirname(sdf))          # .../models


def make_viewer(kind, ids, swarm, show_paths=True, trail_len=150):
    """kind: pybullet | pybullet-direct (headless, for tests) | gazebo.
    show_paths / trail_len only apply to PyBullet (desired + actual trails and target balls)."""
    kind = {'bullet': 'pybullet', 'true': 'pybullet', 'gz': 'gazebo'}.get(kind, kind)
    if kind not in ('pybullet', 'pybullet-direct', 'gazebo'):
        raise ValueError(f'unknown viewer {kind!r} (use none|pybullet|gazebo)')
    return ProcessViewer(kind, ids, swarm, show_paths=show_paths, trail_len=trail_len)


def _viewer_main(kind, ids, swarm_state, show_paths, trail_len, fps, q, stop):
    """Body of the viewer PROCESS: build the GUI here and draw the newest state handed over by the plant."""
    import time
    import traceback
    from types import SimpleNamespace
    swarm = SimpleNamespace(**swarm_state)
    try:
        if kind == 'gazebo':
            inner = GazeboViewer(ids, swarm)
        else:
            inner = PyBulletViewer(ids, swarm, direct=(kind == 'pybullet-direct'),
                                   show_paths=show_paths, trail_len=trail_len)
    except Exception as e:                    # noqa: BLE001  (cosmetic: the simulation runs without a window)
        print(f'[pluto_viewer] disabled: {e}', flush=True)
        return
    last, errors = time.perf_counter(), 0
    try:
        while not stop.is_set():
            if not inner.connected():
                print('[pluto_viewer] window closed; the simulation keeps running', flush=True)
                break
            try:
                st = q.get(timeout=0.5)
            except queue.Empty:
                continue
            t0 = time.perf_counter()
            try:
                inner.update(st[0], st[1], st[2], t0 - last, st[3])
            except Exception:                 # noqa: BLE001
                errors += 1
                if errors == 1:               # report the first drawing error instead of failing silently
                    print('[pluto_viewer] drawing error (later ones are only counted):\n' + traceback.format_exc(),
                          flush=True)
            last = t0
            time.sleep(max(0.0, 1.0 / fps - (time.perf_counter() - t0)))
    finally:
        inner.close()


class ProcessViewer:
    """Runs the 3-D viewer in its own PROCESS (it used to be a thread inside the physics node).

      * Closing the window or losing the display (Xlib: "X connection to :0 broken") used to call exit() inside the
        plant and stop the whole simulation. Now only the viewer process ends; physics, sensors and the mission go on.
      * A slow GUI can never stall physics: the plant hands over at most the newest frame and never waits.
    """

    def __init__(self, kind, ids, swarm, show_paths=True, trail_len=150, fps=30.0):
        import multiprocessing as mp
        ctx = mp.get_context('spawn')
        self._q = ctx.Queue(maxsize=1)
        self._stop = ctx.Event()
        state = {'sdf': dict(swarm.sdf), 's': np.asarray(swarm.s, float)}
        self._proc = ctx.Process(target=_viewer_main, name='pluto-viewer', daemon=True,
                                 args=(kind, list(ids), state, bool(show_paths), int(trail_len), float(fps),
                                       self._q, self._stop))
        self._proc.start()
        self.dropped = 0
        self._closed_reported = False

    @property
    def alive(self):
        return self._proc.is_alive()

    def update(self, p, q, om, dt, desired=None):
        """desired: (n,3) positions the controller is currently told to fly to (NaN rows = none yet)."""
        if not self._proc.is_alive():
            if not self._closed_reported:
                self._closed_reported = True
                print(f'[pluto_viewer] 3-D window process ended (exit code {self._proc.exitcode}); '
                      f'the simulation keeps running', flush=True)
            return
        item = (np.array(p, float), np.array(q, float), np.array(om, float),
                None if desired is None else np.array(desired, float))
        try:
            self._q.put_nowait(item)
        except queue.Full:                    # viewer busy: replace the stale frame with the newest one
            try:
                self._q.get_nowait()
            except queue.Empty:
                pass
            try:
                self._q.put_nowait(item)
            except queue.Full:
                self.dropped += 1

    def stats(self):
        return {'viewer_alive': self._proc.is_alive(), 'viewer_exitcode': self._proc.exitcode,
                'viewer_frames_dropped': self.dropped}

    def close(self):
        self._stop.set()
        self._proc.join(timeout=2.0)
        if self._proc.is_alive():
            self._proc.terminate()
            self._proc.join(timeout=1.0)


class PyBulletViewer:
    """PyBullet window. Besides the drone bodies it can draw, per drone:
         bright line  = where the drone ACTUALLY went (true position)
         dark line    = the DESIRED path (the setpoints the controller was told to track)
         dark ball    = the desired position right now (the target the drone is chasing)
    """

    def __init__(self, ids, swarm, direct=False, show_paths=True, trail_len=150):
        import pybullet as pb
        import pybullet_data
        self.pb = pb
        self.ids = ids
        self.sw = swarm
        self.show_paths = bool(show_paths)
        self.trail_len = max(2, int(trail_len))
        self.cid = pb.connect(pb.DIRECT if direct else pb.GUI)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        pb.loadURDF('plane.urdf')
        pb.resetDebugVisualizerCamera(3.8, 45, -32, [0, 0, 0.85])
        mesh_dir = os.path.join(models_dir(), 'pluto_1_2', 'meshes')
        from .pluto_dynamics import find_model_sdf
        import xml.etree.ElementTree as ET
        root = ET.parse(find_model_sdf()).getroot()
        pose = {}
        for ln in root.iter('link'):
            pose[ln.get('name')] = [float(x) for x in ln.findtext('pose', '0 0 0 0 0 0').split()][:3]
        self.com = np.asarray(swarm.sdf.get('com_offset', np.zeros(3)), float)
        base_vis = pb.createVisualShape(pb.GEOM_MESH, fileName=os.path.join(mesh_dir, 'base_link.dae'))
        rot_vis = [pb.createVisualShape(pb.GEOM_MESH, fileName=os.path.join(mesh_dir, f'rotor_{i}.dae'))
                   for i in range(4)]
        self.bodies = []
        for k, d in enumerate(ids):
            body = pb.createMultiBody(
                baseMass=0, baseVisualShapeIndex=base_vis, basePosition=[0, 0, 0],
                linkMasses=[0] * 4, linkCollisionShapeIndices=[-1] * 4,
                linkVisualShapeIndices=rot_vis,
                linkPositions=[pose[f'rotor_{i}'] for i in range(4)],
                linkOrientations=[[0, 0, 0, 1]] * 4, linkInertialFramePositions=[[0, 0, 0]] * 4,
                linkInertialFrameOrientations=[[0, 0, 0, 1]] * 4, linkParentIndices=[0] * 4,
                linkJointTypes=[pb.JOINT_REVOLUTE] * 4, linkJointAxis=[[0, 0, 1]] * 4)
            self.bodies.append(body)
        self.angle = np.zeros((len(ids), 4))
        # slow-motion factor for rotor visual spin so it is visible at 30 fps
        self.spin_visual_scale = 0.02
        self.actual_trail = [TrailBuffer(self.trail_len) for _ in ids]
        self.desired_trail = [TrailBuffer(self.trail_len) for _ in ids]
        self.target_ball = []
        if self.show_paths:
            for k in range(len(ids)):
                vis = pb.createVisualShape(pb.GEOM_SPHERE, radius=0.035, rgbaColor=[*darker(drone_color(k)), 1.0])
                self.target_ball.append(pb.createMultiBody(baseMass=0, baseVisualShapeIndex=vis,
                                                           basePosition=[0, 0, -10]))   # parked until a target exists

    def connected(self):
        """False once the user closed the PyBullet window."""
        try:
            return bool(self.pb.isConnected(self.cid))
        except Exception:                     # noqa: BLE001
            return False

    def _extend_trail(self, trail, point, color, width):
        """Draw the new segment (if the point moved enough) and delete the segment that fell off the far end."""
        seg = trail.step(point)
        if seg is None:
            return
        item = self.pb.addUserDebugLine(seg[0].tolist(), seg[1].tolist(), list(color), lineWidth=width)
        old = trail.push_item(item)
        if old is not None:
            self.pb.removeUserDebugItem(old)

    def _draw_paths(self, p, desired):
        for k in range(len(self.ids)):
            col = drone_color(k)
            self._extend_trail(self.actual_trail[k], p[k], col, 3.0)
            if desired is not None and np.all(np.isfinite(desired[k])):
                self.pb.resetBasePositionAndOrientation(self.target_ball[k], desired[k].tolist(), [0, 0, 0, 1])
                self._extend_trail(self.desired_trail[k], desired[k], darker(col), 1.5)

    def update(self, p, q, om, dt, desired=None):
        pb = self.pb
        R = quat_to_R(q)
        self.angle += self.sw.s[None, :] * om * dt * self.spin_visual_scale
        for k, body in enumerate(self.bodies):
            origin = p[k] - R[k] @ self.com
            pb.resetBasePositionAndOrientation(body, origin.tolist(), [q[k, 1], q[k, 2], q[k, 3], q[k, 0]])
            for j in range(4):
                pb.resetJointState(body, j, float(self.angle[k, j]))
        if self.show_paths:
            self._draw_paths(p, desired)

    def close(self):
        try:
            self.pb.disconnect(self.cid)
        except Exception:
            pass


class GazeboViewer:
    WORLD = 'swarm'

    def __init__(self, ids, swarm, headless=False):
        from gz.transport13 import Node
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.boolean_pb2 import Boolean
        self.ids, self.sw = ids, swarm
        self.Pose_V, self.Boolean = Pose_V, Boolean
        self.node = Node()
        inc = []
        for k, d in enumerate(ids):
            inc.append(f'<include><uri>model://pluto_1_2</uri><name>{d}</name><static>true</static>'
                       f'<pose>{k*0.6:.3f} 0 1 0 0 0</pose></include>')
        world = f'''<?xml version="1.0"?>
<sdf version="1.8"><world name="{self.WORLD}">
<gravity>0 0 0</gravity>
<physics name="p" type="dart"><max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<light type="directional" name="sun"><direction>-0.3 0.3 -1</direction><diffuse>1 1 1 1</diffuse><cast_shadows>true</cast_shadows></light>
<model name="ground"><static>true</static><link name="l"><visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
<material><ambient>0.55 0.6 0.55 1</ambient><diffuse>0.55 0.6 0.55 1</diffuse></material></visual></link></model>
{''.join(inc)}
</world></sdf>'''
        self.world_file = os.path.join(tempfile.gettempdir(), 'pluto_swarm_world.sdf')
        with open(self.world_file, 'w') as f:
            f.write(world)
        env = dict(os.environ)
        env['GZ_SIM_RESOURCE_PATH'] = models_dir() + os.pathsep + env.get('GZ_SIM_RESOURCE_PATH', '')
        args = ['gz', 'sim', '-r', '-v', '1', self.world_file]
        if headless:
            args.insert(2, '-s')
        self.proc = subprocess.Popen(args, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.srv = f'/world/{self.WORLD}/set_pose_vector'
        self.com = np.asarray(swarm.sdf.get('com_offset', np.zeros(3)), float)

    def connected(self):
        return self.proc.poll() is None

    def update(self, p, q, om, dt, desired=None):          # `desired` (path overlay) is PyBullet-only
        from gz.msgs10.pose_pb2 import Pose
        req = self.Pose_V()
        R = quat_to_R(q)
        for k, d in enumerate(self.ids):
            o = p[k] - R[k] @ self.com
            ps = req.pose.add()
            ps.name = d
            ps.position.x, ps.position.y, ps.position.z = map(float, o)
            ps.orientation.w, ps.orientation.x = float(q[k, 0]), float(q[k, 1])
            ps.orientation.y, ps.orientation.z = float(q[k, 2]), float(q[k, 3])
        self.node.request(self.srv, req, self.Pose_V, self.Boolean, 200)

    def close(self):
        try:
            self.proc.terminate()
        except Exception:
            pass
