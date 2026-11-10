"""Render-only viewers for the SDF plant. They never feed anything back into control.

  pybullet : PyBullet GUI, base_link.dae + 4 spinning rotor_N.dae from the supplied SDF.
  gazebo   : gz sim (Harmonic) world with N static copies of model://pluto_1_2; the true
             6-DoF pose is pushed with the set_pose_vector service.
"""
import os
import subprocess
import tempfile

import numpy as np

from .pluto_dynamics import quat_to_R

_PALETTE = [(0.10, 0.42, 0.95), (0.92, 0.16, 0.16), (0.85, 0.35, 0.78), (0.05, 0.75, 0.78),
            (0.95, 0.60, 0.10), (0.35, 0.75, 0.25), (0.55, 0.25, 0.75), (0.25, 0.85, 0.55),
            (0.85, 0.85, 0.15), (0.45, 0.45, 0.45)]


def models_dir():
    from .pluto_dynamics import find_model_sdf
    sdf = find_model_sdf()
    if sdf is None:
        raise FileNotFoundError('pluto_1_2/model.sdf not found')
    return os.path.dirname(os.path.dirname(sdf))          # .../models


def make_viewer(kind, ids, swarm):
    if kind in ('pybullet', 'bullet', 'true'):
        return ThreadedViewer(lambda: PyBulletViewer(ids, swarm), swarm)
    if kind in ('gazebo', 'gz'):
        return ThreadedViewer(lambda: GazeboViewer(ids, swarm), swarm)
    raise ValueError(f'unknown viewer {kind!r} (use none|pybullet|gazebo)')


class ThreadedViewer:
    """Runs a viewer in its own thread so a slow GUI/gz service can never stall physics or sensors.

    The physics node only copies the latest state into a slot; the thread renders at most
    30 fps and silently drops frames when the GUI is slow (rendering is cosmetic).
    """

    def __init__(self, factory, swarm, fps=30.0):
        import threading
        self.sw = swarm
        self.fps = fps
        self._lock = threading.Lock()
        self._state = None
        self._stop = threading.Event()
        self.ms = []
        self.errors = 0
        self._factory = factory
        self._thread = threading.Thread(target=self._run, name='pluto-viewer', daemon=True)
        self._thread.start()

    def update(self, p, q, om, dt):
        with self._lock:
            self._state = (p.copy(), q.copy(), om.copy())

    def _run(self):
        import time
        try:
            inner = self._factory()           # created in this thread (PyBullet/GUI clients are thread-bound)
        except Exception as e:                # noqa: BLE001
            print(f'[pluto_viewer] disabled: {e}', flush=True)
            return
        last = time.perf_counter()
        while not self._stop.is_set():
            time.sleep(max(0.0, 1.0 / self.fps - 0.001))
            with self._lock:
                st, self._state = self._state, None
            if st is None:
                continue
            t0 = time.perf_counter()
            try:
                inner.update(st[0], st[1], st[2], t0 - last)
            except Exception:                 # noqa: BLE001
                self.errors += 1
            last = t0
            self.ms.append((time.perf_counter() - t0) * 1e3)
            del self.ms[:-300]
        inner.close()

    def stats(self):
        ms = list(self.ms)
        if not ms:
            return {'viewer_ms_p50': None, 'viewer_ms_p99': None, 'viewer_errors': self.errors}
        a = np.array(ms)
        return {'viewer_ms_p50': round(float(np.percentile(a, 50)), 1),
                'viewer_ms_p99': round(float(np.percentile(a, 99)), 1), 'viewer_errors': self.errors}

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2.0)


class PyBulletViewer:
    def __init__(self, ids, swarm, direct=False):
        import pybullet as pb
        import pybullet_data
        self.pb = pb
        self.ids = ids
        self.sw = swarm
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

    def update(self, p, q, om, dt):
        pb = self.pb
        R = quat_to_R(q)
        self.angle += self.sw.s[None, :] * om * dt * self.spin_visual_scale
        for k, body in enumerate(self.bodies):
            origin = p[k] - R[k] @ self.com
            pb.resetBasePositionAndOrientation(body, origin.tolist(), [q[k, 1], q[k, 2], q[k, 3], q[k, 0]])
            for j in range(4):
                pb.resetJointState(body, j, float(self.angle[k, j]))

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

    def update(self, p, q, om, dt):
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
