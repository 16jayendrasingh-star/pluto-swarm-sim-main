"""Gazebo window (nodes/gazebo_viewer.py): world file, camera aim, and a live round trip when Gazebo is installed."""
import math
import os
import shutil
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from swarm_v4.nodes.gazebo_viewer import GazeboScene, build_world_sdf, look_at_quaternion
from swarm_v4.planner.models import PlannerConfig


def visual_names(root):
    return {v.get('name') for v in root.iter('visual')}


def test_world_has_every_drone_the_arena_the_origin_and_the_camera():
    ids = ['D1', 'D2', 'D3']
    root = ET.fromstring(build_world_sdf(ids, GazeboScene(camera_height_m=4.2)))
    includes = root.findall('./world/include')
    assert [inc.findtext('name') for inc in includes] == ids
    assert all(inc.findtext('static') == 'true' for inc in includes)          # Gazebo must not simulate them
    assert root.findtext('./world/gravity').split() == ['0', '0', '0']
    names = visual_names(root)
    for edge in ('south', 'north', 'west', 'east'):
        assert f'arena_edge_{edge}' in names and f'flight_limit_{edge}' in names
    assert {'axis_x', 'axis_y', 'axis_z', 'camera_body', 'camera_to_origin'} <= names
    camera = next(v for v in root.iter('visual') if v.get('name') == 'camera_body')
    assert [float(x) for x in camera.findtext('pose').split()[:3]] == [0.0, 0.0, 4.2]


def test_arena_outline_matches_the_planner_arena():
    cfg = PlannerConfig()
    root = ET.fromstring(build_world_sdf(['D1']))
    poses = {v.get('name'): [float(x) for x in v.findtext('pose').split()[:3]]
             for v in root.iter('visual') if v.find('pose') is not None}
    assert poses['arena_edge_east'][0] == pytest.approx(cfg.x_max)
    assert poses['arena_edge_south'][1] == pytest.approx(cfg.y_min)
    assert poses['flight_limit_west'][0] == pytest.approx(cfg.x_min + cfg.boundary_margin)


def rotate(q, v):
    w, x, y, z = q
    u = np.array([x, y, z])
    v = np.asarray(v, float)
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)


@pytest.mark.parametrize('eye,target', [((-5, -6, 4.6), (0, 0, 0.7)), ((3, 0, 1), (0, 0, 1)),
                                        ((0, 4, 2), (1, -1, 0)), ((1, 1, 8), (1.2, 1.1, 0))])
def test_look_at_points_the_camera_axis_at_the_target(eye, target):
    q = look_at_quaternion(eye, target)
    assert math.isclose(sum(c * c for c in q), 1.0, rel_tol=1e-9)
    forward = rotate(q, (1, 0, 0))
    wanted = np.subtract(target, eye) / np.linalg.norm(np.subtract(target, eye))
    assert np.allclose(forward, wanted, atol=1e-9)
    assert abs(rotate(q, (0, 1, 0))[2]) < 1e-9                               # no roll: horizon stays level


# ------------------------------------------------------------------------------------- live, needs Gazebo
def gazebo_available():
    if shutil.which('gz') is None:
        return False
    try:
        import gz.msgs10       # noqa: F401
        import gz.transport13  # noqa: F401
    except ImportError:
        return False
    return True


@pytest.mark.skipif(not gazebo_available(), reason='Gazebo Harmonic (gz) and its Python bindings are not installed')
def test_gazebo_follows_the_plant_and_stops_cleanly():
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    from swarm_v4.nodes.gazebo_viewer import GazeboViewer
    from swarm_v4.nodes.v4_plant_node import _ViewerAdapter

    seen = {}
    listener = Node()
    listener.subscribe(Pose_V, '/world/swarm/pose/info',
                       lambda msg: seen.update({p.name: (p.position.x, p.position.y, p.position.z) for p in msg.pose}))
    viewer = GazeboViewer(['D1', 'D2'], _ViewerAdapter(2), headless=True)
    try:
        wanted = np.array([[1.25, -0.5, 0.9], [-1.0, 0.75, 0.4]])
        quats = np.tile([1.0, 0, 0, 0], (2, 1))
        deadline = time.time() + 60
        while time.time() < deadline:
            assert viewer.connected(), f'gz sim exited, see {viewer.log_file}'
            viewer.update(wanted, quats, np.zeros((2, 4)), 1 / 30, desired=wanted + 0.1)
            if all(d in seen and np.allclose(seen[d], wanted[k], atol=1e-6) for k, d in enumerate(['D1', 'D2'])):
                break
            time.sleep(0.1)
        else:
            pytest.fail(f'Gazebo never reported the commanded poses (last: {seen})')
        assert viewer.desired_trail[0].points                                   # overlay state is kept headless too
    finally:
        viewer.close()
    assert not viewer.connected()
    assert not os.path.exists(viewer.world_file)
