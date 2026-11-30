"""camera_mode switch: rgbd (default) must build the unchanged pipeline, rgb the RGB-only one, same interfaces."""
import importlib.util
import os
import subprocess

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCRIPT = os.path.join(ROOT, 'run_v4_mission.sh')
LAUNCH = os.path.join(ROOT, 'src', 'swarm_v4', 'launch', 'v4_mission.launch.py')

launch = pytest.importorskip('launch')


def load_launch():
    spec = importlib.util.spec_from_file_location('v4_mission_launch', LAUNCH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build(camera_mode=None, **extra):
    """Run the launch file's _start() with the declared defaults and return the Node actions it creates."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    mod = load_launch()
    ctx = LaunchContext()
    ld = mod.generate_launch_description()
    for a in ld.entities:
        if isinstance(a, DeclareLaunchArgument):
            default = ''.join(getattr(t, 'text', '') for t in (a.default_value or []))
            ctx.launch_configurations[a.name] = default
    if camera_mode is not None:
        ctx.launch_configurations['camera_mode'] = camera_mode
    ctx.launch_configurations['gui'] = 'false'
    ctx.launch_configurations.update(extra)
    actions = mod._start(ctx)
    from launch_ros.actions import Node
    nodes = [a for a in actions if isinstance(a, Node)]
    return {n._Node__node_executable: n for n in nodes}


def execs(camera_mode=None):
    return set(build(camera_mode))


def test_default_is_the_unchanged_rgbd_pipeline():
    e = execs()
    assert {'v4_perception_node', 'estimator_node', 'v4_rgbd_camera_node'} <= e
    assert not {'v4_rgb_perception_node', 'rgb_estimator_node'} & e
    assert execs('rgbd') == e


def test_rgb_mode_swaps_exactly_perception_and_estimator():
    d, r = execs('rgbd'), execs('rgb')
    assert d - r == {'v4_perception_node', 'estimator_node'}
    assert r - d == {'v4_rgb_perception_node', 'rgb_estimator_node'}
    # planner / executive / supervisor / controller / camera / plant are the same nodes in both modes
    assert {'v4_executive_node', 'v4_supervisor_node', 'controller_node', 'v4_plant_node', 'clock_sync_node',
            'v4_rgbd_camera_node'} <= (d & r)


def _params(node):
    out = {}
    for p in node._Node__parameters:
        if isinstance(p, dict):
            out.update({''.join(getattr(t, 'text', str(t)) for t in k) if isinstance(k, tuple) else str(k): v
                        for k, v in p.items()})
    return out


def test_rgbd_parameters_are_untouched():
    nodes = build('rgbd')
    est = _params(nodes['estimator_node'])
    assert est['v4_mode'] is True and est['ready_max_xy_age_s'] == 0.25
    assert 'max_sigma_m' not in _params(nodes['controller_node'])
    assert 'sigma_axes' not in _params(nodes['controller_node'])
    assert 'preflight_max_sigma_m' not in _params(nodes['v4_executive_node'])
    assert 'planner_sigma_axes' not in _params(nodes['v4_executive_node'])


def test_rgb_mode_sets_honest_sigma_gates_only_where_needed():
    nodes = build('rgb')
    assert _params(nodes['controller_node'])['max_sigma_m'] == pytest.approx(0.05)
    assert str(_params(nodes['controller_node'])['sigma_axes']).split()[0].strip("(<>)") != ''
    assert _params(nodes['v4_executive_node'])['preflight_max_sigma_m'] == pytest.approx(0.04)
    axes = _params(nodes['v4_executive_node'])['planner_sigma_axes']
    axes = ''.join(getattr(t, 'text', str(t)) for t in axes) if isinstance(axes, tuple) else axes
    assert axes.split()[0] == 'xy'          # launch stores strings as YAML text


def test_invalid_mode_is_rejected_by_launch():
    with pytest.raises(ValueError):
        build('bogus')


def run(*args, env=None):
    e = dict(os.environ, **(env or {}))
    return subprocess.run(['bash', SCRIPT, *args], capture_output=True, text=True, timeout=30, env=e)


def test_script_rejects_bad_camera_mode_before_building():
    r = run('--camera-mode', 'lidar')
    assert r.returncode == 2 and 'rgbd or rgb' in r.stderr
    assert 'Building workspace' not in r.stdout


def test_script_help_documents_the_flag_and_env():
    out = run('--help').stdout
    assert '--camera-mode' in out and 'CAMERA_MODE' in out


def test_env_var_default_is_validated_too():
    r = run('--drones', '4', env={'CAMERA_MODE': 'nope'})
    assert r.returncode == 2
