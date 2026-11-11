"""run_v4_mission.sh must reject bad options immediately, before the slow colcon build."""
import os
import subprocess

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(ROOT, 'run_v4_mission.sh')


def run(*args):
    return subprocess.run(['bash', SCRIPT, *args], capture_output=True, text=True, timeout=30)


def test_help_lists_the_new_flags():
    r = run('--help')
    assert r.returncode == 0
    for flag in ('--drones', '--speed', '--paths', '--trail', '--rviz', '--no-gui'):
        assert flag in r.stdout


@pytest.mark.parametrize('args,msg', [
    (('--drones', '0'), '1..10'),
    (('--drones', '11'), '1..10'),
    (('--drones', 'abc'), '1..10'),
    (('-n', '-3'), '1..10'),
    (('--speed', 'fast'), '--speed'),
    (('--speed', '3x'), '0.05x'),
    (('--speed', '0x'), '0.05x'),
    (('--trail', 'x'), '--trail'),
    (('--bogus',), 'unknown option'),
    (('--drones',), 'needs a value'),
])
def test_bad_options_fail_fast_with_a_clear_message(args, msg):
    r = run(*args)
    assert r.returncode == 2, (r.stdout, r.stderr)
    assert msg in r.stderr
    assert 'Building workspace' not in r.stdout                  # never reached the build
