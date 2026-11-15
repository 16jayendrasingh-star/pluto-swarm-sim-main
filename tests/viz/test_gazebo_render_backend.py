"""Which renderer Gazebo gets (nodes/gazebo_render_backend.py). Pure logic: no Gazebo, GPU or WSL needed."""
from swarm_v4.nodes.gazebo_render_backend import (DEFAULT_ADAPTER, GPU_ATTEMPTS, SOFTWARE, SYSTEM_DEFAULT,
                                                  USER_CONFIGURED, choose_render_backends, wsl_gpu_available)


def names(backends):
    return [backend.name for backend in backends]


def test_gpu_is_tried_first_then_the_cpu():
    backends = choose_render_backends({}, gpu_available=True)
    assert len(backends) == GPU_ATTEMPTS + 1
    assert all(b.environment['GALLIUM_DRIVER'] == 'd3d12' for b in backends[:GPU_ATTEMPTS])
    assert backends[-1] is SOFTWARE
    assert backends[0].environment['MESA_D3D12_DEFAULT_ADAPTER_NAME'] == DEFAULT_ADAPTER


def test_the_adapter_can_be_chosen():
    backends = choose_render_backends({'SWARM_GAZEBO_GPU_ADAPTER': ' Intel '}, gpu_available=True)
    assert backends[0].environment['MESA_D3D12_DEFAULT_ADAPTER_NAME'] == 'Intel'
    assert 'Intel' in backends[0].name


def test_the_cpu_fallback_really_forces_software():
    assert SOFTWARE.environment == {'LIBGL_ALWAYS_SOFTWARE': '1'}
    assert 'GALLIUM_DRIVER' not in SOFTWARE.environment


def test_gpu_can_be_switched_off():
    for value in ('0', 'off', 'OFF', 'false', 'software', ' cpu '):
        assert choose_render_backends({'SWARM_GAZEBO_GPU': value}, gpu_available=True) == [SOFTWARE]


def test_off_beats_everything_else():
    environ = {'SWARM_GAZEBO_GPU': '0', 'GALLIUM_DRIVER': 'zink'}
    assert choose_render_backends(environ, gpu_available=True) == [SOFTWARE]


def test_a_renderer_the_user_chose_is_left_alone():
    for variable in ('GALLIUM_DRIVER', 'LIBGL_ALWAYS_SOFTWARE', 'MESA_LOADER_DRIVER_OVERRIDE'):
        assert choose_render_backends({variable: 'x'}, gpu_available=True) == [USER_CONFIGURED]
    assert USER_CONFIGURED.environment == {}                    # adds nothing to the user's environment


def test_without_wsl_gpu_the_system_decides():
    assert choose_render_backends({}, gpu_available=False) == [SYSTEM_DEFAULT]
    assert SYSTEM_DEFAULT.environment == {}


def test_wsl_gpu_needs_both_the_device_and_the_driver():
    driver = ['/usr/lib/x86_64-linux-gnu/dri/d3d12_dri.so']
    assert wsl_gpu_available(lambda path: True, lambda pattern: driver)
    assert not wsl_gpu_available(lambda path: False, lambda pattern: driver)      # no /dev/dxg
    assert not wsl_gpu_available(lambda path: True, lambda pattern: [])           # Mesa without the D3D12 driver
