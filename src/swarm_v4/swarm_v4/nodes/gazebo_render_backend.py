"""Which renderer Gazebo uses: the GPU when it can, the CPU when it must.

WHAT THIS FILE DOES:
  On WSL2 Gazebo (Ogre) renders on the CPU ("llvmpipe") unless told otherwise: the off-screen renderer does not pick the
  GPU by itself. Measured with 10 drones on an RTX 3050 laptop:
        CPU (default)  ~9 fps,  2.3 CPU cores busy
        GPU            ~75 fps, 0.8 CPU cores busy
  This module decides the renderer and returns the environment variables that select it.

HOW IT WORKS:
  The GPU path is Mesa's "d3d12" driver, which runs OpenGL on the Windows GPU through /dev/dxg (WSL2 GPU passthrough).
  choose_render_backends() returns the renderers to try, in order:
        GPU, GPU again, CPU
  because Gazebo occasionally dies while starting on the D3D12 driver (seen twice while testing, always inside
  libd3d12core.so during renderer creation and never later). GazeboViewer moves on to the next entry when that happens,
  so a bad start costs a few seconds instead of the window.

  Settings (environment variables):
      SWARM_GAZEBO_GPU=0 | off | software   always render on the CPU
      SWARM_GAZEBO_GPU_ADAPTER=<name>       GPU to use, as a part of its name (default NVIDIA: a laptop's discrete GPU
                                            wins over integrated graphics; a name that matches nothing makes Mesa use
                                            its default adapter)
  Anything the user chose (GALLIUM_DRIVER, LIBGL_ALWAYS_SOFTWARE, MESA_LOADER_DRIVER_OVERRIDE) is respected and no GPU is
  forced. Outside WSL2 nothing is changed: a native Linux desktop already renders on its own GPU driver.
"""
from __future__ import annotations

import glob
import os
from dataclasses import dataclass, field

SETTING_GPU = 'SWARM_GAZEBO_GPU'
SETTING_ADAPTER = 'SWARM_GAZEBO_GPU_ADAPTER'
DEFAULT_ADAPTER = 'NVIDIA'
OFF_VALUES = ('0', 'off', 'false', 'no', 'software', 'cpu')
# Variables a user sets to choose a renderer themselves.
USER_CHOICE_VARIABLES = ('GALLIUM_DRIVER', 'LIBGL_ALWAYS_SOFTWARE', 'MESA_LOADER_DRIVER_OVERRIDE')
# WSL2 exposes the Windows GPU to Linux through this device.
WSL_GPU_DEVICE = '/dev/dxg'
# Where Mesa's D3D12 driver lives on Debian / Ubuntu.
D3D12_DRIVER_PATTERNS = ('/usr/lib/*/dri/d3d12_dri.so', '/usr/lib64/dri/d3d12_dri.so', '/usr/lib/dri/d3d12_dri.so')
# How many times the GPU is tried before giving up on it.
GPU_ATTEMPTS = 2


@dataclass(frozen=True)
class RenderBackend:
    """A renderer choice: a name for the log and the variables that select it."""
    name: str
    environment: dict = field(default_factory=dict)


# What the system would do on its own (native Linux: the machine's own GPU driver).
SYSTEM_DEFAULT = RenderBackend('system default')
# What the user configured in their environment.
USER_CONFIGURED = RenderBackend('user-configured (GALLIUM_DRIVER / LIBGL_ALWAYS_SOFTWARE / MESA_LOADER_DRIVER_OVERRIDE)')
# CPU rendering, forced: always works, but slow.
SOFTWARE = RenderBackend('CPU (software llvmpipe)', {'LIBGL_ALWAYS_SOFTWARE': '1'})


def gpu_backend(adapter: str) -> RenderBackend:
    """Mesa D3D12 on the Windows GPU whose name contains `adapter`."""
    return RenderBackend(f'GPU (Mesa D3D12, adapter "{adapter}")',
                         {'GALLIUM_DRIVER': 'd3d12', 'MESA_D3D12_DEFAULT_ADAPTER_NAME': adapter})


def wsl_gpu_available(device_exists=os.path.exists, glob_files=glob.glob) -> bool:
    """True on WSL2 with GPU passthrough and Mesa's D3D12 driver installed."""
    return bool(device_exists(WSL_GPU_DEVICE)) and any(glob_files(pattern) for pattern in D3D12_DRIVER_PATTERNS)


def choose_render_backends(environ=None, gpu_available: bool | None = None) -> list[RenderBackend]:
    """Renderers to try, in order. `environ` and `gpu_available` exist so this can be tested anywhere."""
    environ = os.environ if environ is None else environ
    if str(environ.get(SETTING_GPU, '')).strip().lower() in OFF_VALUES:
        return [SOFTWARE]
    if any(environ.get(name) for name in USER_CHOICE_VARIABLES):
        return [USER_CONFIGURED]
    if gpu_available is None:
        gpu_available = wsl_gpu_available()
    if not gpu_available:
        return [SYSTEM_DEFAULT]
    adapter = str(environ.get(SETTING_ADAPTER, '')).strip() or DEFAULT_ADAPTER
    return [gpu_backend(adapter)] * GPU_ATTEMPTS + [SOFTWARE]
