#!/usr/bin/env python3
"""Live 3-D web dashboard (mission-control UI) for the swarm_v4 stack. READ-ONLY observer of the ROS graph.

  ros2 run swarm_v4 dashboard_node --ros-args -p mode:=hardware            # beside hardware_mission.launch.py
  ros2 run swarm_v4 dashboard_node --ros-args -p mode:=sim                 # judge sandbox (launches the simulation)
  open http://<this machine>:8085/

Two strictly separated modes (`mode` parameter, default 'hardware'):
  hardware  observe only. POST /api/sim/* answers 403, the page hides every sim control. The node publishes NOTHING.
            With -p control:=true (2026-12-02): also LAUNCH (1-4 drones, circle | line, as the documented one-line
            hardware command), LAND (/swarm/supervisor_request land), KILL (/swarm/arm_cmd disarm-all + tools/
            emergency_disarm.py direct TCP, as ./kill.sh) and STOP (refused while a drone is armed). Binds to
            127.0.0.1 unless -p host:= is given. The launched mission survives a dashboard exit (own session, log file).
            GET /camera.jpg: the D455 tracker window image (camera_jpeg file written by run_d455_tracker.sh).
  sim       additionally starts / stops ONE `ros2 launch swarm_v4 v4_mission.launch.py gui:=false log:=false ...`
            child in its own process group (killed with SIGTERM, SIGKILL after 3 s, on stop and on node shutdown).
            Safety: refuses to run on ROS_DOMAIN_ID 42 (live flights: a simulated executive would publish
            /swarm/arm_cmd into the real bridge) and refuses to start while pluto_bridge_node / hardware_mission runs.

Inputs (all BEST_EFFORT, depth 1 so the UI never back-pressures the 50 Hz loops), per drone D1..D10:
  /swarm/Dn/estimated_state (Odometry), /swarm/Dn/heading (Vector3Stamped z = yaw), /swarm/Dn/telemetry (JSON),
  /swarm/Dn/estimator_health (JSON), /swarm/Dn/ground_truth_rpy (Vector3Stamped, simulation only)
and swarm-wide /swarm/desired_trajectory, /swarm/mission_status, /swarm/formation_status, /swarm/supervisor_status,
/swarm/control_status. JSON topics are stored raw and parsed only when a snapshot is built (10 Hz).

HTTP (stdlib http.server, one thread per client):
  GET  /                 dashboard page (src/swarm_v4/dashboard/index.html, else share/swarm_v4/dashboard)
  GET  /vendor/<file>    three.min.js, OrbitControls.js, ColladaLoader.js (vendored three r147, no CDN)
  GET  /models/<file>    pluto_1_2 meshes (base_link.dae, rotor_0..3.dae)
  GET  /stream           text/event-stream, one JSON snapshot every 100 ms
  GET  /api/config | /api/snapshot | /api/scenarios | /api/sim/log | /overlay.jpg (proxy of overlay_url)
  POST /api/sim/start | /api/sim/stop  (403 in hardware mode)
  GET  /camera.jpg (hardware) | /api/hw/status | /api/hw/log      POST /api/hw/launch|land|kill|stop|battery (control:=true)

The node always runs on the wall clock (use_sim_time forced False): the stream never stalls while a simulation is
paused (VisionPacer), booting or stopped. Ages use time.monotonic().
"""
from __future__ import annotations

import atexit
import copy
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

MAX_DRONES = 10
DRONE_IDS = [f'D{i}' for i in range(1, MAX_DRONES + 1)]
STALE_S = 1.5                 # a drone is shown only if its estimate arrived within this many seconds
TARGET_STALE_S = 0.5          # desired_trajectory entries older than this are not drawn / not scored
STREAM_HZ = 10.0
WAVE_SPEED_LIMIT_MPS = 0.50   # judge rule: peak vertical wave speed 2*pi*A/T
Z_BOUNDS = (0.42, 2.18)       # built-in controller geofence height (controller.core.Config min/max_xyz)
DEFAULT_GEOFENCE = ((-2.78, -2.78, 0.42), (2.78, 2.78, 2.18))
DEFAULT_ARENA_HALF = 3.0      # planner.models.PlannerConfig x/y_min/max
FLIGHT_DOMAIN_ID = '42'       # CLAUDE.md: live flights run on ROS_DOMAIN_ID=42
KILL_GRACE_S = 3.0
VENDOR_FILES = ('three.min.js', 'OrbitControls.js', 'ColladaLoader.js')
MODEL_FILES = ('base_link.dae', 'rotor_0.dae', 'rotor_1.dae', 'rotor_2.dae', 'rotor_3.dae')
# launch arguments a scenario may set (tools/scenario.py LAUNCH_ARGS; all declared in v4_mission.launch.py)
SCENARIO_LAUNCH_ARGS = {'link_delay_s', 'link_jitter_s', 'link_loss_prob', 'mass_scale', 'hover_rc_bias',
                        'motor_tau_scale', 'wind_x', 'wind_y', 'gust_sd_mps', 'hide_camera', 'camera_hz',
                        'camera_latency_s', 'camera_height_m', 'hfov_deg', 'real_time_factor', 'baro_report_sigma_m',
                        'heading_zero', 'max_seconds', 'render_workers'}
UI_LAUNCH_ARGS = {'wind_x', 'wind_y', 'gust_sd_mps', 'max_seconds'}    # the drawer's values win over a preset's
NOMINAL = 'Nominal'


# ====================================================================================================== paths
def _here() -> Path:
    return Path(__file__).resolve()


def package_root() -> Path:
    """src/swarm_v4 (this file is src/swarm_v4/swarm_v4/nodes/dashboard_node.py; symlink-install resolves here)."""
    return _here().parents[2]


def _share_dir() -> Path | None:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('swarm_v4'))
    except Exception:  # noqa: BLE001  (no ROS environment / package not installed)
        return None


def find_dir(*parts) -> Path | None:
    """Source tree first (edits apply without a rebuild, as for the configs), then the installed share dir."""
    cands = [package_root().joinpath(*parts)]
    share = _share_dir()
    if share is not None:
        cands.append(share.joinpath(*parts))
    for c in cands:
        if c.is_dir():
            return c
    return None


def find_scenarios_dir(explicit: str = '') -> Path | None:
    cands = [Path(explicit)] if explicit else []
    cands += [package_root().parents[1] / 'scenarios', Path.cwd() / 'scenarios']
    for c in cands:
        if c.is_dir():
            return c
    return None


# ====================================================================================================== params / arena
def load_base_params(path: str = '') -> dict:
    from swarm_v4.params import load_params
    return load_params(path or None)


def arena_info(p: dict) -> dict:
    """Arena half sizes, controller geofence and hover height from a drone_params YAML dict."""
    from swarm_v4.params import arena_box, controller_overrides
    box = arena_box(p)
    hx, hy, zmax = box if box is not None else (DEFAULT_ARENA_HALF, DEFAULT_ARENA_HALF, 2.4)
    co = controller_overrides(p) if box is not None else {}
    gmin = tuple(co.get('min_xyz', DEFAULT_GEOFENCE[0]))
    gmax = tuple(co.get('max_xyz', DEFAULT_GEOFENCE[1]))
    hover = float((p.get('flight') or {}).get('hover_height_m', 0.90))
    return {'half_x': hx, 'half_y': hy, 'z_max': zmax, 'geofence_min': list(gmin), 'geofence_max': list(gmax),
            'hover_z': hover}


def wave_accel_limit(p: dict) -> float:
    """Vertical acceleration budget the mission check allows the wave (params.check_mission)."""
    from swarm_v4.params import WAVE_Z_ACCEL_SHARE, DEFAULT_MAX_ACCEL_Z, mission_planner_kwargs
    from swarm_v4.planner.models import PlannerConfig
    zmax = float((p.get('flight') or {}).get('max_accel_z_mps2', DEFAULT_MAX_ACCEL_Z))
    try:
        amax = float(PlannerConfig(**mission_planner_kwargs(p)).accel_max)
    except Exception:  # noqa: BLE001
        amax = 0.70
    return min(amax, WAVE_Z_ACCEL_SHARE * zmax)


# ====================================================================================================== scenarios
def list_scenarios(sdir: Path | None) -> list[dict]:
    out = [{'name': NOMINAL, 'category': 'baseline', 'description': 'No faults (UI values only).', 'drones': None,
            'task': None, 'wave_seconds': None, 'seed': None, 'n_faults': 0, 'launch_args': {}}]
    if sdir is None:
        return out
    for f in sorted(sdir.glob('*.json')):
        try:
            sc = json.loads(f.read_text())
        except (OSError, ValueError):
            continue
        if not isinstance(sc, dict):
            continue
        out.append({'name': f.stem, 'category': str(sc.get('category', '')),
                    'description': str(sc.get('description', '')), 'drones': sc.get('drones'),
                    'task': sc.get('task'), 'wave_seconds': sc.get('wave_seconds'), 'seed': sc.get('seed'),
                    'n_faults': len(sc.get('faults') or []),
                    'launch_args': {k: v for k, v in (sc.get('launch_args') or {}).items()
                                    if k in SCENARIO_LAUNCH_ARGS}})
    return out


def load_scenario(sdir: Path | None, name: str) -> dict | None:
    if not name or name == NOMINAL:
        return None
    if sdir is None or '/' in name or '\\' in name or name.startswith('.'):
        raise SimRequestError(f'unknown fault preset {name!r}')
    f = sdir / f'{name}.json'
    if not f.is_file():
        raise SimRequestError(f'unknown fault preset {name!r}')
    return json.loads(f.read_text())


# ====================================================================================================== sim request
class SimRequestError(ValueError):
    """Bad sandbox request: answered with HTTP 400 and the message."""


def _num(body, key, default, lo, hi, integer=False):
    v = body.get(key, default)
    try:
        v = float(v)
    except (TypeError, ValueError):
        raise SimRequestError(f'{key} must be a number') from None
    if not math.isfinite(v) or not lo <= v <= hi:
        raise SimRequestError(f'{key}={v:g} outside {lo:g}..{hi:g}')
    if integer:
        if abs(v - round(v)) > 1e-9:
            raise SimRequestError(f'{key} must be a whole number')
        return int(round(v))
    return v


def wave_peak_speed(amplitude_m: float, period_s: float) -> float:
    return 2.0 * math.pi * amplitude_m / period_s


def check_wave(amplitude_m: float, period_s: float, hover_z: float, accel_limit: float | None = None,
               z_bounds=Z_BOUNDS):
    """Judge rule + geofence: 2*pi*A/T <= 0.50 m/s and hover_z +- A strictly inside z_bounds."""
    v = wave_peak_speed(amplitude_m, period_s)
    if v > WAVE_SPEED_LIMIT_MPS + 1e-9:
        raise SimRequestError(f'wave peak speed 2*pi*A/T = {v:.3f} m/s exceeds {WAVE_SPEED_LIMIT_MPS:.2f} m/s '
                              f'(lower the amplitude or lengthen the period)')
    lo, hi = hover_z - amplitude_m, hover_z + amplitude_m
    if not (z_bounds[0] < lo and hi < z_bounds[1]):
        raise SimRequestError(f'wave height {lo:.2f}..{hi:.2f} m leaves the geofence '
                              f'{z_bounds[0]:.2f}..{z_bounds[1]:.2f} m (hover {hover_z:.2f} m +- A)')
    if accel_limit is not None:
        a = amplitude_m * (2.0 * math.pi / period_s) ** 2
        if a > accel_limit + 1e-9:
            raise SimRequestError(f'wave peak vertical acceleration {a:.3f} m/s^2 exceeds {accel_limit:.3f} m/s^2 '
                                  f'(needs period >= {2 * math.pi * math.sqrt(amplitude_m / accel_limit):.2f} s)')
    return v


def parse_sim_request(body: dict, base_params: dict, sdir: Path | None) -> dict:
    """Validated sandbox configuration from the POST body. Raises SimRequestError."""
    if not isinstance(body, dict):
        raise SimRequestError('body must be a JSON object')
    preset = str(body.get('preset') or NOMINAL)
    sc = load_scenario(sdir, preset)
    n = _num(body, 'drones', 4, 1, MAX_DRONES, integer=True)
    task = str(body.get('task', 'circle')).strip().lower()
    if task not in ('circle', 'line'):
        raise SimRequestError("task must be circle or line")
    tasks = [task]
    camera_mode = str(body.get('camera_mode', 'rgbd')).strip().lower()
    if camera_mode not in ('rgbd', 'rgb'):
        raise SimRequestError("camera_mode must be rgbd or rgb")
    wv, ro = base_params.get('wave') or {}, base_params.get('rotation') or {}
    amp = _num(body, 'amplitude_m', wv.get('amplitude_m', 0.22), 0.0, 1.0)
    period = _num(body, 'period_s', wv.get('period_s', 6.0), 0.5, 60.0)
    k = _num(body, 'wavelengths_across_formation', wv.get('wavelengths_across_formation', 1), 0.1, 10.0)
    if 'circle' in tasks and abs(k - round(k)) > 1e-9:
        raise SimRequestError('wavelengths_across_formation must be a whole number for the circle (the ring closes)')
    rot = _num(body, 'rotation_period_s', ro.get('period_s', 18.0), 4.0, 600.0)
    if amp <= 0:
        raise SimRequestError('amplitude_m must be > 0')
    raw_radius = body.get('circle_radius_m')
    if isinstance(raw_radius, str) and not raw_radius.strip():
        raw_radius = None
    circle_radius = None
    if raw_radius is not None:
        if isinstance(raw_radius, bool):
            raise SimRequestError('circle_radius_m must be a number')
        if task != 'circle':
            raise SimRequestError('circle_radius_m only applies to circle task')
        circle_radius = _num(body, 'circle_radius_m', None, 0.05, 20.0)
    info = arena_info(base_params)
    zb = (info['geofence_min'][2], info['geofence_max'][2])
    peak = check_wave(amp, period, info['hover_z'], wave_accel_limit(base_params), zb)
    cfg = {
        'preset': preset, 'drones': n, 'task': task, 'tasks': tasks, 'camera_mode': camera_mode,
        'wind_x': _num(body, 'wind_x', 0.0, -3.0, 3.0), 'wind_y': _num(body, 'wind_y', 0.0, -3.0, 3.0),
        'gust_sd_mps': _num(body, 'gust_sd_mps', 0.0, 0.0, 2.0),
        'amplitude_m': amp, 'period_s': period, 'wavelengths_across_formation': k, 'rotation_period_s': rot,
        'circle_radius_m': circle_radius,
        'wave_seconds': _num(body, 'wave_seconds', (sc or {}).get('wave_seconds', 20.0), 3.0, 600.0),
        'max_seconds': _num(body, 'max_seconds', 180.0, 20.0, 1800.0),
        'seed': int((sc or {}).get('seed', _num(body, 'seed', 3, 0, 1e9, integer=True))),
        'faults': [], 'launch_args': {}, 'wave_peak_speed_mps': round(peak, 4),
    }
    if sc is not None:
        faults = sc.get('faults') or []
        ids = {f'D{i}' for i in range(1, n + 1)}
        for f in faults:
            for key in ('drone', 'a', 'b'):
                if key in f and f[key] != 'all' and f[key] not in ids:
                    raise SimRequestError(f'preset {preset} needs drone {f[key]}: raise drones to '
                                          f'{sc.get("drones", "more")}')
        cfg['faults'] = faults
        cfg['launch_args'] = {a: v for a, v in (sc.get('launch_args') or {}).items()
                              if a in SCENARIO_LAUNCH_ARGS and a not in UI_LAUNCH_ARGS}
    return cfg


def _sim_camera_bounds(camera: dict | None, hover_z: float,
                       amplitude_m: float) -> tuple[float, float, float, float] | None:
    """Horizontal camera FOV bounds at wave top in simulation mode."""
    if not camera:
        return None
    from swarm_v4.simulation.marker_vision import CameraConfig
    from swarm_v4.state_layer import rgbd_perception as P

    aspect = float(camera.get('aspect', 4.0 / 3.0))
    width = 1280
    height = max(1, round(width / aspect))
    cam = CameraConfig(
        width=width,
        height=height,
        camera_z_m=float(camera.get('height_m', 5.01)),
        horizontal_fov_deg=float(camera.get('hfov_deg', 100.0)),
        center_x_m=float(camera.get('x', 0.0)),
        center_y_m=float(camera.get('y', 0.0)),
        marker_side_m=float(P.MARKER_SIDE_M),
    )
    return cam.visible_bounds(float(hover_z) + float(amplitude_m), buffer_m=float(P.MARKER_SIDE_M) * 0.7)


def build_params_override(base: dict, cfg: dict, camera: dict | None = None) -> dict:
    """drone_params dict = base YAML with the sandbox's wave / rotation values (validated, mission-checked)."""
    from swarm_v4.params import validate, mission_planner_kwargs, check_mission
    from swarm_v4.planner.models import PlannerConfig
    p = {k: copy.deepcopy(v) for k, v in base.items() if not k.startswith('_')}
    wave = dict(p.get('wave') or {})
    wave.update(amplitude_m=float(cfg['amplitude_m']), period_s=float(cfg['period_s']),
                wavelengths_across_formation=(int(cfg['wavelengths_across_formation'])
                                              if float(cfg['wavelengths_across_formation']).is_integer()
                                              else float(cfg['wavelengths_across_formation'])))
    p['wave'] = wave
    rot = dict(p.get('rotation') or {})
    rot['period_s'] = float(cfg['rotation_period_s'])
    rot['angular_velocity_radps'] = None          # the period wins (params.planner_overrides)
    p['rotation'] = rot
    if cfg.get('circle_radius_m') is not None:
        fo = dict(p.get('formation') or {})
        fo['circle_radius_m'] = float(cfg['circle_radius_m'])
        p['formation'] = fo
    elif 'circle_radius_m' in cfg and p.get('formation') and 'circle_radius_m' in p['formation']:
        fo = dict(p['formation'])
        fo['circle_radius_m'] = None
        p['formation'] = fo
    validate(p, 'dashboard sandbox params')
    eff_cam = dict(camera) if camera else None
    if eff_cam is not None:
        la = cfg.get('launch_args') or {}
        if 'camera_height_m' in la:
            eff_cam['height_m'] = float(la['camera_height_m'])
        if 'hfov_deg' in la:
            eff_cam['hfov_deg'] = float(la['hfov_deg'])
    pc = PlannerConfig(**mission_planner_kwargs(p, control_lead_s=0.03))
    cam_bounds = _sim_camera_bounds(eff_cam, pc.hover_z, pc.wave_amplitude)
    try:   # exactly the executive's start-up check: a value it would reject fails HERE, visible in the browser
        check_mission(pc, cfg['tasks'], p, n=cfg.get('drones'), camera_wave_bounds_xy=cam_bounds)
    except (ValueError, AssertionError) as e:
        raise SimRequestError(f'mission check rejected these values: {e or "planner limits"}') from None
    return p


def write_params_yaml(p: dict, directory: str) -> str:
    import yaml
    fd, path = tempfile.mkstemp(prefix='dashboard_params_', suffix='.yaml', dir=directory)
    with os.fdopen(fd, 'w') as fh:
        fh.write('# generated by swarm_v4 dashboard_node (judge sandbox); base: config/drone_params.yaml\n')
        yaml.safe_dump(p, fh, sort_keys=False)
    return path


def _fmt_arg(v) -> str:
    return str(v).lower() if isinstance(v, bool) else str(v)


def build_launch_cmd(cfg: dict, params_path: str) -> list[str]:
    cmd = ['ros2', 'launch', 'swarm_v4', 'v4_mission.launch.py', 'gui:=false', 'log:=false', 'rviz:=false',
           f'params_file:={params_path}', f'drones:={cfg["drones"]}', f'task:={cfg["task"]}',
           f'camera_mode:={cfg["camera_mode"]}', f'wind_x:={cfg["wind_x"]:g}', f'wind_y:={cfg["wind_y"]:g}',
           f'gust_sd_mps:={cfg["gust_sd_mps"]:g}', f'wave_seconds:={cfg["wave_seconds"]:g}',
           f'max_seconds:={cfg["max_seconds"]:g}', f'seed:={cfg["seed"]}']
    if cfg.get('circle_radius_m') is not None:
        cmd.append(f'circle_radius:={cfg["circle_radius_m"]:g}')
    if cfg.get('faults'):
        cmd.append('faults_json:=' + json.dumps(cfg['faults'], separators=(',', ':')))
    for k, v in sorted((cfg.get('launch_args') or {}).items()):
        cmd.append(f'{k}:={_fmt_arg(v)}')
    return cmd


def hardware_stack_running() -> list[str]:
    """Command lines of a running real-drone stack (pluto_bridge_node / hardware_mission), [] if none."""
    try:
        out = subprocess.run(['pgrep', '-af', 'pluto_bridge_node|hardware_mission'], capture_output=True,
                             text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    me = str(os.getpid())
    return [ln for ln in out.splitlines() if ln.strip() and ln.split()[0] != me and 'pgrep' not in ln]


# ====================================================================================================== hardware control
# Only with `-p control:=true` in hardware mode (default: read-only, as before). Launch / land / kill / stop of the
# REAL drones. The mission runs in its own session with its output in a log file, so closing the dashboard never
# stops (and never drops) a flying mission.
HW_MAX_DRONES = 4
HW_TASKS = ('circle', 'line', 'hover')   # hover: take off, hold the start point for wave_seconds, land
# params 'auto' (2026-12-03, tag dashparams): the drone_params file that goes with the task (CLAUDE.md 'Commands')
HW_TASK_PARAMS = {'circle': 'drone_params_circle_1m.yaml', 'line': 'drone_params_linex_1m.yaml',
                  'hover': 'drone_params_d1_1m.yaml'}
HW_PARAMS_AUTO = 'auto'
HW_DEFAULTS = {'drones': 2, 'task': 'circle', 'camera_mode': 'rgbd', 'config': 'hardware.yaml',
               'wave_seconds': 15.0, 'max_seconds': 110.0, 'dry_run': False, 'params': HW_PARAMS_AUTO}
CAMERA_JPEG_DEFAULT = '/tmp/d455_preview.jpg'   # run_d455_tracker.sh writes the tracker window here (DASH_PREVIEW=1)
CAMERA_JPEG_MAX_AGE_S = 3.0
HW_STOP_GRACE_S = 10.0
LAND_REQUEST = {'cmd': 'land', 'reason': 'OPERATOR_LAND'}           # same message as ./operator.sh land
KILL_IDS = DRONE_IDS                                                # the bridge ignores ids it does not fly


class HwRequestError(ValueError):
    """Bad hardware launch request: answered with HTTP 400 and the message."""


def repo_root() -> Path:
    return package_root().parents[1]


def list_hardware_configs(cfg_dir: Path | None) -> list[dict]:
    """hardware*.yaml in the config folder: name, drone count and the marker of each slot D1..Dn (hardware.yaml first)."""
    import yaml
    out = []
    if cfg_dir is None or not cfg_dir.is_dir():
        return out
    for f in sorted(cfg_dir.glob('hardware*.yaml')):
        try:
            drones = (yaml.safe_load(f.read_text()) or {}).get('drones') or {}
        except Exception:  # noqa: BLE001  (a broken file is just not offered)
            continue
        if not isinstance(drones, dict):
            continue
        ids = sorted((d for d in drones if isinstance(d, str) and d[:1] == 'D' and d[1:].isdigit()),
                     key=lambda d: int(d[1:]))
        slots = [{'id': d, 'marker': (drones[d] or {}).get('marker_id') if isinstance(drones[d], dict) else None}
                 for d in ids]
        out.append({'name': f.name, 'path': str(f), 'n': len(slots), 'drones': slots})
    out.sort(key=lambda c: (c['name'] != 'hardware.yaml', c['name']))
    return out


def list_params_files(cfg_dir: Path | None) -> list[dict]:
    """drone_params_*.yaml in the config folder (not the simulator's drone_params.yaml, no backups): name, path, hover z."""
    import yaml
    out = []
    if cfg_dir is None or not cfg_dir.is_dir():
        return out
    for f in sorted(cfg_dir.glob('drone_params_*.yaml')):
        try:
            hz = ((yaml.safe_load(f.read_text()) or {}).get('flight') or {}).get('hover_height_m')
            hz = float(hz) if hz is not None else None
        except Exception:  # noqa: BLE001
            continue
        out.append({'name': f.name, 'path': str(f), 'hover_m': hz,
                    'tasks': [t for t, n in HW_TASK_PARAMS.items() if n == f.name]})
    return out


def _bool(body, key, default):
    v = body.get(key, default)
    if isinstance(v, bool):
        return v
    raise HwRequestError(f'{key} must be true or false')


def parse_hw_launch(body: dict, configs: list[dict], params_files: list[dict] | None = None) -> dict:
    """Validated real-drone launch request. Raises HwRequestError.
    params_files None: no per-launch params choice (the caller's default file is used; 'params_path' is None)."""
    if not isinstance(body, dict):
        raise HwRequestError('body must be a JSON object')
    try:
        n = _num(body, 'drones', HW_DEFAULTS['drones'], 1, HW_MAX_DRONES, integer=True)
        wave = _num(body, 'wave_seconds', HW_DEFAULTS['wave_seconds'], 5.0, 60.0)
        maxs = _num(body, 'max_seconds', HW_DEFAULTS['max_seconds'], 60.0, 300.0)
    except SimRequestError as e:
        raise HwRequestError(str(e)) from None
    task = str(body.get('task', HW_DEFAULTS['task'])).strip().lower()
    if task not in HW_TASKS:
        raise HwRequestError('task must be circle, line or hover')
    params, params_path = None, None
    if params_files is not None:
        params = str(body.get('params', HW_PARAMS_AUTO)).strip() or HW_PARAMS_AUTO
        name = HW_TASK_PARAMS[task] if params == HW_PARAMS_AUTO else params
        pf = next((p for p in params_files if p['name'] == name), None)
        if pf is None:
            raise HwRequestError(f'unknown params file {name!r}' +
                                 (f' (auto for task {task})' if params == HW_PARAMS_AUTO else ''))
        params, params_path = name, pf['path']
    camera_mode = str(body.get('camera_mode', 'rgbd')).strip().lower()
    if camera_mode not in ('rgbd', 'rgb'):
        raise HwRequestError('camera_mode must be rgbd or rgb')
    name = str(body.get('config', HW_DEFAULTS['config']))
    cfg = next((c for c in configs if c['name'] == name), None)
    if cfg is None:
        raise HwRequestError(f'unknown hardware config {name!r}')
    if cfg['n'] < n:
        raise HwRequestError(f'{name} has only {cfg["n"]} drones (asked for {n})')
    if body.get('confirm') is not True:
        raise HwRequestError('launch not confirmed (tick: drones placed, area clear, kill ready)')
    flies = cfg['drones'][:n]
    return {'drones': n, 'ids': [d['id'] for d in flies], 'markers': [d['marker'] for d in flies], 'task': task,
            'config': name, 'config_path': cfg['path'], 'wave_seconds': wave, 'max_seconds': maxs,
            'dry_run': _bool(body, 'dry_run', HW_DEFAULTS['dry_run']),
            'params': params, 'params_path': params_path,
            # display only for now: the RGB-D / RGB switch is not wired to anything (2026-12-02, on request)
            'camera_mode': camera_mode}


def build_hw_launch_cmd(cfg: dict, params_path: str) -> list[str]:
    """Exactly the documented one-line hardware launch (CLAUDE.md 'Commands'), never the launch-file defaults."""
    cmd = ['ros2', 'launch', 'swarm_v4', 'hardware_mission.launch.py', 'drones:=' + ','.join(cfg['ids']),
           'vision:=d455', 'd455_port:=0', f'dry_run:={"true" if cfg["dry_run"] else "false"}', f'task:={cfg["task"]}',
           f'wave_seconds:={cfg["wave_seconds"]:g}', f'max_seconds:={cfg["max_seconds"]:g}',
           f'hardware_config:={cfg["config_path"]}']
    if params_path:
        cmd.append(f'params_file:={params_path}')
    return cmd


def _battery_tool():
    """tools/battery_check.py (the module behind ./battery.sh), loaded by path: read-only MSP status/battery requests."""
    import importlib.util
    path = repo_root() / 'tools' / 'battery_check.py'
    spec = importlib.util.spec_from_file_location('swarm_battery_check', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def battery_verdict(v: float | None) -> str:
    """Same limits as ./battery.sh (resting reading, per cell)."""
    if v is None:
        return 'NO REPLY'
    return 'OK' if v >= 3.75 else ('LOW' if v >= 3.60 else 'CHARGE')


def read_batteries(config_path: str, read_drone=None) -> list[dict]:
    """Battery of every drone in a hardware*.yaml, all at once (~1-3 s). read_drone(ip) -> (volts, armed, note)."""
    import yaml
    from concurrent.futures import ThreadPoolExecutor
    cfg = yaml.safe_load(Path(config_path).read_text()) or {}
    cells = int((cfg.get('telemetry') or {}).get('cells', 1) or 1)
    drones = cfg.get('drones') or {}
    ids = sorted((d for d in drones if isinstance(drones[d], dict) and drones[d].get('ip')), key=lambda d: int(d[1:]))
    if read_drone is None:
        read_drone = _battery_tool().read_drone
    with ThreadPoolExecutor(max(1, len(ids))) as pool:
        res = list(pool.map(lambda d: read_drone(str(drones[d]['ip'])), ids))
    out = []
    for d, (v, armed, note) in zip(ids, res):
        vc = round(v / cells, 3) if v is not None else None
        out.append({'id': d, 'marker': drones[d].get('marker_id'), 'ip': str(drones[d]['ip']), 'v_per_cell': vc,
                    'armed': armed, 'verdict': battery_verdict(vc), 'note': note})
    return out


def tracker_running() -> list[str]:
    """Command lines of a running D455 tracker (run_d455_tracker.sh / tracker_node), [] if none."""
    try:
        out = subprocess.run(['pgrep', '-af', 'tracker_node|d455f_aruco_swarm|d455f_aruco_localization'],
                             capture_output=True, text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    me = str(os.getpid())
    return [ln for ln in out.splitlines() if ln.strip() and ln.split()[0] != me and 'pgrep' not in ln]


def _group_alive(pgid) -> bool:
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def _wait_group(pgid, proc, timeout) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        proc.poll()
        if not _group_alive(pgid):
            return True
        time.sleep(0.05)
    proc.poll()
    return not _group_alive(pgid)


def _tail(path, n=150, max_bytes=65536) -> list[str]:
    try:
        with open(path, 'rb') as fh:
            fh.seek(0, os.SEEK_END)
            size = fh.tell()
            fh.seek(max(0, size - max_bytes))
            data = fh.read().decode('utf-8', 'replace')
    except (OSError, TypeError):
        return []
    return [ln[:400] for ln in data.splitlines()[-n:]]


class HwMissionProcess:
    """At most one `ros2 launch ... hardware_mission.launch.py` in its OWN session, output to a log file (no pipe: it
    keeps running, and keeps logging, if the dashboard exits). stop(): SIGINT (ros2 launch shuts its nodes down; the
    bridge disarms on shutdown), SIGTERM, then SIGKILL to the whole group."""

    def __init__(self, log_dir: str):
        self.log_dir = log_dir
        self._lock = threading.RLock()
        self.proc = self.pgid = self.started_at = self.cfg = self.cmd = self.exit_code = None
        self.log_path = None

    def start(self, cmd, cfg=None, env=None, cwd=None):
        with self._lock:
            os.makedirs(self.log_dir, exist_ok=True)
            self.log_path = os.path.join(self.log_dir, time.strftime('dashboard_launch_%Y%m%d_%H%M%S.log'))
            with open(self.log_path, 'w') as fh:
                fh.write('$ ' + ' '.join(cmd) + '\n')
                fh.flush()
                proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=fh, stderr=subprocess.STDOUT,
                                        start_new_session=True, env=env, cwd=cwd)
            self.proc, self.pgid, self.exit_code = proc, proc.pid, None
            self.started_at, self.cfg, self.cmd = time.time(), cfg, list(cmd)
            return proc.pid

    def running(self) -> bool:
        with self._lock:
            return self.proc is not None and self.proc.poll() is None

    def stop(self, grace_s=HW_STOP_GRACE_S) -> bool:
        with self._lock:
            proc, pgid = self.proc, self.pgid
            if proc is None:
                return False
            for sig, wait in ((signal.SIGINT, grace_s), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
                if not _group_alive(pgid):
                    break
                try:
                    os.killpg(pgid, sig)
                except ProcessLookupError:
                    break
                if _wait_group(pgid, proc, wait):
                    break
            try:
                proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                pass
            self.exit_code = proc.returncode
            self.proc = self.pgid = None
            return True

    def status(self) -> dict:
        with self._lock:
            p = self.proc
            rc = p.poll() if p is not None else self.exit_code
            alive = p is not None and rc is None
            return {'running': alive, 'pid': p.pid if p is not None else None,
                    'uptime_s': round(time.time() - self.started_at, 1) if alive else None,
                    'exit_code': rc, 'config': self.cfg, 'log_path': self.log_path}


class HardwareControl:
    """Real-drone actions for the dashboard. publish_land / publish_kill are set by the ROS node (None in tests)."""

    def __init__(self, cfg_dir: Path | None, params_path: str = '', log_dir: str = '', env=None,
                 publish_land=None, publish_kill=None, disarm_script: Path | None = None):
        self.cfg_dir = cfg_dir
        self.params_path = params_path
        self.log_dir = log_dir or os.path.expanduser('~/swarm_hw_logs')
        self.env = env
        self.publish_land = publish_land
        self.publish_kill = publish_kill
        self.disarm_script = disarm_script if disarm_script is not None else repo_root() / 'tools' / 'emergency_disarm.py'
        self.mission = HwMissionProcess(self.log_dir)
        self._ext = (-1e9, [], [])          # (t, hardware stack lines, tracker lines) cache: pgrep at most every 2 s
        self._ext_lock = threading.Lock()
        self.last_action = None
        self.kill_log = None                # log of the last emergency_disarm.py run (its verdict is shown on the page)
        self.last_battery = None            # result of the last CHECK BATTERY

    def configs(self) -> list[dict]:
        return list_hardware_configs(self.cfg_dir)

    def params_files(self) -> list[dict]:
        return list_params_files(self.cfg_dir)

    def external(self, max_age=2.0):
        with self._ext_lock:
            if time.monotonic() - self._ext[0] > max_age:
                self._ext = (time.monotonic(), hardware_stack_running(), tracker_running())
            return self._ext[1], self._ext[2]

    def _note(self, what):
        self.last_action = {'action': what, 'wall': round(time.time(), 3)}

    def launch(self, body) -> tuple[int, dict]:
        try:
            cfg = parse_hw_launch(body, self.configs(), self.params_files())
        except HwRequestError as e:
            return 400, {'error': str(e)}
        if self.mission.running():
            return 409, {'error': 'a mission launched from the dashboard is still running: STOP it first'}
        hw, trk = self.external(max_age=0.0)
        if hw:
            return 409, {'error': 'a real-drone stack is already running (started elsewhere): stop it first',
                         'processes': hw[:5]}
        dom = os.environ.get('ROS_DOMAIN_ID', '0').strip()
        if not cfg['dry_run'] and dom != FLIGHT_DOMAIN_ID:
            return 409, {'error': f'live flights run on ROS_DOMAIN_ID={FLIGHT_DOMAIN_ID} (this dashboard: {dom}); '
                                  f'restart the dashboard with export ROS_DOMAIN_ID={FLIGHT_DOMAIN_ID} or use DRY RUN'}
        if not trk:
            return 409, {'error': 'D455 tracker not running: start ./run_d455_tracker.sh first'}
        cmd = build_hw_launch_cmd(cfg, cfg.get('params_path') or self.params_path)
        root = repo_root()
        pid = self.mission.start(cmd, cfg=cfg, env=self.env, cwd=str(root) if root.is_dir() else None)
        self._note('launch')
        return 200, {'ok': True, 'pid': pid, 'cmd': cmd, 'config': cfg, 'log_path': self.mission.log_path}

    def battery(self, body) -> tuple[int, dict]:
        """Resting battery of every drone in the chosen hardware*.yaml (as ./battery.sh). Refused while a mission runs:
        the check opens its own TCP connection to each drone (project rule: only with no launch running)."""
        name = str((body or {}).get('config', HW_DEFAULTS['config'])) if isinstance(body, dict) else HW_DEFAULTS['config']
        cfg = next((c for c in self.configs() if c['name'] == name), None)
        if cfg is None:
            return 400, {'error': f'unknown hardware config {name!r}'}
        hw, _ = self.external(max_age=0.0)
        if self.mission.running() or hw:
            return 409, {'error': 'a mission is running: battery check only between flights '
                                  '(in flight the drone cards show the live battery)'}
        try:
            drones = read_batteries(cfg['path'])
        except Exception as e:  # noqa: BLE001
            return 500, {'error': f'battery check failed: {e}'}
        self.last_battery = {'wall': round(time.time(), 3), 'config': name, 'drones': drones}
        return 200, {'ok': True, **self.last_battery}

    def land(self) -> tuple[int, dict]:
        if self.publish_land is None:
            return 503, {'error': 'no ROS publisher (dashboard not started as a ROS node)'}
        self.publish_land()
        self._note('land')
        return 200, {'ok': True, 'sent': LAND_REQUEST}

    def kill(self) -> tuple[int, dict]:
        """ROS disarm of every drone id NOW + tools/emergency_disarm.py (direct TCP, as ./kill.sh) in the background."""
        sent = []
        if self.publish_kill is not None:
            self.publish_kill()
            sent.append('ros /swarm/arm_cmd')
        if self.disarm_script is not None and Path(self.disarm_script).is_file():
            try:
                os.makedirs(self.log_dir, exist_ok=True)
                path = os.path.join(self.log_dir, time.strftime('dashboard_kill_%Y%m%d_%H%M%S.log'))
                with open(path, 'w') as fh:
                    subprocess.Popen([sys.executable, str(self.disarm_script), '--domain', '0', '--domain', '86'],
                                     stdin=subprocess.DEVNULL, stdout=fh, stderr=subprocess.STDOUT,
                                     start_new_session=True, env=self.env, cwd=str(Path(self.disarm_script).parents[1]))
                self.kill_log = path
                sent.append('direct TCP (emergency_disarm.py, log ' + path + ')')
            except OSError as e:
                sent.append(f'emergency_disarm.py FAILED: {e}')
        self._note('kill')
        if not sent:
            return 503, {'error': 'no way to send the kill: use ./kill.sh NOW'}
        return 200, {'ok': True, 'sent': sent}

    def stop(self, body, armed: list[str]) -> tuple[int, dict]:
        if not self.mission.running():
            return 200, {'ok': True, 'stopped': False}
        if armed and not (isinstance(body, dict) and body.get('force') is True):
            return 409, {'error': f'drones still armed ({", ".join(armed)}): LAND or KILL first', 'armed': armed}
        was = self.mission.stop()
        self._note('stop')
        return 200, {'ok': True, 'stopped': was}

    def kill_status(self) -> dict | None:
        """Verdict of the last direct disarm: 'sending' while it runs, then 'confirmed' or 'unconfirmed' + per-drone lines."""
        if not self.kill_log:
            return None
        lines = _tail(self.kill_log, n=20)
        last = lines[-1] if lines else ''
        verdict = ('confirmed' if last.startswith('ALL DISARMED') else
                   'unconfirmed' if 'NOT ALL CONFIRMED' in last else 'sending')
        return {'verdict': verdict, 'drones': [ln.strip() for ln in lines if ln.startswith('  D')], 'log': self.kill_log}

    def status(self) -> dict:
        hw, trk = self.external()
        own = self.mission.status()
        return {**own, 'external_running': bool(hw) and not own['running'], 'tracker_running': bool(trk),
                'domain_id': os.environ.get('ROS_DOMAIN_ID', '0'), 'last_action': self.last_action,
                'kill': self.kill_status()}


# ====================================================================================================== sim process
class SimProcessManager:
    """At most ONE child process group. stop(): SIGTERM to the whole group, SIGKILL after KILL_GRACE_S."""

    def __init__(self, grace_s: float = KILL_GRACE_S, log_lines: int = 300):
        self.grace_s = grace_s
        self._lock = threading.RLock()
        self.proc: subprocess.Popen | None = None
        self.pgid: int | None = None
        self.started_at = None
        self.cfg = None
        self.cmd = None
        self.exit_code = None
        self.log = deque(maxlen=log_lines)
        self.tmpdir = tempfile.mkdtemp(prefix='swarm_dashboard_')
        self._closed = False

    def start(self, cmd: list[str], cfg: dict | None = None, env: dict | None = None):
        with self._lock:
            self.stop()
            self.log.clear()
            self.exit_code = None
            proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    start_new_session=True, env=env, text=True, bufsize=1, errors='replace')
            self.proc, self.pgid = proc, proc.pid
            self.started_at, self.cfg, self.cmd = time.time(), cfg, list(cmd)
            threading.Thread(target=self._read, args=(proc,), name='sim-log', daemon=True).start()
            return proc.pid

    def _read(self, proc):
        try:
            for line in proc.stdout:
                self.log.append(line.rstrip('\n')[:400])
        except (OSError, ValueError):
            pass

    @staticmethod
    def _group_alive(pgid) -> bool:
        try:
            os.killpg(pgid, 0)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:
            return True

    def _wait_group(self, pgid, proc, timeout) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            proc.poll()                       # reap the leader so a zombie does not keep the group "alive"
            if not self._group_alive(pgid):
                return True
            time.sleep(0.05)
        proc.poll()
        return not self._group_alive(pgid)

    def stop(self) -> bool:
        """Kill the group (also orphans left behind by an exited leader). True if something was running."""
        with self._lock:
            proc, pgid = self.proc, self.pgid
            if proc is None:
                return False
            if self._group_alive(pgid):
                try:
                    os.killpg(pgid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                if not self._wait_group(pgid, proc, self.grace_s):
                    try:
                        os.killpg(pgid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    self._wait_group(pgid, proc, 2.0)
            try:
                proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                pass
            self.exit_code = proc.returncode
            self.proc = self.pgid = None
            return True

    def running(self) -> bool:
        with self._lock:
            return self.proc is not None and self.proc.poll() is None

    def status(self) -> dict:
        with self._lock:
            p = self.proc
            rc = p.poll() if p is not None else self.exit_code
            return {'running': p is not None and rc is None, 'pid': p.pid if p is not None else None,
                    'uptime_s': round(time.time() - self.started_at, 1) if p is not None and rc is None else None,
                    'exit_code': rc, 'config': self.cfg}

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.stop()
        shutil.rmtree(self.tmpdir, ignore_errors=True)


# ====================================================================================================== live state
def _f(x, nd=4):
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    return round(x, nd) if math.isfinite(x) else None


def _json(raw):
    if raw is None:
        return None
    try:
        v = json.loads(raw)
    except (TypeError, ValueError):
        return None
    return v if isinstance(v, dict) else None


class DashboardState:
    """Latest data per topic (ROS callbacks write, HTTP threads read). Plain Python values: testable without ROS."""

    def __init__(self, ids=DRONE_IDS, clock=time.monotonic):
        self.ids = list(ids)
        self.clock = clock
        self.lock = threading.Lock()
        self.clear()

    def clear(self):
        with self.lock:
            self.odom = {}        # d -> (t, p, v, sigma_m)
            self.heading = {}     # d -> (t, yaw)
            self.rpy = {}         # d -> (t, roll, pitch, yaw)   ground truth (simulation only)
            self.raw = {}         # key -> (t, raw json str)    key: 'tel/D1', 'health/D1', 'mission', ...
            self.desired = {}     # d -> (t, p)

    # ---------------------------------------------------------------------------- ingest
    def on_odom(self, d, p, v, sigma_m=None, now=None):
        with self.lock:
            self.odom[d] = (self.clock() if now is None else now, tuple(p), tuple(v), sigma_m)

    def on_heading(self, d, yaw, now=None):
        if math.isfinite(yaw):
            with self.lock:
                self.heading[d] = (self.clock() if now is None else now, float(yaw))

    def on_rpy(self, d, r, p, y, now=None):
        with self.lock:
            self.rpy[d] = (self.clock() if now is None else now, float(r), float(p), float(y))

    def on_raw(self, key, data, now=None):
        with self.lock:
            self.raw[key] = (self.clock() if now is None else now, data)

    def on_desired(self, refs: dict, now=None):
        t = self.clock() if now is None else now
        with self.lock:
            for d, p in refs.items():
                self.desired[d] = (t, tuple(float(x) for x in p))

    # ---------------------------------------------------------------------------- snapshot
    def _get(self, key, now, max_age):
        e = self.raw.get(key)
        if e is None or now - e[0] > max_age:
            return None, None
        return _json(e[1]), now - e[0]

    def snapshot(self, now=None) -> dict:
        now = self.clock() if now is None else now
        with self.lock:
            mission, mission_age = self._get('mission', now, 5.0)
            sup, sup_age = self._get('supervisor', now, 2.0)
            form, form_age = self._get('formation', now, 2.0)
            ctl, ctl_age = self._get('control', now, 2.0)
            sup = sup or {}
            authority = sup.get('authority') if isinstance(sup.get('authority'), dict) else {}
            dmode = sup.get('drone_mode') if isinstance(sup.get('drone_mode'), dict) else {}
            drones = []
            for d in self.ids:
                o = self.odom.get(d)
                if o is None or now - o[0] > STALE_S:
                    continue
                t, p, v, sig = o
                tel, _ = self._get(f'tel/{d}', now, STALE_S)
                tel = tel or {}
                health, _ = self._get(f'health/{d}', now, STALE_S)
                health = health or {}
                hd = self.heading.get(d)
                yaw = hd[1] if hd is not None and now - hd[0] <= STALE_S else tel.get('yaw')
                roll, pitch, att_src = tel.get('roll'), tel.get('pitch'), 'telemetry'
                g = self.rpy.get(d)
                if g is not None and now - g[0] <= STALE_S:
                    roll, pitch, att_src = g[1], g[2], 'truth'
                    if yaw is None:
                        yaw = g[3]
                sig_m = health.get('max_pos_sigma_m', sig)
                tgt = self.desired.get(d)
                target = list(tgt[1]) if tgt is not None and now - tgt[0] <= TARGET_STALE_S else None
                err = (math.dist(p, target) if target is not None else None)
                rtt = tel.get('link_rtt_s')
                ages = health.get('age_s') if isinstance(health.get('age_s'), dict) else {}
                vis = ages.get('xy')        # age of the last camera xy fix (estimator freshness)
                drones.append({
                    'id': d, 'p': [_f(x) for x in p], 'v': [_f(x, 3) for x in v], 'age_s': _f(now - t, 3),
                    'yaw': _f(yaw), 'roll': _f(roll), 'pitch': _f(pitch), 'att_src': att_src,
                    'sigma_cm': _f(None if sig_m is None else 100.0 * float(sig_m), 2),
                    'est_status': health.get('status'), 'flight_ready': health.get('flight_ready'),
                    'armed': bool(tel.get('armed', False)), 'link_ok': tel.get('link_ok'),
                    'rtt_ms': _f(None if rtt is None else 1e3 * float(rtt), 1),
                    'vis_age_ms': _f(None if vis is None else 1e3 * float(vis), 0),
                    'batt_v': _f(tel.get('battery_v_per_cell_smoothed', tel.get('battery_v_per_cell')), 3),
                    'batt_pct': _f(tel.get('battery_percent'), 1),
                    'link_state': tel.get('state'), 'latch': tel.get('latch'),
                    'authority': authority.get(d), 'mode': dmode.get(d),
                    'target': [_f(x) for x in target] if target is not None else None,
                    'err_cm': _f(None if err is None else 100.0 * err, 2)})
        pts = [(x['id'], x['p']) for x in drones if None not in x['p']]
        min3 = minxy = None
        pair = None
        for i in range(len(pts)):
            for j in range(i + 1, len(pts)):
                a, b = pts[i][1], pts[j][1]
                d3, dxy = math.dist(a, b), math.dist(a[:2], b[:2])
                if min3 is None or d3 < min3:
                    min3, pair = d3, [pts[i][0], pts[j][0]]
                minxy = dxy if minxy is None else min(minxy, dxy)
        errs = [x['err_cm'] for x in drones if x['err_cm'] is not None]
        rmse = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else None
        keepout = []
        ko = sup.get('keepout')
        if isinstance(ko, dict):
            for d, c in ko.items():
                if isinstance(c, (list, tuple)) and len(c) == 3:
                    keepout.append({'id': d, 'x': _f(c[0]), 'y': _f(c[1]), 'r': _f(c[2])})
        m = mission or {}
        faults = sup.get('faults') if isinstance(sup.get('faults'), list) else []
        return {
            'mono': round(now, 3), 'wall': round(time.time(), 3),
            'drones': drones, 'n_active': len(drones),
            'min_separation_m': _f(min3), 'min_separation_xy_m': _f(minxy), 'min_pair': pair,
            'rmse_cm': _f(rmse, 2), 'n_tracked': len(errs),
            'mission': {'phase': m.get('phase'), 'controller_phase': m.get('controller_phase'),
                        't_rel': _f(m.get('t_rel'), 2), 'mission_t0': _f(m.get('mission_t0'), 3),
                        'task': m.get('task'), 'tasks': m.get('tasks'),
                        'outcome': m.get('outcome'), 'stop_reason': m.get('stop_reason'),
                        'planner_status': m.get('planner_status'), 'swarm_mode': m.get('swarm_mode'),
                        'events': (m.get('events') or [])[-6:], 'age_s': _f(mission_age, 2)} if mission else None,
            'supervisor': {'swarm_mode': sup.get('swarm_mode'), 'drone_mode': dmode, 'authority': authority,
                           'keepout': keepout, 'n_faults': len(faults), 'faults': faults[-6:],
                           'disarmed': sup.get('disarmed') or [], 'landed': sup.get('landed') or [],
                           'waiting': bool(sup.get('waiting_for_estimates', False)),
                           'age_s': _f(sup_age, 2)} if sup_age is not None else None,
            'formation': {'status': (form or {}).get('status'), 'swarm_mode': (form or {}).get('swarm_mode'),
                          'age_s': _f(form_age, 2)} if form else None,
            'control': {'status': (ctl or {}).get('status'), 'reason': (ctl or {}).get('reason'),
                        'mission': (ctl or {}).get('mission'), 'excluded': (ctl or {}).get('excluded') or {},
                        'age_s': _f(ctl_age, 2)} if ctl else None,
        }


# ====================================================================================================== web app
class DashboardApp:
    def __init__(self, mode='hardware', overlay_url='', params_file='', scenarios_dir='', camera=None,
                 thresholds=None, state: DashboardState | None = None, static_dir=None, models_dir=None,
                 launch_env=None, control=False, camera_jpeg='', hw_log_dir=''):
        if mode not in ('hardware', 'sim'):
            raise ValueError(f"mode must be 'hardware' or 'sim' (got {mode!r})")
        self.mode = mode
        self.overlay_url = overlay_url.strip()
        self.camera_jpeg = camera_jpeg.strip() if mode == 'hardware' else ''
        self.state = state or DashboardState()
        self.static_dir = Path(static_dir) if static_dir else find_dir('dashboard')
        self.models_dir = Path(models_dir) if models_dir else find_dir('models', 'pluto_1_2', 'meshes')
        self.scenarios_dir = find_scenarios_dir(scenarios_dir) if mode == 'sim' else None
        if not params_file:
            cfg_dir = find_dir('config')
            name = 'drone_params.yaml' if mode == 'sim' else 'drone_params_d1_1m.yaml'
            if mode == 'hardware' and cfg_dir is not None and not (cfg_dir / name).is_file():
                name = 'drone_params_hardware.yaml'
            if mode == 'hardware' and cfg_dir is not None:
                params_file = str(cfg_dir / name)
        self.base_params = load_base_params(params_file)
        self.arena = arena_info(self.base_params)
        self.camera = camera or ({'x': 0.24, 'y': -0.05, 'height_m': 2.80, 'hfov_deg': 90.0, 'aspect': 16 / 9}
                                 if mode == 'hardware' else
                                 {'x': 0.0, 'y': 0.0, 'height_m': 5.01, 'hfov_deg': 100.0, 'aspect': 4 / 3})
        self.thresholds = {'sep_warn_m': 0.55, 'sep_crit_m': 0.40, 'err_warn_cm': 8.0, 'err_crit_cm': 15.0,
                           **(thresholds or {})}
        self.sim = SimProcessManager() if mode == 'sim' else None
        self.launch_env = launch_env
        # real-drone control only when asked for (-p control:=true) and only in hardware mode
        self.hw = (HardwareControl(find_dir('config'), params_path=self.base_params.get('_path', ''),
                                   log_dir=hw_log_dir, env=launch_env)
                   if mode == 'hardware' and control else None)
        self.closing = threading.Event()
        self._snap_lock = threading.Lock()
        self._snap = (-1.0, '{}')
        self.server = None
        self._server_thread = None

    # ---------------------------------------------------------------------------- data
    def config(self) -> dict:
        wv, ro = self.base_params.get('wave') or {}, self.base_params.get('rotation') or {}
        cfg = {
            'mode': self.mode, 'sim_controls': self.mode == 'sim', 'overlay': bool(self.overlay_url),
            'arena': self.arena, 'camera': self.camera, 'thresholds': self.thresholds,
            'wave_speed_limit_mps': WAVE_SPEED_LIMIT_MPS, 'z_bounds': [self.arena['geofence_min'][2],
                                                                       self.arena['geofence_max'][2]],
            'params_file': self.base_params.get('_path', ''), 'max_drones': MAX_DRONES, 'stale_s': STALE_S,
            'stream_hz': STREAM_HZ, 'models': list(MODEL_FILES),
            'domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
            'camera_feed': self.mode == 'hardware', 'hw_controls': self.hw is not None,
        }
        if self.hw is not None:
            cfg['hw_defaults'] = dict(HW_DEFAULTS)
            cfg['hw_configs'] = [{k: c[k] for k in ('name', 'n', 'drones')} for c in self.hw.configs()]
            cfg['hw_max_drones'] = HW_MAX_DRONES
            cfg['hw_tasks'] = list(HW_TASKS)
            cfg['hw_task_params'] = dict(HW_TASK_PARAMS)
            cfg['hw_params_files'] = [{k: p[k] for k in ('name', 'hover_m', 'tasks')} for p in self.hw.params_files()]
            cfg['flight_domain_id'] = FLIGHT_DOMAIN_ID
        if self.mode == 'sim':
            from swarm_v4.params import (DEFAULT_MAX_ACCEL_Z, WAVE_Z_ACCEL_SHARE,
                                         circle_radius_limits, mission_planner_kwargs)
            from swarm_v4.planner.geometry import (AUTO_RADIUS_PAD_M, CENTRE_OFFSETS_M,
                                                   MIN_SPACING_ABOVE_CLEARANCE_M)
            from swarm_v4.planner.models import PlannerConfig
            from swarm_v4.state_layer import rgbd_perception as P

            pc = PlannerConfig(**mission_planner_kwargs(self.base_params, control_lead_s=0.03))
            fo = self.base_params.get('formation') or {}
            fl = self.base_params.get('flight') or {}
            amp0 = float(wv.get('amplitude_m', 0.22))
            cam_bounds = _sim_camera_bounds(self.camera, pc.hover_z, amp0)
            cfg['sim_defaults'] = {
                'drones': 4, 'task': 'circle', 'camera_mode': 'rgbd', 'wind_x': 0.0, 'wind_y': 0.0,
                'gust_sd_mps': 0.0, 'amplitude_m': amp0,
                'period_s': float(wv.get('period_s', 6.0)),
                'wavelengths_across_formation': float(wv.get('wavelengths_across_formation', 1)),
                'rotation_period_s': float(ro.get('period_s', 18.0)), 'wave_seconds': 20.0, 'max_seconds': 180.0,
                'circle_radius_m': (None if fo.get('circle_radius_m') is None else float(fo['circle_radius_m'])),
            }
            cfg['wave_accel_limit_mps2'] = round(wave_accel_limit(self.base_params), 4)
            cfg['sim_circle_limits'] = {
                'spacing_m': pc.nominal_spacing,
                'planning_clearance_m': pc.planning_clearance_m,
                'min_spacing_above_clearance_m': MIN_SPACING_ABOVE_CLEARANCE_M,
                'auto_radius_pad_m': AUTO_RADIUS_PAD_M,
                'min_circle_radius_m': pc.min_circle_radius_m,
                'boundary_margin_m': pc.boundary_margin,
                'slot_margin_m': pc.slot_margin_m,
                'arena_x': [pc.x_min, pc.x_max],
                'arena_y': [pc.y_min, pc.y_max],
                'centre_offsets': [[float(dx), float(dy)] for dx, dy in CENTRE_OFFSETS_M],
                'velocity_max': pc.velocity_max,
                'accel_max': pc.accel_max,
                'hover_z': pc.hover_z,
                'wave_ramp_s': pc.wave_ramp_s,
                'rotation_ramp_s': pc.rotation_ramp_s,
                'max_accel_z_mps2': float(fl.get('max_accel_z_mps2', DEFAULT_MAX_ACCEL_Z)),
                'wave_z_accel_share': WAVE_Z_ACCEL_SHARE,
                'marker_buffer_m': float(P.MARKER_SIDE_M) * 0.7,
                'default_bounds': circle_radius_limits(pc, 4, cam_bounds),
            }
        return cfg

    def snapshot(self) -> dict:
        s = self.state.snapshot()
        s['mode'] = self.mode
        s['sim'] = self.sim.status() if self.sim else None
        s['hw'] = self.hw.status() if self.hw else None
        return s

    def armed_drones(self) -> list[str]:
        return [d['id'] for d in self.state.snapshot()['drones'] if d.get('armed')]

    # ---------------------------------------------------------------------------- hardware control
    def hw_post(self, path: str, body) -> tuple[int, dict]:
        if self.hw is None:
            return 403, {'error': 'hardware control is off: start the dashboard with -p control:=true'}
        if path == '/api/hw/launch':
            return self.hw.launch(body)
        if path == '/api/hw/land':
            return self.hw.land()
        if path == '/api/hw/kill':
            return self.hw.kill()
        if path == '/api/hw/stop':
            return self.hw.stop(body, self.armed_drones())
        if path == '/api/hw/battery':
            return self.hw.battery(body)
        return 404, {'error': 'not found'}

    def camera_frame(self) -> tuple[bytes | None, float | None, str]:
        """Latest camera image: the tracker preview file (fresh), else the overlay_url proxy. (jpeg, age_s, reason)."""
        if self.camera_jpeg:
            try:
                st = os.stat(self.camera_jpeg)
                age = time.time() - st.st_mtime
                if age <= CAMERA_JPEG_MAX_AGE_S and 0 < st.st_size <= 8_000_000:
                    with open(self.camera_jpeg, 'rb') as fh:
                        return fh.read(), age, 'tracker'
                why = f'tracker preview {self.camera_jpeg} is {age:.0f} s old'
            except OSError:
                why = f'no tracker preview at {self.camera_jpeg}'
        else:
            why = 'no camera_jpeg set'
        jpg = self.overlay_jpeg()
        if jpg:
            return jpg, None, 'overlay'
        return None, None, why + ' (start ./run_d455_tracker.sh in window mode, DASH_PREVIEW=1)'

    def snapshot_json(self) -> str:
        with self._snap_lock:
            t = time.monotonic()
            if t - self._snap[0] >= 0.9 / STREAM_HZ:
                self._snap = (t, json.dumps(self.snapshot(), separators=(',', ':')))
            return self._snap[1]

    # ---------------------------------------------------------------------------- sim control
    def sim_start(self, body: dict) -> tuple[int, dict]:
        if self.mode != 'sim':
            return 403, {'error': 'hardware mode is read-only: simulation control is disabled'}
        if os.environ.get('ROS_DOMAIN_ID', '0').strip() == FLIGHT_DOMAIN_ID:
            return 409, {'error': f'ROS_DOMAIN_ID={FLIGHT_DOMAIN_ID} is the live-flight domain; refusing to start a '
                                  f'simulation on it'}
        hw = hardware_stack_running()
        if hw:
            return 409, {'error': 'a real-drone stack is running (pluto_bridge_node / hardware_mission): stop it '
                                  'before starting a simulation', 'processes': hw[:5]}
        try:
            cfg = parse_sim_request(body, self.base_params, self.scenarios_dir)
            params = build_params_override(self.base_params, cfg, camera=self.camera)
        except SimRequestError as e:
            return 400, {'error': str(e)}
        path = write_params_yaml(params, self.sim.tmpdir)
        cmd = build_launch_cmd(cfg, path)
        self.sim.stop()
        self.state.clear()
        pid = self.sim.start(cmd, cfg={k: v for k, v in cfg.items() if k != 'tasks'}, env=self.launch_env)
        return 200, {'ok': True, 'pid': pid, 'cmd': cmd, 'params_file': path, 'config': cfg}

    def sim_stop(self) -> tuple[int, dict]:
        if self.mode != 'sim':
            return 403, {'error': 'hardware mode is read-only: simulation control is disabled'}
        was = self.sim.stop()
        self.state.clear()
        return 200, {'ok': True, 'stopped': was}

    def overlay_jpeg(self) -> bytes | None:
        if not self.overlay_url:
            return None
        try:
            with urllib.request.urlopen(self.overlay_url, timeout=1.0) as r:      # noqa: S310 (operator-set URL)
                return r.read(4_000_000)
        except Exception:  # noqa: BLE001
            return None

    # ---------------------------------------------------------------------------- server
    def serve(self, host='0.0.0.0', port=8085):
        self.server = ThreadingHTTPServer((host, int(port)), make_handler(self))
        self.server.daemon_threads = True
        self._server_thread = threading.Thread(target=self.server.serve_forever, name='dashboard-http', daemon=True)
        self._server_thread.start()
        return self.server.server_address

    def shutdown(self):
        if self.closing.is_set():
            return
        self.closing.set()
        if self.sim is not None:
            self.sim.close()
        if self.server is not None:
            try:
                self.server.shutdown()
                self.server.server_close()
            except Exception:  # noqa: BLE001
                pass


_CTYPES = {'.html': 'text/html; charset=utf-8', '.js': 'application/javascript; charset=utf-8',
           '.dae': 'model/vnd.collada+xml', '.css': 'text/css; charset=utf-8'}


def make_handler(app: DashboardApp):
    class Handler(BaseHTTPRequestHandler):
        server_version = 'swarm-dashboard/1'

        def log_message(self, *a):          # keep the ROS console clean
            pass

        def _send(self, code, body: bytes, ctype='application/json', cache=False):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'max-age=3600' if cache else 'no-store')
            self.end_headers()
            if self.command != 'HEAD':
                self.wfile.write(body)

        def _json(self, code, obj):
            self._send(code, json.dumps(obj, default=str).encode())

        def _file(self, directory, name, allowed):
            if directory is None or name not in allowed:
                return self._json(404, {'error': 'not found'})
            f = directory / name
            if not f.is_file():
                return self._json(404, {'error': f'{name} missing (see dashboard/README)'})
            # the page itself is never cached (an edit must show on reload); vendor libs and meshes are
            self._send(200, f.read_bytes(), _CTYPES.get(f.suffix, 'application/octet-stream'),
                       cache=name != 'index.html')

        def do_HEAD(self):
            self.do_GET()

        def do_GET(self):
            path = urlparse(self.path).path
            try:
                if path in ('/', '/index.html'):
                    return self._file(app.static_dir, 'index.html', ('index.html',))
                if path.startswith('/vendor/'):
                    return self._file(None if app.static_dir is None else app.static_dir / 'vendor',
                                      path[len('/vendor/'):], VENDOR_FILES)
                if path.startswith('/models/'):
                    return self._file(app.models_dir, path[len('/models/'):], MODEL_FILES)
                if path == '/api/config':
                    return self._json(200, app.config())
                if path == '/api/snapshot':
                    return self._send(200, app.snapshot_json().encode())
                if path == '/api/scenarios':
                    return self._json(200, list_scenarios(app.scenarios_dir) if app.mode == 'sim' else [])
                if path == '/api/sim/log':
                    if app.mode != 'sim':
                        return self._json(403, {'error': 'hardware mode'})
                    return self._json(200, {'lines': list(app.sim.log)[-120:], **app.sim.status()})
                if path == '/overlay.jpg':
                    jpg = app.overlay_jpeg()
                    return self._send(200, jpg, 'image/jpeg') if jpg else self._json(404, {'error': 'no overlay'})
                if path == '/camera.jpg':
                    if app.mode != 'hardware':
                        return self._json(404, {'error': 'no camera feed in sim mode'})
                    jpg, age, src = app.camera_frame()
                    if not jpg:
                        return self._json(404, {'error': src})
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(jpg)))
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('X-Frame-Source', src)
                    if age is not None:
                        self.send_header('X-Frame-Age', f'{age:.2f}')
                    self.end_headers()
                    if self.command != 'HEAD':
                        self.wfile.write(jpg)
                    return None
                if path in ('/api/hw/status', '/api/hw/log'):
                    if app.hw is None:
                        return self._json(403, {'error': 'hardware control is off'})
                    st = app.hw.status()
                    if path == '/api/hw/log':
                        st['lines'] = _tail(st.get('log_path'))
                    return self._json(200, st)
                if path == '/healthz':
                    return self._json(200, {'ok': True, 'mode': app.mode})
                if path == '/stream':
                    return self._stream()
                return self._json(404, {'error': 'not found'})
            except (BrokenPipeError, ConnectionResetError):
                pass

        def _stream(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('X-Accel-Buffering', 'no')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            period = 1.0 / STREAM_HZ
            try:
                self.wfile.write(b'retry: 1000\n\n')
                nxt = time.monotonic()
                while not app.closing.is_set():
                    self.wfile.write(b'data: ' + app.snapshot_json().encode() + b'\n\n')
                    self.wfile.flush()
                    nxt += period
                    time.sleep(max(0.0, nxt - time.monotonic()))
                    if time.monotonic() - nxt > 1.0:        # client stalled: do not try to catch up
                        nxt = time.monotonic()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        def do_POST(self):
            path = urlparse(self.path).path
            if path in ('/api/hw/launch', '/api/hw/land', '/api/hw/kill', '/api/hw/stop', '/api/hw/battery'):
                return self._hw_post(path)
            if path not in ('/api/sim/start', '/api/sim/stop'):
                return self._json(404, {'error': 'not found'})
            if app.mode != 'sim':                         # checked before reading anything: hardware is read-only
                return self._json(403, {'error': 'hardware mode is read-only: simulation control is disabled'})
            if 'application/json' not in (self.headers.get('Content-Type') or ''):
                return self._json(415, {'error': 'Content-Type must be application/json'})
            try:
                n = min(int(self.headers.get('Content-Length') or 0), 65536)
                body = json.loads(self.rfile.read(n) or b'{}')
            except (ValueError, OSError):
                return self._json(400, {'error': 'invalid JSON body'})
            code, obj = app.sim_start(body) if path == '/api/sim/start' else app.sim_stop()
            return self._json(code, obj)

        def _hw_post(self, path):
            if app.hw is None:                            # read-only unless -p control:=true
                return self._json(403, {'error': 'hardware control is off: start the dashboard with -p control:=true'})
            origin = self.headers.get('Origin')
            if origin and urlparse(origin).netloc != (self.headers.get('Host') or ''):
                return self._json(403, {'error': 'cross-origin request refused'})
            if 'application/json' not in (self.headers.get('Content-Type') or ''):
                return self._json(415, {'error': 'Content-Type must be application/json'})
            try:
                n = min(int(self.headers.get('Content-Length') or 0), 65536)
                body = json.loads(self.rfile.read(n) or b'{}')
            except (ValueError, OSError):
                return self._json(400, {'error': 'invalid JSON body'})
            code, obj = app.hw_post(path, body)
            return self._json(code, obj)

    return Handler


# ====================================================================================================== ROS node
def _hardware_camera(hardware_config: str) -> dict | None:
    """camera mount from hardware.yaml (plain YAML read; no validation, display only)."""
    import yaml
    f = Path(hardware_config) if hardware_config else None
    if f is None:
        d = find_dir('config')
        f = None if d is None else d / 'hardware.yaml'
    try:
        cam = (yaml.safe_load(f.read_text()) or {}).get('camera') or {}
        w, h = float(cam.get('request_width', 1280)), float(cam.get('request_height', 720))
        return {'x': float(cam.get('mount_x_m', 0.24)), 'y': float(cam.get('mount_y_m', -0.05)),
                'height_m': float(cam.get('mount_height_m', 2.80)), 'hfov_deg': 90.0, 'aspect': w / h}
    except Exception:  # noqa: BLE001
        return None


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Vector3Stamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    from .v4_common import read_traj_msg

    rclpy.init(args=args)
    # wall clock always: the stream must not freeze with a paused / stopped simulation /clock
    node = Node('swarm_dashboard', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, False)])
    if node.get_parameter('use_sim_time').value:
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])
    for k, v in [('mode', 'hardware'), ('port', 8085), ('host', ''), ('overlay_url', ''),
                 ('control', False), ('camera_jpeg', CAMERA_JPEG_DEFAULT), ('hw_log_dir', ''),
                 ('params_file', ''), ('hardware_config', ''), ('scenarios_dir', ''),
                 ('camera_height_m', -1.0), ('camera_hfov_deg', -1.0), ('camera_x_m', float('nan')),
                 ('camera_y_m', float('nan')), ('sep_warn_m', 0.55), ('sep_crit_m', 0.40),
                 ('err_warn_cm', 8.0), ('err_crit_cm', 15.0)]:
        node.declare_parameter(k, v)
    g = lambda k: node.get_parameter(k).value  # noqa: E731
    mode = str(g('mode')).strip().lower()
    log = node.get_logger()
    if mode not in ('hardware', 'sim'):
        log.error(f"mode must be 'hardware' or 'sim' (got {mode!r})")
        node.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(2)
    if mode == 'sim' and os.environ.get('ROS_DOMAIN_ID', '0').strip() == FLIGHT_DOMAIN_ID:
        log.error(f'mode:=sim refused on ROS_DOMAIN_ID={FLIGHT_DOMAIN_ID} (live-flight domain): a simulated executive '
                  f'would publish /swarm/arm_cmd to the real drones. Use e.g. export ROS_DOMAIN_ID=77')
        node.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(2)
    camera = _hardware_camera(str(g('hardware_config'))) if mode == 'hardware' else None
    control = bool(g('control')) and mode == 'hardware'
    if bool(g('control')) and mode != 'hardware':
        log.warning('control:=true is for mode:=hardware only; ignored')
    app = DashboardApp(mode=mode, overlay_url=str(g('overlay_url')), params_file=str(g('params_file')),
                       scenarios_dir=str(g('scenarios_dir')), camera=camera,
                       thresholds={k: float(g(k)) for k in ('sep_warn_m', 'sep_crit_m', 'err_warn_cm', 'err_crit_cm')},
                       control=control, camera_jpeg=str(g('camera_jpeg')), hw_log_dir=str(g('hw_log_dir')))
    if app.hw is not None:
        # created at start-up so DDS discovery is done long before a LAND / KILL click (a fresh publisher can lose
        # its first messages). Reliable, depth 10: the same QoS as ./operator.sh and the supervisor / bridge.
        land_pub = node.create_publisher(String, '/swarm/supervisor_request', 10)
        arm_pub = node.create_publisher(String, '/swarm/arm_cmd', 10)

        def publish_land():
            m = String()
            m.data = json.dumps(LAND_REQUEST)
            for _ in range(3):
                land_pub.publish(m)
                time.sleep(0.05)
            log.warning('DASHBOARD: LAND requested for every drone')

        def publish_kill():
            m = String()
            m.data = json.dumps({'drones': {d: False for d in KILL_IDS}, 'source': 'dashboard',
                                 'reason': 'OPERATOR_KILL'})
            arm_pub.publish(m)                          # first one NOW, then repeats from a thread
            log.error('DASHBOARD: KILL (disarm every drone)')

            def again():
                for _ in range(10):
                    time.sleep(0.1)
                    arm_pub.publish(m)
            threading.Thread(target=again, name='dashboard-kill', daemon=True).start()

        app.hw.publish_land, app.hw.publish_kill = publish_land, publish_kill
    for key, par in (('height_m', 'camera_height_m'), ('hfov_deg', 'camera_hfov_deg')):
        if float(g(par)) > 0:
            app.camera[key] = float(g(par))
    for key, par in (('x', 'camera_x_m'), ('y', 'camera_y_m')):
        if math.isfinite(float(g(par))):
            app.camera[key] = float(g(par))
    atexit.register(app.shutdown)
    st = app.state
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)

    def on_odom(d, m):
        p, v = m.pose.pose.position, m.twist.twist.linear
        c = m.pose.covariance
        sig = math.sqrt(max(0.0, c[0], c[7], c[14]))
        st.on_odom(d, (p.x, p.y, p.z), (v.x, v.y, v.z), sig)

    def on_desired(m):
        r = read_traj_msg(m)
        if r is not None:
            st.on_desired({d: pva[0] for d, pva in r[1].items()})

    for d in DRONE_IDS:
        node.create_subscription(Odometry, f'/swarm/{d}/estimated_state', lambda m, d=d: on_odom(d, m), qos)
        node.create_subscription(Vector3Stamped, f'/swarm/{d}/heading',
                                 lambda m, d=d: st.on_heading(d, m.vector.z), qos)
        node.create_subscription(Vector3Stamped, f'/swarm/{d}/ground_truth_rpy',
                                 lambda m, d=d: st.on_rpy(d, m.vector.x, m.vector.y, m.vector.z), qos)
        node.create_subscription(String, f'/swarm/{d}/telemetry', lambda m, d=d: st.on_raw(f'tel/{d}', m.data), qos)
        node.create_subscription(String, f'/swarm/{d}/estimator_health',
                                 lambda m, d=d: st.on_raw(f'health/{d}', m.data), qos)
    for key, topic in (('mission', '/swarm/mission_status'), ('formation', '/swarm/formation_status'),
                       ('supervisor', '/swarm/supervisor_status'), ('control', '/swarm/control_status')):
        node.create_subscription(String, topic, lambda m, key=key: st.on_raw(key, m.data), qos)
    node.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory', on_desired, qos)

    # host '' = automatic: every interface when read-only (as before); this machine only when it can fly drones
    # (a Windows browser still reaches WSL's localhost). -p host:=0.0.0.0 exposes the controls to the network.
    host_req = str(g('host')).strip() or ('127.0.0.1' if control else '0.0.0.0')
    host, port = app.serve(host_req, int(g('port')))
    log.info(f'dashboard ({mode.upper()}) on http://{host}:{port}/  params {app.base_params.get("_path", "?")}'
             + (f'  [CONTROL ON: launch / land / kill real drones, ROS_DOMAIN_ID='
                f'{os.environ.get("ROS_DOMAIN_ID", "0")}; keep ./kill.sh ready]' if control else
                '  [read-only, publishes nothing]' if mode == 'hardware' else
                f'  [sim sandbox, ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}]'))
    if app.static_dir is None or not (app.static_dir / 'vendor' / 'three.min.js').is_file():
        log.warning('dashboard/vendor/three.min.js not found: the 3-D view will not load (see dashboard/README.md)')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if app.hw is not None and app.hw.mission.running():
            log.warning(f'dashboard exits; the hardware mission (pid {app.hw.mission.status()["pid"]}) KEEPS RUNNING. '
                        f'Land with ./operator.sh land, kill with ./kill.sh')
        app.shutdown()                       # kills the sim process group (if any) before ROS goes away
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
