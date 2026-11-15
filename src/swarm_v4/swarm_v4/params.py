"""Loads config/drone_params.yaml: the ONE file holding the important drone / mission parameters.

WHAT THIS FILE DOES:
  Reads the YAML (friendly names + units, see the file's comments) and turns it into keyword overrides for the
  dataclasses the code already uses:
      planner_overrides()     -> planner.models.PlannerConfig   (speed limits, hover height, formation, wave, rotation)
      controller_overrides()  -> controller.core.Config         (PID gains, speed/accel/tilt limits, yaw)
      supervisor_overrides()  -> controller.supervisor.SupervisorConfig (landing, perception loss, failsafe)
      takeoff()               -> executive climb speed / acceleration / stagger
  The SAME file feeds the ROS nodes (v4_executive_node, v4_supervisor_node, controller_node) and the offline
  mission (mission/executive.py), so they cannot drift apart.

WHICH FILE:
  1. an explicit path (ROS parameter / launch argument `params_file:=/path/x.yaml`)
  2. environment variable SWARM_PARAMS_FILE
  3. the source tree's src/swarm_v4/config/drone_params.yaml (edits take effect without rebuilding)
  4. the installed share/swarm_v4/config/drone_params.yaml
  No file found -> {} (the dataclass defaults are used).

  Unknown sections/keys raise ValueError naming the key: a typo must never be silently ignored.
"""
from __future__ import annotations

import math
import os
from pathlib import Path

FILE_NAME = 'drone_params.yaml'
ENV_VAR = 'SWARM_PARAMS_FILE'

# section -> allowed keys (None = value may be null)
SCHEMA = {
    # optional: flight volume of the test site (origin = centre of the floor). Absent = the built-in 6 m arena.
    'arena': {'size_x_m', 'size_y_m', 'max_height_m'},
    'flight': {'max_speed_mps', 'max_accel_xy_mps2', 'max_accel_z_mps2', 'max_tilt_deg', 'hover_height_m'},
    'formation': {'spacing_m', 'slot_margin_m', 'acquisition_speed_mps', 'acquisition_accel_mps2',
                  'acquisition_schedule', 'safety_early_margin_m'},
    'wave': {'amplitude_m', 'period_s', 'wavelengths_across_formation', 'ramp_s'},
    'rotation': {'period_s', 'angular_velocity_radps', 'ramp_s'},
    'takeoff': {'climb_speed_mps', 'climb_accel_mps2', 'stagger_s'},
    'landing': {'sink_mps', 'touchdown_sink_mps', 'slowdown_height_m', 'start_ramp_s', 'max_lead_m',
                'touchdown_height_m', 'touchdown_speed_mps', 'touchdown_dwell_s'},
    'pid': {'pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd', 'derivative_filter_tau_s', 'outer_hz',
            'int_accel_limit_xy', 'int_accel_limit_z', 'yaw_kp', 'yaw_rate_max_radps'},
    'perception_loss': {'coast_s', 'hold_gap_s', 'lost_gap_s', 'hold_timeout_s'},
    # v5 supervisor failsafes (names = SupervisorConfig field names; see the YAML comments)
    'failsafe': {'link_loss_hold_s', 'link_loss_land_s', 'keepout_base_m', 'land_column_min_xy_m', 'block_hold_s',
                 'block_land_s', 'open_loop_max_s', 'thrust_margin_mps2', 'alt_deficit_m', 'batt_warn_v',
                 'batt_land_v', 'rtt_hold_s', 'rtt_land_s', 'acquire_timeout_s', 'max_airborne_s', 'min_flying'},
}


def default_path() -> Path | None:
    env = os.environ.get(ENV_VAR, '').strip()
    if env:
        return Path(env)
    src = Path(__file__).resolve().parent.parent / 'config' / FILE_NAME
    if src.is_file():
        return src
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory('swarm_v4')) / 'config' / FILE_NAME
        if share.is_file():
            return share
    except Exception:  # not in a ROS environment / package not installed
        pass
    return None


def load_params(path: str | os.PathLike | None = None) -> dict:
    """Parsed and validated YAML as {section: {key: value}}. Empty path -> default_path()."""
    p = Path(path) if path not in (None, '') else default_path()
    if p is None:
        return {}
    if not p.is_file():
        raise FileNotFoundError(f'drone params file not found: {p}')
    import yaml

    with open(p) as f:
        data = yaml.safe_load(f) or {}
    validate(data, str(p))
    data = {k: dict(v or {}) for k, v in data.items()}
    data['_path'] = str(p)
    return data


def validate(data: dict, where: str = 'params'):
    if not isinstance(data, dict):
        raise ValueError(f'{where}: top level must be a mapping of sections')
    for sec, body in data.items():
        if sec not in SCHEMA:
            raise ValueError(f'{where}: unknown section {sec!r} (allowed: {", ".join(sorted(SCHEMA))})')
        if body is None:
            continue
        if not isinstance(body, dict):
            raise ValueError(f'{where}: section {sec!r} must be a mapping')
        for k, v in body.items():
            if k not in SCHEMA[sec]:
                raise ValueError(f'{where}: unknown key {sec}.{k} (allowed: {", ".join(sorted(SCHEMA[sec]))})')
            if k in ('pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd'):
                if not (isinstance(v, (list, tuple)) and len(v) == 3 and all(_num(x) for x in v)):
                    raise ValueError(f'{where}: {sec}.{k} must be a list [x, y, z] of numbers, got {v!r}')
            elif k == 'acquisition_schedule':
                if v not in ('parallel', 'sequential'):
                    raise ValueError(f'{where}: {sec}.{k} must be parallel or sequential')
            elif v is None and k in ('angular_velocity_radps', 'acquisition_speed_mps', 'acquisition_accel_mps2', 'min_flying'):
                continue
            elif not _num(v):
                raise ValueError(f'{where}: {sec}.{k} must be a number, got {v!r}')


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _put(out, d, key, field, conv=float):
    if key in d and d[key] is not None:
        out[field] = conv(d[key])


# PlannerConfig.boundary_margin / z_min: the built-in controller geofence (+-2.78 m, 0.42..2.18 m) and supervisor
# area are the built-in planner arena (+-3 m, 0.2..2.4 m) shrunk by these. An `arena:` section keeps that relation.
ARENA_BOUNDARY_MARGIN_M = 0.22
ARENA_Z_MIN_M = 0.20


def arena_box(p: dict):
    """(half x, half y, max height) from the optional `arena` section, or None when it is absent."""
    a = p.get('arena') or {}
    if not a:
        return None
    missing = [k for k in ('size_x_m', 'size_y_m', 'max_height_m') if a.get(k) is None]
    if missing:
        raise ValueError(f'arena: needs size_x_m, size_y_m and max_height_m (missing: {", ".join(missing)})')
    sx, sy, zmax = float(a['size_x_m']), float(a['size_y_m']), float(a['max_height_m'])
    if min(sx, sy) < 1.0 or not 0.8 <= zmax <= 20.0:
        raise ValueError('arena: size_x_m / size_y_m must be >= 1 m and max_height_m within 0.8..20 m')
    return sx / 2.0, sy / 2.0, zmax


def planner_overrides(p: dict) -> dict:
    """PlannerConfig keyword overrides."""
    out = {}
    box = arena_box(p)
    if box is not None:
        hx, hy, zmax = box
        out.update(x_min=-hx, x_max=hx, y_min=-hy, y_max=hy, z_max=zmax)
    fl, fo, wv, ro = (p.get(s, {}) for s in ('flight', 'formation', 'wave', 'rotation'))
    _put(out, fl, 'max_speed_mps', 'velocity_max')
    _put(out, fl, 'max_accel_xy_mps2', 'accel_max')
    _put(out, fl, 'hover_height_m', 'hover_z')
    _put(out, fo, 'spacing_m', 'nominal_spacing')
    _put(out, fo, 'slot_margin_m', 'slot_margin_m')
    _put(out, fo, 'safety_early_margin_m', 'safety_early_margin_m')
    _put(out, fo, 'acquisition_schedule', 'acquisition_schedule', str)
    for key, field in (('acquisition_speed_mps', 'acquisition_velocity_max'),
                       ('acquisition_accel_mps2', 'acquisition_accel_max')):
        if key in fo:
            out[field] = None if fo[key] is None else float(fo[key])
    _put(out, wv, 'amplitude_m', 'wave_amplitude')
    _put(out, wv, 'period_s', 'wave_period_s')
    _put(out, wv, 'wavelengths_across_formation', 'wave_cycles')
    _put(out, wv, 'ramp_s', 'wave_ramp_s')
    _put(out, ro, 'period_s', 'rotation_period_s')
    if ro.get('angular_velocity_radps') is not None:  # angular velocity wins over the period
        w = float(ro['angular_velocity_radps'])
        if w <= 0:
            raise ValueError('rotation.angular_velocity_radps must be > 0 (use a large period_s for a slow spin)')
        out['rotation_period_s'] = 2 * math.pi / w
    _put(out, ro, 'ramp_s', 'rotation_ramp_s')
    return out


def controller_overrides(p: dict) -> dict:
    """controller.core.Config keyword overrides (numpy arrays for the per-axis gains)."""
    import numpy as np

    out = {}
    box = arena_box(p)
    if box is not None:      # geofence = arena shrunk by the planner's boundary margin (as the built-in values are)
        hx, hy, zmax = box
        m = ARENA_BOUNDARY_MARGIN_M
        out['min_xyz'] = (-hx + m, -hy + m, ARENA_Z_MIN_M + m)
        out['max_xyz'] = (hx - m, hy - m, zmax - m)
    fl, pid = p.get('flight', {}), p.get('pid', {})
    _put(out, fl, 'max_speed_mps', 'max_vel')
    _put(out, fl, 'max_accel_xy_mps2', 'max_accel_xy')
    _put(out, fl, 'max_accel_z_mps2', 'max_accel_z')
    if 'max_tilt_deg' in fl:
        out['max_tilt_rad'] = math.radians(float(fl['max_tilt_deg']))
    for k in ('pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd'):
        if k in pid:
            out[k] = np.array(pid[k], float)
    for k in ('derivative_filter_tau_s', 'outer_hz', 'int_accel_limit_xy', 'int_accel_limit_z', 'yaw_kp'):
        _put(out, pid, k, k)
    _put(out, pid, 'yaw_rate_max_radps', 'yaw_rate_max')
    return out


def supervisor_overrides(p: dict) -> dict:
    """controller.supervisor.SupervisorConfig keyword overrides."""
    out = {}
    box = arena_box(p)
    if box is not None:
        hx, hy, zmax = box
        m = ARENA_BOUNDARY_MARGIN_M
        out['area'] = (-hx + m, hx - m, -hy + m, hy - m)
        out['z_range'] = (-0.10, zmax - 0.20)
    la, pl = p.get('landing', {}), p.get('perception_loss', {})
    _put(out, la, 'sink_mps', 'land_sink_mps')
    _put(out, la, 'touchdown_sink_mps', 'land_touchdown_sink_mps')
    _put(out, la, 'slowdown_height_m', 'land_slowdown_height_m')
    _put(out, la, 'start_ramp_s', 'land_start_ramp_s')
    _put(out, la, 'max_lead_m', 'land_max_lead_m')
    _put(out, la, 'touchdown_height_m', 'touchdown_z_m')
    _put(out, la, 'touchdown_speed_mps', 'touchdown_speed_mps')
    _put(out, la, 'touchdown_dwell_s', 'touchdown_dwell_s')
    for k in ('coast_s', 'hold_gap_s', 'lost_gap_s', 'hold_timeout_s'):
        _put(out, pl, k, k)
    fs = p.get('failsafe', {}) or {}
    for k in sorted(SCHEMA['failsafe'] - {'min_flying'}):
        _put(out, fs, k, k)
    _put(out, fs, 'min_flying', 'min_flying', int)
    return out


def takeoff(p: dict, speed=0.30, accel=0.40, stagger=0.60) -> tuple[float, float, float]:
    """(climb speed m/s, climb acceleration m/s^2, stagger s); arguments are the fallbacks."""
    t = p.get('takeoff', {})
    v, a, s = float(t.get('climb_speed_mps', speed)), float(t.get('climb_accel_mps2', accel)), float(
        t.get('stagger_s', stagger))
    if v <= 0 or a <= 0 or s < 0:
        raise ValueError('takeoff: climb_speed_mps and climb_accel_mps2 must be > 0, stagger_s >= 0')
    return v, a, s


# The mission's fixed planner choices that used to be hard-coded in both executives; the YAML overrides them.
MISSION_PLANNER_BASE = dict(acquisition_schedule='parallel', nominal_spacing=0.68, safety_early_margin_m=0.12,
                            acquisition_velocity_max=0.22, acquisition_accel_max=0.40, slot_margin_m=0.25)


def mission_planner_kwargs(p: dict, **extra) -> dict:
    """Keyword arguments for the mission's PlannerConfig: built-in mission base <- YAML <- explicit extras."""
    return {**MISSION_PLANNER_BASE, **planner_overrides(p), **extra}


# Share of the controller's vertical acceleration limit the wave FEEDFORWARD may use (the rest is feedback headroom).
WAVE_Z_ACCEL_SHARE = 0.8
DEFAULT_MAX_ACCEL_Z = 0.55  # controller.core.Config.max_accel_z


def check_mission(pcfg, tasks, p: dict | None = None) -> list[str]:
    """Start-up check of the wave (not mid-mission, when the planner would refuse to start it).

    Uses the TRUE peak speed/acceleration of the reference (planner.mission.nominal_wave_peaks). If only the
    amplitude ramp-up (wave.ramp_s) is too abrupt, the ramp is lengthened until the wave fits and a note is returned;
    if even the steady wave cannot be flown, a ValueError explains which value to change. Mutates pcfg.wave_ramp_s.
    """
    from swarm_v4.planner.mission import nominal_wave_peaks

    pcfg.check()
    notes = []
    if 'circle' in tasks and abs(pcfg.wave_cycles - round(pcfg.wave_cycles)) > 1e-9:
        raise ValueError(f'wave.wavelengths_across_formation={pcfg.wave_cycles:g}: the circle formation needs a whole '
                         f'number of wavelengths (the ring closes on itself)')
    zmax = float((p or {}).get('flight', {}).get('max_accel_z_mps2', DEFAULT_MAX_ACCEL_Z))
    a_budget = min(pcfg.accel_max, WAVE_Z_ACCEL_SHARE * zmax)
    A, w = pcfg.wave_amplitude, 2 * math.pi / pcfg.wave_period_s
    if A * w > pcfg.velocity_max:
        raise ValueError(f'wave too fast: amplitude {A:g} m / period {pcfg.wave_period_s:g} s needs {A * w:.3f} m/s '
                         f'vertically > flight.max_speed_mps {pcfg.velocity_max:g}. Lower wave.amplitude_m or raise '
                         f'wave.period_s')
    if A * w * w > a_budget:
        raise ValueError(f'wave too sharp: amplitude {A:g} m / period {pcfg.wave_period_s:g} s needs '
                         f'{A * w * w:.3f} m/s^2 vertically > {a_budget:.3f} ({WAVE_Z_ACCEL_SHARE:.0%} of '
                         f'flight.max_accel_z_mps2 {zmax:g}, the rest is feedback headroom). Lower wave.amplitude_m '
                         f'or raise wave.period_s (needs period >= '
                         f'{2 * math.pi * math.sqrt(A / a_budget):.2f} s at this amplitude)')
    ramp0 = pcfg.wave_ramp_s
    while True:
        v, a = nominal_wave_peaks(pcfg, 'line')  # vertical part; the planner re-checks with the rotation
        if v <= pcfg.velocity_max + 1e-9 and a <= a_budget + 1e-9:
            break
        if pcfg.wave_ramp_s > 6 * pcfg.wave_period_s:
            raise ValueError(f'wave cannot be started within limits even with a {pcfg.wave_ramp_s:.1f} s ramp')
        pcfg.wave_ramp_s = round(pcfg.wave_ramp_s * 1.15 + 0.05, 2)
    if pcfg.wave_ramp_s != ramp0:
        notes.append(f'wave.ramp_s {ramp0:g} s -> {pcfg.wave_ramp_s:g} s so the amplitude ramp-up stays within '
                     f'{a_budget:.3f} m/s^2 vertical (peak now {a:.3f} m/s^2, {v:.3f} m/s)')
    pcfg.check()
    return notes


def summary(p: dict) -> str:
    """One-line description for logs."""
    return f"params file: {p.get('_path', '(none, built-in defaults)')}"
