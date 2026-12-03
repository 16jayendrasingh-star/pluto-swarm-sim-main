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
    'flight': {'max_speed_mps', 'max_accel_xy_mps2', 'max_accel_z_mps2', 'max_accel_z_down_mps2', 'max_tilt_deg',
               'hover_height_m',
               'max_position_sigma_m'},
    'formation': {'spacing_m', 'slot_margin_m', 'acquisition_speed_mps', 'acquisition_accel_mps2',
                  'acquisition_schedule', 'safety_early_margin_m', 'recovery_hold_height',
                  'line_angle_deg', 'line_center_xy', 'min_circle_radius_m', 'circle_radius_m',
                  'tracking_pause_m', 'settle_tol_m', 'settle_speed_m_s'},
    'wave': {'amplitude_m', 'period_s', 'wavelengths_across_formation', 'ramp_s', 'z_lead_s'},
    'rotation': {'period_s', 'angular_velocity_radps', 'ramp_s'},
    'takeoff': {'climb_speed_mps', 'climb_accel_mps2', 'stagger_s', 'ground_effect_rc', 'command_smoothing_s',
                'base_offset_rc', 'relift_push_rc', 'floor_row_free_below_m', 'floor_assist_rc'},
    'landing': {'sink_mps', 'touchdown_sink_mps', 'slowdown_height_m', 'start_ramp_s', 'max_lead_m',
                'touchdown_height_m', 'touchdown_speed_mps', 'touchdown_dwell_s'},
    'pid': {'pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd', 'derivative_filter_tau_s', 'outer_hz',
            'int_accel_limit_xy', 'int_accel_limit_z', 'yaw_kp', 'yaw_rate_max_radps', 'sink_catch_kv'},
    'perception_loss': {'coast_s', 'hold_gap_s', 'lost_gap_s', 'hold_timeout_s'},
    # 2026-11-30: ONE number for the closest two drones may ever get (centre to centre, metres). Sets the controller's
    # hard (tier-1) clearance, its comfort (tier-0) clearance = this + SEP_COMFORT_PAD_M, the supervisor's HOLD limit
    # and the planner's physical separation / planning clearance. Absent = the built-in values (0.36 / 0.42 m).
    # Optional per-layer overrides (2026-11-30): the controller / supervisor distances can be set below the planner's
    # min_separation_m, so the drones may come closer in flight WITHOUT shrinking the planned formation:
    #   controller_comfort_base_m  tier-0 base: repulsion starts at base + 3 sigma_pair (+ speed buffer)
    #   controller_hard_base_m     tier-1 base: stronger repulsion at base + 1 sigma_pair
    #   supervisor_hold_xy_m       SEPARATION_BREACH HOLD below this horizontal distance (vertical radius unchanged)
    'separation': {'min_separation_m', 'controller_comfort_base_m', 'controller_hard_base_m', 'supervisor_hold_xy_m'},
    # v5 supervisor failsafes (names = SupervisorConfig field names; see the YAML comments)
    'failsafe': {'link_loss_hold_s', 'link_loss_land_s', 'keepout_base_m', 'land_column_min_xy_m', 'block_hold_s',
                 'block_land_s', 'open_loop_max_s', 'thrust_margin_mps2', 'alt_deficit_m', 'batt_warn_v',
                 'batt_land_v', 'rtt_hold_s', 'rtt_land_s', 'acquire_timeout_s', 'max_airborne_s', 'min_flying',
                 'jump_m', 'max_sigma_m'},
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
            elif k == 'ground_effect_rc':
                _check_ground_effect(v, f'{where}: {sec}.{k}')
            elif sec == 'takeoff' and k == 'base_offset_rc':
                if not (_num(v) and -60.0 <= float(v) <= 0.0):
                    raise ValueError(f'{where}: takeoff.base_offset_rc must be a number in -60..0 RC counts, got {v!r}')
            elif sec == 'pid' and k == 'sink_catch_kv':
                if not (_num(v) and 0.0 <= float(v) <= 3.0):
                    raise ValueError(f'{where}: pid.sink_catch_kv must be a number in 0..3, got {v!r}')
            elif sec == 'takeoff' and k == 'relift_push_rc':
                if not (_num(v) and 0.0 <= float(v) <= 80.0):
                    raise ValueError(f'{where}: takeoff.relift_push_rc must be a number in 0..80 RC counts, got {v!r}')
            elif sec == 'takeoff' and k == 'floor_assist_rc':
                if not (_num(v) and 0.0 <= float(v) <= 40.0):
                    raise ValueError(f'{where}: takeoff.floor_assist_rc must be a number in 0..40 RC counts, got {v!r}')
            elif sec == 'takeoff' and k == 'floor_row_free_below_m':
                if not (_num(v) and 0.0 <= float(v) <= 0.60):
                    raise ValueError(f'{where}: takeoff.floor_row_free_below_m must be a number in 0..0.60 m, got {v!r}')
            elif k == 'acquisition_schedule':
                if v not in ('parallel', 'sequential'):
                    raise ValueError(f'{where}: {sec}.{k} must be parallel or sequential')
            elif k == 'settle_tol_m':
                if not (_num(v) and 0.05 <= float(v) <= 0.30):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0.05..0.30 m, got {v!r}')
            elif k == 'settle_speed_m_s':
                if not (_num(v) and 0.05 <= float(v) <= 0.40):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0.05..0.40 m/s, got {v!r}')
            elif k == 'tracking_pause_m':
                if not (_num(v) and 0.10 <= float(v) <= 0.50):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0.10..0.50 m, got {v!r}')
            elif k == 'min_circle_radius_m':
                if not (_num(v) and 0.0 <= float(v) <= 1.5):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0..1.5 m, got {v!r}')
            elif k == 'circle_radius_m' and v is not None:
                if not (_num(v) and 0.05 <= float(v) <= 20.0):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0.05..20.0 m (or null), got {v!r}')
            elif k == 'line_center_xy':
                if not (isinstance(v, (list, tuple)) and len(v) == 2 and all(_num(x) for x in v)):
                    raise ValueError(f'{where}: {sec}.{k} must be [x, y] in metres, got {v!r}')
            elif k == 'recovery_hold_height':
                if not isinstance(v, bool):
                    raise ValueError(f'{where}: {sec}.{k} must be true or false, got {v!r}')
            elif v is None and k in ('angular_velocity_radps', 'acquisition_speed_mps', 'acquisition_accel_mps2',
                                     'min_flying', 'circle_radius_m'):
                continue
            elif not _num(v):
                raise ValueError(f'{where}: {sec}.{k} must be a number, got {v!r}')
            elif k == 'command_smoothing_s' and not 0.0 <= v <= 0.5:
                raise ValueError(f'{where}: {sec}.{k} must be in 0.0..0.5 s (0 = off), got {v!r}')
            elif k == 'max_accel_z_down_mps2' and not 0.1 <= v <= 3.0:
                raise ValueError(f'{where}: {sec}.{k} must be in 0.1..3.0 m/s^2 (a positive downward limit), got {v!r}')


def _check_ground_effect(v, where):
    """[[z_m, rc_counts], ...]: z strictly increasing in 0..1 m, counts in -150..0, the last one 0 (no offset above)."""
    ok = isinstance(v, (list, tuple)) and len(v) >= 1 and all(
        isinstance(p, (list, tuple)) and len(p) == 2 and _num(p[0]) and _num(p[1]) for p in v)
    if ok:
        zs, rs = [float(p[0]) for p in v], [float(p[1]) for p in v]
        ok = (all(0.0 <= z <= 1.0 for z in zs) and all(b > a for a, b in zip(zs, zs[1:]))
              and all(-150.0 <= r <= 0.0 for r in rs) and rs[-1] == 0.0)
    if not ok:
        raise ValueError(f'{where} must be [[z_m, rc_counts], ...] with z increasing in 0..1 m, counts in -150..0 and '
                         f'the last count 0, got {v!r}')


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _put(out, d, key, field, conv=float):
    if key in d and d[key] is not None:
        out[field] = conv(d[key])


# PlannerConfig.boundary_margin / z_min: the built-in controller geofence (+-2.78 m, 0.42..2.18 m) and supervisor
# area are the built-in planner arena (+-3 m, 0.2..2.4 m) shrunk by these. An `arena:` section keeps that relation.
ARENA_BOUNDARY_MARGIN_M = 0.22
# 2026-12-01: the in-flight x/y geofence (controller, supervisor area, planner inside()) sits ON the arena edge: a fixed
# 3 x 3 m fence on the 3 x 3 m floor. Was 0.22 (= ARENA_BOUNDARY_MARGIN_M -> +-1.28 m). z limits still use the margin.
ARENA_FENCE_XY_INSET_M = 0.0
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


SEP_COMFORT_PAD_M = 0.0    # controller tier-0 uses the same base distance; its 3-sigma term (~0.19 m on hardware) is the comfort
SEP_PLANNING_PAD_M = 0.12  # planner clearance >= minimum + runtime gate pad 0.06 + 3 sigma at 1.2 cm + 1 cm


def min_separation(p: dict) -> float | None:
    v = (p.get('separation') or {}).get('min_separation_m')
    if v is None:
        return None
    v = float(v)
    if not 0.30 <= v <= 1.50:
        raise ValueError(f'separation.min_separation_m must be 0.30..1.50 m, got {v}')
    return v


def layer_separations(p: dict) -> tuple[float | None, float | None, float | None]:
    """(controller comfort base, controller hard base, supervisor HOLD xy) from the optional per-layer keys.

    Each absent key falls back to min_separation_m's derivation (None here). They may only LOWER the in-flight limits
    below the planner's minimum (the planner never uses them), and must keep the layers ordered:
    supervisor HOLD <= controller hard base <= controller comfort base <= min_separation_m."""
    s = p.get('separation') or {}
    sep = min_separation(p)
    vals = []
    for k in ('controller_comfort_base_m', 'controller_hard_base_m', 'supervisor_hold_xy_m'):
        v = s.get(k)
        if v is not None:
            v = float(v)
            if not 0.25 <= v <= 1.50:
                raise ValueError(f'separation.{k} must be 0.25..1.50 m, got {v}')
            if sep is not None and v > sep:
                raise ValueError(f'separation.{k} ({v}) must not exceed min_separation_m ({sep})')
        vals.append(v)
    comfort, hard, hold = vals
    if comfort is not None and hard is not None and hard > comfort:
        raise ValueError(f'separation.controller_hard_base_m ({hard}) must not exceed controller_comfort_base_m ({comfort})')
    if hold is not None and hard is not None and hold > hard:
        raise ValueError(f'separation.supervisor_hold_xy_m ({hold}) must not exceed controller_hard_base_m ({hard})')
    return comfort, hard, hold


def planner_overrides(p: dict) -> dict:
    """PlannerConfig keyword overrides."""
    out = {}
    sep = min_separation(p)
    if sep is not None:
        out.update(physical_sep_m=sep, planning_clearance_m=max(0.50, sep + SEP_PLANNING_PAD_M))
    box = arena_box(p)
    if box is not None:
        hx, hy, zmax = box
        # 2026-12-01: x/y limit = the arena edge itself (fixed 3 x 3 m fence); z keeps boundary_margin (0.42..2.00 m).
        # Formation slots stay inset (geometry: boundary_margin + slot_margin_m).
        out.update(x_min=-hx, x_max=hx, y_min=-hy, y_max=hy, z_max=zmax, boundary_margin_xy=ARENA_FENCE_XY_INSET_M)
    fl, fo, wv, ro = (p.get(s, {}) for s in ('flight', 'formation', 'wave', 'rotation'))
    _put(out, fl, 'max_speed_mps', 'velocity_max')
    _put(out, fl, 'max_accel_xy_mps2', 'accel_max')
    _put(out, fl, 'hover_height_m', 'hover_z')
    _put(out, fl, 'max_position_sigma_m', 'max_sigma_m')       # planner refuses to plan above this (PLAN_FAILED)
    _put(out, fo, 'spacing_m', 'nominal_spacing')
    _put(out, fo, 'slot_margin_m', 'slot_margin_m')
    _put(out, fo, 'safety_early_margin_m', 'safety_early_margin_m')
    _put(out, fo, 'acquisition_schedule', 'acquisition_schedule', str)
    if fo.get('line_angle_deg') is not None:   # 2026-12-01: fixed line pose (hardware): no angle / centre search
        out['line_angle_deg'] = float(fo['line_angle_deg'])
    if fo.get('min_circle_radius_m') is not None:   # 2026-12-01: lower bound for the auto circle radius
        out['min_circle_radius_m'] = float(fo['min_circle_radius_m'])
    if fo.get('circle_radius_m') is not None:
        out['circle_radius_m'] = float(fo['circle_radius_m'])
    for k in ('settle_tol_m', 'settle_speed_m_s'):   # 2026-12-02 (tag gate): ACQUIRE -> WAVE start condition (hardware)
        if fo.get(k) is not None:
            out[k] = float(fo[k])
    if fo.get('tracking_pause_m') is not None:   # 2026-12-02 (tag m1pause): ACQUIRE -> RECOVERY when a drone is this far off
        out['tracking_pause_m'] = float(fo['tracking_pause_m'])
    if fo.get('line_center_xy') is not None:
        out['line_center_xy'] = tuple(float(v) for v in fo['line_center_xy'])
    if 'recovery_hold_height' in fo:          # 2026-12-01: RECOVERY brake keeps the planned height (hardware)
        out['recovery_hold_z'] = bool(fo['recovery_hold_height'])
    for key, field in (('acquisition_speed_mps', 'acquisition_velocity_max'),
                       ('acquisition_accel_mps2', 'acquisition_accel_max')):
        if key in fo:
            out[field] = None if fo[key] is None else float(fo[key])
    _put(out, wv, 'amplitude_m', 'wave_amplitude')
    _put(out, wv, 'period_s', 'wave_period_s')
    _put(out, wv, 'wavelengths_across_formation', 'wave_cycles')
    _put(out, wv, 'ramp_s', 'wave_ramp_s')
    _put(out, wv, 'z_lead_s', 'wave_z_lead_s')   # 2026-12-03 (tag wavelead): height-loop lag compensation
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
    if box is not None:      # 2026-12-01: x/y fence = arena edge (+-1.5 m on the 3 x 3 m floor); z = arena shrunk by the margin
        hx, hy, zmax = box
        m = ARENA_BOUNDARY_MARGIN_M
        f = ARENA_FENCE_XY_INSET_M
        out['min_xyz'] = (-hx + f, -hy + f, ARENA_Z_MIN_M + m)
        out['max_xyz'] = (hx - f, hy - f, zmax - m)
    fl, pid = p.get('flight', {}), p.get('pid', {})
    _put(out, fl, 'max_speed_mps', 'max_vel')
    _put(out, fl, 'max_accel_xy_mps2', 'max_accel_xy')
    _put(out, fl, 'max_accel_z_mps2', 'max_accel_z')
    _put(out, fl, 'max_accel_z_down_mps2', 'max_accel_z_down')
    if 'max_tilt_deg' in fl:
        out['max_tilt_rad'] = math.radians(float(fl['max_tilt_deg']))
    for k in ('pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd'):
        if k in pid:
            out[k] = np.array(pid[k], float)
    for k in ('derivative_filter_tau_s', 'outer_hz', 'int_accel_limit_xy', 'int_accel_limit_z', 'yaw_kp'):
        _put(out, pid, k, k)
    _put(out, pid, 'yaw_rate_max_radps', 'yaw_rate_max')
    sep = min_separation(p)
    if sep is not None:
        out.update(hard_sep=sep, nominal_sep=max(0.42, sep + SEP_COMFORT_PAD_M))
    comfort, hard, _ = layer_separations(p)
    if hard is not None:
        out['hard_sep'] = hard
    if comfort is not None:
        out['nominal_sep'] = comfort
    if out.get('hard_sep', 0.0) > out.get('nominal_sep', 1e9):    # keep tier-0 >= tier-1 when only one key is set
        out['hard_sep'] = out['nominal_sep']
    sm = (p.get('takeoff') or {}).get('command_smoothing_s')
    if sm is not None:
        out['takeoff_az_smoothing_s'] = float(sm)
    bo = (p.get('takeoff') or {}).get('base_offset_rc')
    if bo is not None:
        out['takeoff_base_offset_rc'] = float(bo)
    sc = (p.get('pid') or {}).get('sink_catch_kv')
    if sc is not None:
        out['sink_catch_kv'] = float(sc)
    rp = (p.get('takeoff') or {}).get('relift_push_rc')
    if rp is not None:
        out['relift_push_rc'] = float(rp)
    fa = (p.get('takeoff') or {}).get('floor_assist_rc')
    if fa is not None:
        out['floor_assist_rc'] = float(fa)
    fr = (p.get('takeoff') or {}).get('floor_row_free_below_m')
    if fr is not None:
        out['floor_row_free_below_m'] = float(fr)
    ge =p.get('takeoff', {}).get('ground_effect_rc')
    if ge:
        out['ground_effect_rc'] = tuple((float(z), float(r)) for z, r in ge)
    return out


def supervisor_overrides(p: dict) -> dict:
    """controller.supervisor.SupervisorConfig keyword overrides."""
    out = {}
    box = arena_box(p)
    if box is not None:
        hx, hy, zmax = box
        f = ARENA_FENCE_XY_INSET_M      # 2026-12-01: operating area = the arena edge (was inset by 0.22 m)
        out['area'] = (-hx + f, hx - f, -hy + f, hy - f)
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
    sep = min_separation(p)
    if sep is not None:
        out.update(hard_sep_m=sep, sep_r_z_m=max(0.50, sep))
    _, _, hold = layer_separations(p)
    if hold is not None:
        out['hard_sep_m'] = hold          # horizontal HOLD radius only; sep_r_z_m (vertical, downwash) is unchanged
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


def _circle_fit_bounds(pcfg, box: tuple[float, float, float, float]) -> float:
    """Largest circle radius fitting inside `box` around arena center +/- CENTRE_OFFSETS_M."""
    from swarm_v4.planner.geometry import CENTRE_OFFSETS_M

    acx = 0.5 * (pcfg.x_min + pcfg.x_max)
    acy = 0.5 * (pcfg.y_min + pcfg.y_max)
    x0, x1, y0, y1 = box
    best = 0.0
    for dx, dy in CENTRE_OFFSETS_M:
        cx, cy = acx + dx, acy + dy
        fit = min(cx - x0, x1 - cx, cy - y0, y1 - cy)
        if fit > best:
            best = fit
    return float(best)


def _kinematic_max_circle_radius(pcfg, upper: float = 5.0) -> float:
    """Largest circle radius <= max(upper, 5.0) whose nominal wave + rotation fits speed & accel limits."""
    from swarm_v4.planner.mission import nominal_wave_peaks

    v0, a0 = nominal_wave_peaks(pcfg, 'line')
    if v0 > pcfg.velocity_max + 1e-9 or a0 > pcfg.accel_max + 1e-9:
        return 0.0
    hi = max(float(upper), 5.0)
    v_hi, a_hi = nominal_wave_peaks(pcfg, 'circle', hi)
    if v_hi <= pcfg.velocity_max + 1e-9 and a_hi <= pcfg.accel_max + 1e-9:
        return hi
    lo = 0.0
    for _ in range(32):
        mid = 0.5 * (lo + hi)
        vm, am = nominal_wave_peaks(pcfg, 'circle', mid)
        if vm <= pcfg.velocity_max + 1e-9 and am <= pcfg.accel_max + 1e-9:
            lo = mid
        else:
            hi = mid
    return float(lo)


def circle_radius_limits(pcfg, n: int | None = None,
                         camera_wave_bounds_xy: tuple[float, float, float, float] | None = None) -> dict:
    """Compute geometric, FOV, spacing, and kinematic bounds on circle formation radius (metres)."""
    from swarm_v4.planner.geometry import AUTO_RADIUS_PAD_M, MIN_SPACING_ABOVE_CLEARANCE_M, min_circle_radius

    margin = pcfg.boundary_margin + pcfg.slot_margin_m
    arena_box_xy = (pcfg.x_min + margin, pcfg.x_max - margin, pcfg.y_min + margin, pcfg.y_max - margin)
    arena_max_r = _circle_fit_bounds(pcfg, arena_box_xy)
    cam_bounds = camera_wave_bounds_xy if camera_wave_bounds_xy is not None else pcfg.camera_wave_bounds_xy
    if cam_bounds is not None:
        cam_max_r = _circle_fit_bounds(pcfg, cam_bounds)
        inter_box = (
            max(arena_box_xy[0], cam_bounds[0]), min(arena_box_xy[1], cam_bounds[1]),
            max(arena_box_xy[2], cam_bounds[2]), min(arena_box_xy[3], cam_bounds[3]),
        )
        geo_max_r = _circle_fit_bounds(pcfg, inter_box)
    else:
        cam_max_r = None
        geo_max_r = arena_max_r
    kin_max_r = _kinematic_max_circle_radius(pcfg, max(geo_max_r, 5.0))
    max_r = min(geo_max_r, kin_max_r)
    if n is not None and n >= 1:
        min_spacing = pcfg.planning_clearance_m + MIN_SPACING_ABOVE_CLEARANCE_M
        min_r = float(min_circle_radius(n, min_spacing)) if n > 1 else 0.05
        auto_r = max(float(min_circle_radius(n, pcfg.nominal_spacing)) + AUTO_RADIUS_PAD_M,
                     float(pcfg.min_circle_radius_m))
    else:
        min_r = 0.05
        auto_r = None
    return {
        'min_m': min_r,
        'max_m': max_r,
        'arena_max_m': arena_max_r,
        'camera_max_m': cam_max_r,
        'kinematic_max_m': kin_max_r,
        'auto_m': auto_r,
    }


def check_circle_radius(pcfg, n: int | None, radius: float,
                        camera_wave_bounds_xy: tuple[float, float, float, float] | None = None) -> dict:
    """Validate whether a circle radius (m) is geometrically, optically, and kinematically feasible."""
    from swarm_v4.planner.geometry import MIN_SPACING_ABOVE_CLEARANCE_M, min_circle_radius
    from swarm_v4.planner.mission import nominal_wave_peaks

    r = float(radius)
    if not (math.isfinite(r) and r > 0):
        raise ValueError(f'circle radius must be positive and finite, got {radius!r}')
    if n is not None and n > 1:
        min_spacing = pcfg.planning_clearance_m + MIN_SPACING_ABOVE_CLEARANCE_M
        chord = 2.0 * r * math.sin(math.pi / n)
        if chord < min_spacing:
            need = min_circle_radius(n, min_spacing)
            raise ValueError(
                f'circle radius {r:.3f} m too small for N={n}: neighbour chord {chord:.3f} m < '
                f'{min_spacing:.3f} m (need >= {need:.3f} m)'
            )
    margin = pcfg.boundary_margin + pcfg.slot_margin_m
    arena_box_xy = (pcfg.x_min + margin, pcfg.x_max - margin, pcfg.y_min + margin, pcfg.y_max - margin)
    arena_max_r = _circle_fit_bounds(pcfg, arena_box_xy)
    if r > arena_max_r:
        raise ValueError(
            f'circle radius {r:.3f} m leaves the arena (max {arena_max_r:.3f} m with {margin:.2f} m margin)'
        )
    cam_bounds = camera_wave_bounds_xy if camera_wave_bounds_xy is not None else pcfg.camera_wave_bounds_xy
    if cam_bounds is not None:
        inter_box = (
            max(arena_box_xy[0], cam_bounds[0]), min(arena_box_xy[1], cam_bounds[1]),
            max(arena_box_xy[2], cam_bounds[2]), min(arena_box_xy[3], cam_bounds[3]),
        )
        geo_max_r = _circle_fit_bounds(pcfg, inter_box)
        if r > geo_max_r:
            z_top = pcfg.hover_z + pcfg.wave_amplitude
            raise ValueError(
                f'circle radius {r:.3f} m leaves the simulation camera view at wave top z={z_top:.2f} m '
                f'(max {geo_max_r:.3f} m)'
            )
    v, a = nominal_wave_peaks(pcfg, 'circle', r)
    if v > pcfg.velocity_max + 1e-9 or a > pcfg.accel_max + 1e-9:
        kin_max_r = _kinematic_max_circle_radius(pcfg, max(r, 5.0))
        raise ValueError(
            f'circle radius {r:.3f} m exceeds speed/accel limits with rotation T={pcfg.rotation_period_s:g} s '
            f'and wave A={pcfg.wave_amplitude:g} m: peak {v:.3f} m/s (limit {pcfg.velocity_max:g}), '
            f'{a:.3f} m/s^2 (limit {pcfg.accel_max:g}); max {kin_max_r:.3f} m'
        )
    return {'radius_m': r, 'peak_speed_mps': v, 'peak_accel_mps2': a}


def check_mission(pcfg, tasks, p: dict | None = None, n: int | None = None,
                  camera_wave_bounds_xy: tuple[float, float, float, float] | None = None) -> list[str]:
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
    if 'circle' in tasks:
        if pcfg.circle_radius_m is not None:
            check_circle_radius(pcfg, n, pcfg.circle_radius_m, camera_wave_bounds_xy)
        elif n is not None:
            from swarm_v4.planner.geometry import AUTO_RADIUS_PAD_M, min_circle_radius

            auto_r = max(float(min_circle_radius(n, pcfg.nominal_spacing)) + AUTO_RADIUS_PAD_M,
                         float(pcfg.min_circle_radius_m))
            check_circle_radius(pcfg, n, auto_r, camera_wave_bounds_xy)
    pcfg.check()
    return notes


def summary(p: dict) -> str:
    """One-line description for logs."""
    return f"params file: {p.get('_path', '(none, built-in defaults)')}"
