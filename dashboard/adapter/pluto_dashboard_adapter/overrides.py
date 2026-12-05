"""Mission Setup parameter overrides (2026-12-05, tag dashparams, on request).

The dashboard never edits mission.yaml or hardware.yaml. Edited values go into ONE file,
`src/swarm_v4/config/dashboard_overrides.yaml` (`base: mission.yaml` + only the changed keys; git-ignored):
  * simulation runs started from the dashboard use it automatically (a per-run file layered on the sim params file);
  * a real flight uses it only when launched with `params_file:=<that file>` (Mission Setup shows the command).
"Default" deletes the file: everything is back to mission.yaml.

Only the mission values in FIELDS can be edited. Each value is range-checked here, then the merged file is checked with
the repo's own loaders (params.load_params, PlannerConfig.check, params.check_mission for line and circle), the same
checks a launch runs, before anything is written.
"""
from __future__ import annotations

import math
import os
import tempfile

import yaml

from . import repo  # noqa: F401  (sets sys.path)
from swarm_v4 import params as P

CONFIG_DIR = os.path.join(repo.PKG_SRC, 'config')
MISSION_FILE = os.path.join(CONFIG_DIR, 'mission.yaml')
OVERRIDE_FILE = os.environ.get('DASHBOARD_OVERRIDES_FILE') or os.path.join(CONFIG_DIR, 'dashboard_overrides.yaml')

# key (dotted path in the params file), label, unit, min, max, step, group, note
FIELDS = [
    ('flight.hover_height_m', 'Hover height', 'm', 0.50, 1.50, 0.05, 'Flight', 'centre of the wave'),
    ('flight.max_speed_mps', 'Max speed', 'm/s', 0.20, 0.60, 0.01, 'Flight', 'planner + controller limit'),
    ('takeoff.stagger_s', 'Take-off stagger', 's', 0.0, 4.0, 0.25, 'Flight', 'delay between two drones'),
    ('wave.amplitude_m', 'Wave amplitude', 'm', 0.05, 0.40, 0.01, 'Wave', 'crest height above hover'),
    ('wave.period_s', 'Wave period', 's', 3.0, 20.0, 0.5, 'Wave', 'one up-down cycle'),
    ('wave.wavelengths_across_formation', 'Wavelengths across formation', '', 1, 3, 1, 'Wave',
     'whole number (the circle closes on itself)'),
    ('formation.spacing_m', 'Line spacing', 'm', 0.55, 1.20, 0.05, 'Line', 'distance between neighbours'),
    ('formation.line.start_gate.tol_m', 'Line start gate: distance', 'm', 0.05, 0.30, 0.01, 'Line',
     'all drones this close to their slot to start the wave'),
    ('formation.line.start_gate.speed_m_s', 'Line start gate: speed', 'm/s', 0.05, 0.40, 0.01, 'Line',
     'and slower than this'),
    ('formation.circle.radius_m', 'Circle radius', 'm', 0.50, 1.50, 0.05, 'Circle', 'grows by itself if N drones need room'),
    ('rotation.period_s', 'Circle rotation period', 's', 12.0, 120.0, 1.0, 'Circle', 'one revolution'),
    ('formation.circle.start_gate.tol_m', 'Circle start gate: distance', 'm', 0.05, 0.30, 0.01, 'Circle',
     'all drones this close to their slot to start the wave'),
    ('formation.circle.start_gate.speed_m_s', 'Circle start gate: speed', 'm/s', 0.05, 0.40, 0.01, 'Circle',
     'and slower than this'),
]
KEYS = [f[0] for f in FIELDS]
HEADER = ('# Written by the dashboard (Mission Setup -> Edit parameters). Do not edit by hand: the dashboard rewrites it.\n'
          '# Only the changed mission values; everything else comes from mission.yaml. "Default" deletes this file.\n'
          '# Real flight: ros2 launch swarm_v4 hardware_mission.launch.py ... params_file:=<this file>\n')


class OverrideError(ValueError):
    def __init__(self, errors):
        super().__init__('; '.join(errors))
        self.errors = list(errors)


def _get(d: dict, key: str):
    for part in key.split('.'):
        if not isinstance(d, dict) or part not in d:
            return None
        d = d[part]
    return d


def _set(d: dict, key: str, value):
    parts = key.split('.')
    for part in parts[:-1]:
        d = d.setdefault(part, {})
    d[parts[-1]] = value


def nested(values: dict) -> dict:
    out = {}
    for k in KEYS:
        if values.get(k) is not None:
            _set(out, k, values[k])
    return out


def read_values(path: str | None = None) -> dict:
    """{key: value} of the saved overrides (only the editable keys; missing file = {})."""
    path = path or OVERRIDE_FILE
    if not os.path.isfile(path):
        return {}
    with open(path, encoding='utf-8') as fh:
        data = yaml.safe_load(fh) or {}
    return {k: _get(data, k) for k in KEYS if _get(data, k) is not None}


def check_merged(path: str) -> list:
    """The launch's own checks on a params file; returns notes, raises ValueError."""
    from swarm_v4.planner.models import PlannerConfig
    p = P.load_params(path)
    P.planner_overrides(p)
    P.controller_overrides(p)
    P.supervisor_overrides(p)
    P.takeoff(p)
    notes = []
    fo = p.get('formation') or {}
    for task in ('line', 'circle'):
        kw = {**P.mission_planner_kwargs(p), **P.formation_task_overrides(fo, task)}
        try:
            notes += [f'{task}: {n}' for n in P.check_mission(PlannerConfig(**kw), [task], p)]
        except ValueError as e:
            raise ValueError(f'{task}: {e}') from e
    return notes


def _yaml_text(base: str, values: dict) -> str:
    body = yaml.safe_dump(nested(values), sort_keys=False, default_flow_style=False)
    return f'{HEADER}base: {base}\n{body}'


def validate(values: dict) -> tuple[dict, list]:
    """Range-check and repo-check; returns (clean values, notes). Raises OverrideError with every problem."""
    errors, clean = [], {}
    unknown = sorted(set(values) - set(KEYS))
    if unknown:
        errors.append(f'not editable here: {", ".join(unknown)}')
    for key, label, unit, lo, hi, step, _g, _n in FIELDS:
        v = values.get(key)
        if v is None or v == '':
            continue
        try:
            x = float(v)
        except (TypeError, ValueError):
            errors.append(f'{label}: {v!r} is not a number')
            continue
        if not math.isfinite(x) or not lo <= x <= hi:
            errors.append(f'{label}: must be within {lo:g}..{hi:g} {unit}'.rstrip() + f' (got {x:g})')
            continue
        if step == 1 and x != int(x):
            errors.append(f'{label}: must be a whole number (got {x:g})')
            continue
        clean[key] = int(x) if step == 1 else round(x, 4)
    if errors:
        raise OverrideError(errors)
    notes = []
    if clean:
        with tempfile.TemporaryDirectory() as tmp:
            f = os.path.join(tmp, 'check.yaml')
            with open(f, 'w', encoding='utf-8') as fh:
                fh.write(_yaml_text(MISSION_FILE, clean))
            try:
                notes = check_merged(f)
            except (ValueError, FileNotFoundError) as e:
                raise OverrideError([str(e).replace(f, 'overrides')]) from e
    return clean, notes


def save(values: dict, path: str | None = None) -> dict:
    """Validate and write (or delete, when nothing differs from mission.yaml). Atomic replace."""
    path = path or OVERRIDE_FILE
    clean, notes = validate(values)
    defaults = default_values()
    clean = {k: v for k, v in clean.items() if defaults.get(k) is None or abs(float(v) - float(defaults[k])) > 1e-9}
    if not clean:
        reset(path)
        return state(notes=notes)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as fh:
        fh.write(_yaml_text('mission.yaml' if os.path.dirname(os.path.abspath(path)) == CONFIG_DIR else MISSION_FILE,
                            clean))
    os.replace(tmp, path)
    return state(notes=notes)


def reset(path: str | None = None) -> dict:
    path = path or OVERRIDE_FILE
    if os.path.isfile(path):
        os.remove(path)
    return state()


def default_values() -> dict:
    p = P.load_params(MISSION_FILE)
    return {k: _get(p, k) for k in KEYS}


def state(notes: list | None = None) -> dict:
    saved = read_values()
    defaults = default_values()
    return {
        'file': os.path.relpath(OVERRIDE_FILE, repo.REPO_ROOT).replace(os.sep, '/'),
        'fileAbs': os.path.abspath(OVERRIDE_FILE),
        'active': bool(saved),
        'fields': [{'key': k, 'label': label, 'unit': unit, 'min': lo, 'max': hi, 'step': step, 'group': g, 'note': note,
                    'default': defaults.get(k), 'value': saved.get(k)}
                   for k, label, unit, lo, hi, step, g, note in FIELDS],
        'notes': notes or [],
    }


def _merge(base: dict, top: dict) -> dict:
    out = dict(base)
    for k, v in top.items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def sim_params_text(base_path: str, values: dict, extra: dict | None = None) -> str:
    """Per-run simulation params: `base:` the sim file the launch would choose, + `extra` (sections the launch itself
    would have generated), + the saved overrides on top."""
    body = _merge(extra or {}, nested(values))
    head = ('# generated by the dashboard adapter for this run: the simulator params file + Mission Setup overrides\n'
            f'base: {os.path.abspath(base_path)}\n')
    return head + (yaml.safe_dump(body, sort_keys=False, default_flow_style=False) if body else '')
