"""The hardware mission parameters must describe a mission the planner can actually fly in the small arena."""
import os

import numpy as np
import pytest

from swarm_v4 import params as PR
from swarm_v4.controller.core import Config
from swarm_v4.controller.supervisor import SupervisorConfig
from swarm_v4.planner.geometry import choose_formation
from swarm_v4.planner.models import PlannerConfig
from swarm_v4.simulation.marker_vision import CameraConfig

HERE = os.path.dirname(os.path.abspath(__file__))
HW_PARAMS = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config', 'drone_params_hardware.yaml'))

CAMERA = dict(camera_z_m=2.7432, horizontal_fov_deg=70.4, marker_side_m=0.06, width=1920, height=1080)
STARTS = {
    'corners': [(-0.9, -0.6), (0.9, -0.6), (-0.9, 0.6), (0.9, 0.6)],
    'cluster': [(-0.4, -0.3), (0.3, -0.35), (-0.35, 0.3), (0.4, 0.25)],
    'row': [(-0.9, 0.0), (-0.3, 0.1), (0.3, -0.1), (0.9, 0.0)],
}


def planner_config(tasks):
    p = PR.load_params(HW_PARAMS)
    pc = PlannerConfig(**PR.mission_planner_kwargs(p, control_lead_s=0.06))
    PR.check_mission(pc, tasks, p)
    cam = CameraConfig(**CAMERA)
    pc.camera_wave_bounds_xy = cam.visible_bounds(pc.hover_z + pc.wave_amplitude, buffer_m=0.06 * 0.7)
    return p, pc


def test_arena_section_reaches_planner_controller_and_supervisor():
    p = PR.load_params(HW_PARAMS)
    pc = PlannerConfig(**PR.mission_planner_kwargs(p))
    assert (pc.x_min, pc.x_max) == pytest.approx((-1.3716, 1.3716))
    assert (pc.y_min, pc.y_max) == pytest.approx((-1.0668, 1.0668)) and pc.z_max == pytest.approx(1.6)
    c = Config(**PR.controller_overrides(p))
    # 2026-12-01: x/y fence = the arena edge (was inset 0.22 m); z unchanged
    assert c.max_xyz == pytest.approx((1.3716, 1.0668, 1.38)) and c.min_xyz == pytest.approx((-1.3716, -1.0668, 0.42))
    s = SupervisorConfig(**PR.supervisor_overrides(p))
    assert s.area == pytest.approx((-1.3716, 1.3716, -1.0668, 1.0668)) and s.z_range == pytest.approx((-0.10, 1.40))


def test_default_params_keep_the_builtin_arena():
    p = PR.load_params('')                      # config/drone_params.yaml has no arena section
    assert 'x_min' not in PR.planner_overrides(p)
    assert 'min_xyz' not in PR.controller_overrides(p) and 'area' not in PR.supervisor_overrides(p)
    assert PlannerConfig(**PR.mission_planner_kwargs(p)).x_max == 3.0


@pytest.mark.parametrize('bad', [{'size_x_m': 2.0}, {'size_x_m': 0.5, 'size_y_m': 2.0, 'max_height_m': 1.5},
                                 {'size_x_m': 2.0, 'size_y_m': 2.0, 'max_height_m': 0.3}])
def test_incomplete_or_impossible_arena_is_rejected(bad):
    with pytest.raises(ValueError):
        PR.planner_overrides({'arena': bad})


@pytest.mark.parametrize('task', ['circle', 'line'])
@pytest.mark.parametrize('layout', sorted(STARTS))
def test_formation_fits_arena_camera_view_and_geofence(task, layout):
    p, pc = planner_config([task])
    starts = np.array([[x, y, pc.hover_z] for x, y in STARTS[layout]])
    formation, assignment = choose_formation(starts, task, pc)
    slots = np.asarray(formation.slots if hasattr(formation, 'slots') else formation.slot_positions(0.0))[:, :2]
    c = Config(**PR.controller_overrides(p))
    x0, x1, y0, y1 = pc.camera_wave_bounds_xy
    for sx, sy in slots:
        assert c.min_xyz[0] < sx < c.max_xyz[0] and c.min_xyz[1] < sy < c.max_xyz[1]      # inside the geofence
        assert x0 <= sx <= x1 and y0 <= sy <= y1                                           # visible at wave crest
    d = [np.linalg.norm(slots[i] - slots[j]) for i in range(4) for j in range(i)]
    assert min(d) >= pc.physical_sep_m + 0.1
    assert sorted(assignment.tolist()) == [0, 1, 2, 3]


def test_wave_height_stays_inside_geofence_and_camera_view():
    p, pc = planner_config(['circle'])
    c = Config(**PR.controller_overrides(p))
    assert c.min_xyz[2] < pc.hover_z - pc.wave_amplitude and pc.hover_z + pc.wave_amplitude < c.max_xyz[2]
    assert pc.hover_z + pc.wave_amplitude < CAMERA['camera_z_m'] - 1.0
