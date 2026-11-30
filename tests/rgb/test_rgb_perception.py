"""RGB-only perception on rendered images: pixel ray + marker-size range, no depth."""
import math

import numpy as np
import pytest

from swarm_v4.hardware.mono_perception import render_scene
from swarm_v4.rgb.perception import RgbMarkerPerception, make_cfg
from swarm_v4.simulation.rgbd_camera import Intrinsics, NADIR
from swarm_v4.state_layer.rgbd_perception import EstimatedCamera


def make_scene(hfov=70.4, w=1920, h=1080, height=2.7432, side=0.06):
    intr = Intrinsics.from_hfov(w, h, hfov)
    cam = EstimatedCamera(intr, np.array([0.0, 0.0, height]), NADIR.copy(), 0.0, 0.005, 0.005, {})
    cfg = make_cfg(side, 0.015, 3.0, 2.4, min_side_px=8.0, max_reproj_px=3.0, xy_margin_m=1.0, z_margin_m=1.0)
    cfg['camera']['floor_tag_size_m'] = 0.15
    cfg['camera']['floor_tags'] = []
    return cam, cfg


def test_ray_and_range_match_the_scene_geometry():
    cam, cfg = make_scene()
    perc = RgbMarkerPerception(cam, {0: 'D1', 1: 'D2'}, cfg)
    drones = {0: (0.8, -0.4, 0.65, 0.0), 1: (-0.9, 0.5, 0.40, 0.3)}
    img = render_scene(cam, cfg, drones, floor_tags=False)
    meas = {m.drone_id: m for m in perc.process(img, 1.0, 1.05)}
    assert set(meas) == {'D1', 'D2'}
    for ident, (x, y, z, _) in drones.items():
        m = meas[f'D{ident + 1}']
        marker = np.array([x, y, z + 0.015])
        rel = marker - cam.C
        rho = np.linalg.norm(rel)
        assert abs(m.range_m - rho) < 0.04
        assert np.linalg.norm(np.cross(rel / rho, m.direction)) * rho < 0.01          # lateral error < 1 cm
        assert m.sigma_range_m > 0 and m.sigma_ang > 0
        assert np.allclose(m.origin, cam.C)


def test_detection_message_is_a_superset_of_the_rgbd_contract():
    cam, cfg = make_scene()
    perc = RgbMarkerPerception(cam, {0: 'D1'}, cfg)
    img = render_scene(cam, cfg, {0: (0.0, 0.0, 0.6, 0.0)}, floor_tags=False)
    (m,) = perc.process(img, 2.0, 2.1)
    det = m.as_detection()
    for key in ('drone_id', 'marker_id', 'position', 'sigma', 'quality', 'n_depth_px', 'yaw'):
        assert key in det                                   # everything the RGB-D estimator / supervisor reads
    assert set(det['ray']) >= {'o', 'd', 'sigma_ang', 'range_m', 'sigma_range_m', 'lift_m'}
    assert abs(np.linalg.norm(det['ray']['d']) - 1.0) < 1e-9


def test_level_constrained_range_has_no_noise_induced_bias():
    """IPPE's free-tilt pose is biased short for a ~20 px marker with noisy corners; the level fit must not be."""
    cam, cfg = make_scene(hfov=100.0, w=1280, h=960, height=5.01, side=0.16)
    perc = RgbMarkerPerception(cam, {0: 'D1'}, cfg)
    p = np.array([0.6, -0.4, 0.9])
    from swarm_v4.hardware.mono_perception import render_scene as rs
    import cv2
    rvec, _ = cv2.Rodrigues(cam.R_cw)
    tvec = (-cam.R_cw @ cam.C).reshape(3, 1)
    h = 0.08
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]]) + p + [0, 0, 0.015]
    uv, _ = cv2.projectPoints(obj, rvec, tvec, cam.intr.K, cam.intr.D)
    rng = np.random.default_rng(0)
    truth = np.linalg.norm(p + [0, 0, 0.015] - cam.C)
    errs = []
    for _ in range(300):
        m = perc.measure_corners(0, uv.reshape(4, 2) + rng.normal(0, 0.3, (4, 2)), 0.0, 0.0)
        errs.append(m.range_m - truth)
    assert abs(np.mean(errs)) < 0.012, np.mean(errs)           # free IPPE gives about -3.6 cm here
    assert np.std(errs) < 0.08


def test_unknown_marker_ids_are_ignored_and_counted():
    cam, cfg = make_scene()
    perc = RgbMarkerPerception(cam, {0: 'D1'}, cfg)
    img = render_scene(cam, cfg, {0: (0.0, 0.0, 0.6, 0.0), 7: (1.0, 0.5, 0.6, 0.0)}, floor_tags=False)
    meas = perc.process(img, 0.0, 0.0)
    assert [m.drone_id for m in meas] == ['D1']
    assert perc.stats.unknown_ids.get(7, 0) == 1
