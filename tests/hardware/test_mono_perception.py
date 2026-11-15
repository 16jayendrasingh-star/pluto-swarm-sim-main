"""Monocular marker perception + camera model on synthetic images (validates geometry and conventions, not a lens)."""
import copy
import json
import math

import numpy as np
import pytest

from swarm_v4.hardware import camera_model as CM
from swarm_v4.hardware.config import build_config, marker_table
from swarm_v4.hardware.mono_perception import MonoMarkerPerception, render_scene


def make_cfg(**camera):
    data = {'drones': {f'D{k + 1}': {'ip': f'10.0.0.{k + 1}'} for k in range(4)}, 'camera': camera}
    return copy.deepcopy(build_config(data))


def make(cfg, width=1920, height=1080, pose=None):
    intr = CM.nominal_intrinsics(width, height, cfg['camera']['nominal_hfov_deg'])
    cam = CM.build_camera(cfg, intr, pose=pose)
    offsets = {d: e['marker_yaw_offset_deg'] for d, e in cfg['drones'].items()}
    return cam, MonoMarkerPerception(cam, marker_table(cfg), cfg, offsets)


def ang(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def test_positions_and_yaw_on_the_floor_and_in_flight():
    cfg = make_cfg()
    cam, perc = make(cfg)
    truth = {0: (-0.9, -0.6, 0.0, 0.3), 1: (0.8, 0.5, 0.0, -2.0), 2: (0.2, -0.3, 0.9, 1.6), 3: (-0.4, 0.4, 1.3, 3.0)}
    meas = perc.process(render_scene(cam, cfg, truth), 10.0, 10.05)
    assert sorted(m.drone_id for m in meas) == ['D1', 'D2', 'D3', 'D4']
    for m in meas:
        x, y, z, yaw = truth[m.marker_id]
        assert abs(m.position[0] - x) < 0.03 and abs(m.position[1] - y) < 0.03
        assert abs(m.position[2] - z) < 0.12, (m.drone_id, m.position[2], z)
        assert ang(m.yaw, yaw) < math.radians(6), (m.drone_id, m.yaw, yaw)
        assert abs(m.position[2] - z) < 4 * m.sigma[2]          # the reported sigma covers the range error
        assert 0 < m.sigma[0] < 0.08 and 0 < m.sigma[2] < 0.15
        d = m.as_detection()
        assert set(d) >= {'drone_id', 'marker_id', 'position', 'sigma', 'quality', 'n_depth_px', 'yaw'}
        json.dumps(d)


def test_world_axes_follow_the_documented_convention():
    # image right = world +x, image down = world -y for mount_yaw 0
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (1.0, 0.0, 0.0, 0.0), 1: (0.0, 0.8, 0.0, 0.0)})
    found = dict(perc.detect(img))
    cx, cy = (cam.intr.width - 1) / 2, (cam.intr.height - 1) / 2
    assert found[0].mean(0)[0] > cx + 100 and abs(found[0].mean(0)[1] - cy) < 15
    assert found[1].mean(0)[1] < cy - 100 and abs(found[1].mean(0)[0] - cx) < 15


@pytest.mark.parametrize('yaw_deg', [90.0, -37.0, 180.0])
def test_rotated_camera_mount_still_gives_world_coordinates(yaw_deg):
    cfg = make_cfg(mount_yaw_deg=yaw_deg, mount_x_m=0.1, mount_y_m=-0.05)
    cam, perc = make(cfg)
    truth = {0: (0.5, -0.3, 0.4, 0.7)}
    meas = perc.process(render_scene(cam, cfg, truth), 0.0, 0.0)
    assert len(meas) == 1
    assert np.allclose(meas[0].position[:2], truth[0][:2], atol=0.03)
    assert ang(meas[0].yaw, 0.7) < math.radians(6)


def test_marker_yaw_offset_is_applied_per_drone():
    cfg = make_cfg()
    cfg['drones']['D1']['marker_yaw_offset_deg'] = 90.0
    cam, perc = make(cfg)
    meas = perc.process(render_scene(cam, cfg, {0: (0.0, 0.0, 0.0, 0.2)}), 0.0, 0.0)
    assert ang(meas[0].yaw, 0.2 + math.pi / 2) < math.radians(6)


def test_unknown_and_duplicate_ids_are_rejected():
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (-0.5, 0.0, 0.0, 0.0), 17: (0.5, 0.0, 0.0, 0.0)})
    meas = perc.process(img, 0.0, 0.0)
    assert [m.drone_id for m in meas] == ['D1'] and perc.stats.unknown_ids == {17: 1}
    a = render_scene(cam, cfg, {1: (-0.5, 0.3, 0.0, 0.0)})
    b = render_scene(cam, cfg, {1: (0.6, -0.3, 0.0, 0.0)})
    both = np.minimum(a, b)                    # the same id twice in one frame: ambiguous, use neither
    assert perc.process(both, 0.0, 0.0) == [] and perc.stats.rejected.get('duplicate_id') == 1


def test_empty_and_noise_frames_give_nothing():
    cfg = make_cfg()
    cam, perc = make(cfg)
    assert perc.process(np.full((1080, 1920), 128, np.uint8), 0.0, 0.0) == []
    rng = np.random.default_rng(0)
    assert perc.process(rng.integers(0, 255, (1080, 1920), np.uint8), 0.0, 0.0) == []
    assert perc.stats.frames == 2 and perc.stats.detections == 0


def test_marker_outside_the_arena_volume_is_rejected():
    cfg = make_cfg()
    cfg['perception']['xy_margin_m'] = 0.0
    cfg['arena']['size_x_m'] = 1.0
    cam, perc = make(cfg)
    assert perc.process(render_scene(cam, cfg, {0: (0.9, 0.0, 0.0, 0.0)}), 0.0, 0.0) == []
    assert perc.stats.rejected.get('outside_arena') == 1


def test_overlay_is_a_resized_bgr_image():
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (0.0, 0.0, 0.5, 0.0)})
    out = perc.overlay(img, perc.process(img, 0.0, 0.0), width=640)
    assert out.shape == (360, 640, 3)


def test_lower_resolution_still_detects_floor_level_markers():
    cfg = make_cfg()
    cam, perc = make(cfg, 1280, 720)
    truth = {0: (-1.0, -0.7, 0.0, 0.0), 1: (1.0, 0.7, 0.0, 1.0)}
    meas = perc.process(render_scene(cam, cfg, truth), 0.0, 0.0)
    assert len(meas) == 2
    for m in meas:
        assert np.allclose(m.position[:2], truth[m.marker_id][:2], atol=0.05)


# ------------------------------------------------------------------------------------------------- camera model
def test_floor_tags_recover_a_shifted_tilted_mount():
    tags = [{'id': 40, 'x': -1.0, 'y': -0.7}, {'id': 41, 'x': 1.0, 'y': -0.7},
            {'id': 42, 'x': -1.0, 'y': 0.7}, {'id': 43, 'x': 1.0, 'y': 0.7}]
    true_cfg = make_cfg(mount_x_m=0.08, mount_y_m=-0.06, mount_yaw_deg=4.0, mount_tilt_deg=[2.0, -1.5],
                        floor_tags_enabled=True, floor_tags=tags)
    true_cam, true_perc = make(true_cfg)
    img = render_scene(true_cam, true_cfg, {})
    true_perc.process(img, 0.0, 0.0)
    observed = true_perc.last_floor_corners
    assert sorted(observed) == [40, 41, 42, 43]
    nominal_cfg = make_cfg(floor_tags_enabled=True, floor_tags=tags)       # what the operator believed
    nominal = CM.mount_pose(nominal_cfg['camera'])
    C, R, info = CM.pose_from_floor_tags(observed, tags, 0.15, true_cam.intr, nominal)
    assert np.allclose(C, true_cam.C, atol=0.02) and np.allclose(R, true_cam.R_cw, atol=0.01)
    assert info['tags_used'] == 4 and info['rms_px'] < 1.0
    # with the recovered pose a drone is located correctly; with the believed pose it is not
    scene = render_scene(true_cam, true_cfg, {0: (0.5, 0.3, 0.0, 0.0)})
    _, good = make(nominal_cfg, pose=(C, R))
    _, naive = make(nominal_cfg)
    assert np.allclose(good.process(scene, 0, 0)[0].position[:2], [0.5, 0.3], atol=0.03)
    assert np.linalg.norm(naive.process(scene, 0, 0)[0].position[:2] - np.array([0.5, 0.3])) > 0.05


def test_floor_tag_pose_far_from_the_configured_mount_is_refused():
    tags = [{'id': 40, 'x': -1.0, 'y': -0.7}, {'id': 41, 'x': 1.0, 'y': 0.7}]
    cfg = make_cfg(floor_tags_enabled=True, floor_tags=tags)
    cam, perc = make(cfg)
    perc.process(render_scene(cam, cfg, {}), 0.0, 0.0)
    wrong = [{'id': 40, 'x': 1.0, 'y': 0.7}, {'id': 41, 'x': -1.0, 'y': -0.7}]      # survey swapped
    with pytest.raises(CM.CalibrationError):
        CM.pose_from_floor_tags(perc.last_floor_corners, wrong, 0.15, cam.intr, CM.mount_pose(cfg['camera']))
    with pytest.raises(CM.CalibrationError):
        CM.pose_from_floor_tags({}, tags, 0.15, cam.intr, CM.mount_pose(cfg['camera']))


K = [[1400.0, 0.0, 955.0], [0.0, 1398.0, 545.0], [0.0, 0.0, 1.0]]
D = [0.05, -0.12, 0.001, -0.002, 0.03]


def _check(intr):
    assert (intr.width, intr.height) == (1920, 1080)
    assert (intr.fx, intr.fy, intr.cx, intr.cy) == (1400.0, 1398.0, 955.0, 545.0)
    assert intr.dist == pytest.approx(tuple(D))


def test_calibration_file_formats(tmp_path):
    ros = tmp_path / 'ros.yaml'
    ros.write_text('image_width: 1920\nimage_height: 1080\ncamera_matrix:\n  rows: 3\n  cols: 3\n  data: '
                   f'{[v for row in K for v in row]}\ndistortion_coefficients:\n  rows: 1\n  cols: 5\n  data: {D}\n')
    _check(CM.load_intrinsics(str(ros)))
    plain = tmp_path / 'plain.json'
    plain.write_text(json.dumps({'width': 1920, 'height': 1080, 'K': K, 'D': D}))
    _check(CM.load_intrinsics(str(plain)))
    flat = tmp_path / 'flat.yaml'
    flat.write_text(f'width: 1920\nheight: 1080\nfx: 1400.0\nfy: 1398.0\ncx: 955.0\ncy: 545.0\ndist: {D}\n')
    _check(CM.load_intrinsics(str(flat)))
    import cv2
    ocv = tmp_path / 'opencv.yaml'
    fs = cv2.FileStorage(str(ocv), cv2.FILE_STORAGE_WRITE)
    fs.write('image_width', 1920)
    fs.write('image_height', 1080)
    fs.write('camera_matrix', np.array(K))
    fs.write('dist_coeffs', np.array([D]))
    fs.release()
    _check(CM.load_intrinsics(str(ocv)))


@pytest.mark.parametrize('text', ['', 'just text', 'width: 1920\nheight: 1080\n', '{"width": 1920, "height": 1080, '
                                  '"K": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "D": [0, 0, 0, 0, 0]}',
                                  'width: 1920\nheight: 1080\nfx: .nan\nfy: 1\ncx: 1\ncy: 1\n', '{broken json'])
def test_bad_calibration_files_raise_one_clear_error(tmp_path, text):
    p = tmp_path / 'bad.yaml'
    p.write_text(text)
    with pytest.raises(CM.CalibrationError):
        CM.load_intrinsics(str(p))
    with pytest.raises(CM.CalibrationError):
        CM.load_intrinsics(str(tmp_path / 'missing.yaml'))


def test_scaling_intrinsics_to_the_delivered_resolution():
    intr = CM.nominal_intrinsics(1920, 1080, 70.4)
    half = CM.scale_intrinsics(intr, 960, 540)
    assert half.fx == pytest.approx(intr.fx / 2) and CM.hfov_deg(half) == pytest.approx(70.4)
    assert CM.scale_intrinsics(intr, 1920, 1080) is intr
    with pytest.raises(CM.CalibrationError):
        CM.scale_intrinsics(intr, 1280, 960)           # 4:3 from a 16:9 calibration: unknown crop
