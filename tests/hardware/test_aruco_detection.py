"""ArUco detection / pose ported from the D455f tracker (hardware/aruco_detection.py) as used by MonoMarkerPerception."""
import copy
import json
import math

import cv2
import numpy as np
import pytest

from swarm_v4.hardware import aruco_detection as AD
from swarm_v4.hardware import camera_model as CM
from swarm_v4.hardware.config import build_config, marker_table
from swarm_v4.hardware.mono_perception import MonoMarkerPerception, render_scene
from swarm_v4.simulation.rgbd_camera import Intrinsics


def make_cfg(**camera):
    data = {'drones': {f'D{k + 1}': {'ip': f'10.0.0.{k + 1}'} for k in range(4)}, 'camera': camera}
    return copy.deepcopy(build_config(data))


def make(cfg, intr=None, **kw):
    intr = intr or CM.nominal_intrinsics(1920, 1080, cfg['camera']['nominal_hfov_deg'])
    cam = CM.build_camera(cfg, intr)
    return cam, MonoMarkerPerception(cam, marker_table(cfg), cfg, {}, **kw)


def ang(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def test_marker_centre_is_the_diagonal_intersection():
    quad = np.array([[0.0, 0.0], [10.0, 0.0], [12.0, 8.0], [-1.0, 10.0]])
    c = np.array(AD.marker_center(quad))

    def cross(a, b):
        return a[0] * b[1] - a[1] * b[0]
    d1, d2 = quad[2] - quad[0], quad[3] - quad[1]
    assert abs(cross(d1, c - quad[0])) < 1e-9 and abs(cross(d2, c - quad[1])) < 1e-9
    assert np.allclose(AD.marker_center(np.zeros((4, 2))), [0.0, 0.0])        # degenerate: no exception


def test_fronto_parallel_marker_below_the_camera_uses_the_iterative_fallback():
    cfg = make_cfg()
    cam, perc = make(cfg)
    (_, c4), = perc.detect(render_scene(cam, cfg, {0: (0.0, 0.0, 0.0, 0.2)}))
    ippe = AD.square_pose(AD.pose_pixels(c4, perc.K, perc.D), perc.side, perc.K, np.zeros(5), 0.0)
    assert ippe == []                                       # IPPE alone degenerates here
    poses = AD.square_pose(AD.pose_pixels(c4, perc.K, perc.D), perc.side, perc.K, np.zeros(5), perc.max_reproj,
                           relative_error=.02)
    assert poses and abs(poses[0].translation[2] - (cam.C[2] - 0.02)) < 0.1


def test_every_accepted_branch_faces_the_camera_and_is_in_front():
    cfg = make_cfg()
    cam, perc = make(cfg)
    (_, c4), = perc.detect(render_scene(cam, cfg, {0: (0.7, -0.4, 0.5, 1.0)}, floor_tags=False))
    for pose in AD.square_pose(AD.pose_pixels(c4, perc.K, perc.D), perc.side, perc.K, np.zeros(5), 3.0):
        assert pose.translation[2] > 0 and float(pose.rotation[:, 2] @ pose.translation) < 0
        assert pose.error <= 3.0


def test_tracked_sequence_matches_full_frame_detection():
    cfg = make_cfg()
    cam, perc = make(cfg)
    _, full = make(cfg)
    start = {0: (-0.9, -0.6, 0.0, 0.3), 1: (0.8, 0.5, 0.4, -2.0), 2: (0.2, -0.3, 0.9, 1.6), 3: (-0.4, 0.4, 1.3, 3.0)}
    for k in range(12):                                    # crops on most frames, full frame every 5th
        t = k / 30.0
        scene = {i: (x + 0.3 * t, y - 0.2 * t, z, yaw + t) for i, (x, y, z, yaw) in start.items()}
        img = render_scene(cam, cfg, scene, floor_tags=False)
        tracked = {m.marker_id: m for m in perc.process(img, t, t)}
        reference = {i: c for i, c in full.detect(img)}
        assert sorted(tracked) == [0, 1, 2, 3]
        for i, m in tracked.items():
            assert np.abs(m.corners_px - reference[i]).max() < 0.75
            assert np.allclose(m.position[:2], scene[i][:2], atol=0.04)
            assert m.yaw is not None and ang(m.yaw, scene[i][3]) < math.radians(6)


def test_low_contrast_marker_is_recovered_with_contrast_enhancement():
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (0.5, 0.2, 0.9, 0.4)}, floor_tags=False)
    faint = cv2.GaussianBlur(img.astype(np.float32) * 0.04 + 150, (0, 0), 1.4).astype(np.uint8)   # ~10 grey levels
    assert AD.detect_markers(faint, perc.detector) == []
    meas = perc.process(faint, 0.0, 0.0)
    assert [m.marker_id for m in meas] == [0] and np.allclose(meas[0].position[:2], [0.5, 0.2], atol=0.05)
    assert abs(meas[0].position[2] - 0.9) < 0.15


def test_lens_corrected_recovery_returns_native_corners():
    cfg = make_cfg()
    intr = Intrinsics(1920, 1080, 1400.0, 1398.0, 955.0, 545.0, (0.08, -0.15, 0.001, -0.002, 0.05))
    cam, perc = make(cfg, intr)
    rect = perc.rectification
    pts = np.random.default_rng(0).uniform([0, 0], [1920, 1080], (50, 2))
    back = cv2.undistortPoints(rect.native(pts).reshape(-1, 1, 2), intr.K, intr.D, P=intr.K).reshape(-1, 2)
    assert np.abs(back - pts).max() < 1e-3
    img = render_scene(cam, cfg, {0: (-1.1, -0.85, 0.0, 0.4), 1: (1.2, 0.8, 0.3, -1.0)}, floor_tags=False)
    plain = {d['id']: d['corners'] for d in AD.detect_markers(img, perc.detector)}
    recovered = AD.recover_markers(img, perc.detector, perc.contrast, rect, {0, 1})
    assert sorted(d['id'] for d in recovered) == [0, 1]
    for d in recovered:
        assert np.abs(d['corners'] - plain[d['id']]).max() < 1.0
    meas = perc.process(img, 0.0, 0.0)
    for m in meas:
        assert np.allclose(m.position[:2], {0: (-1.1, -0.85), 1: (1.2, 0.8)}[m.marker_id], atol=0.03)


def test_unresolved_branches_withhold_yaw_but_keep_position(monkeypatch):
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (0.4, 0.3, 0.6, 0.5)}, floor_tags=False)
    (_, c4), = perc.detect(img)
    _, options = perc._candidates(c4)
    base = options[0]
    # a second branch with the same centre but a very different yaw, equally good and equally level
    flipped = AD.Pose(base.rotation @ np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]),
                      base.translation + 0.002, base.error)
    monkeypatch.setattr(perc, '_candidates', lambda c: ([base, flipped], [base, flipped]))
    m = perc._measure(0, c4, 1.0, 1.0)
    assert m.pose_quality == 'ambiguous' and m.yaw is None and m.yaw_sigma is None
    d = m.as_detection()
    assert d['yaw'] is None and d['pose_quality'] == 'ambiguous'
    json.dumps(d)
    # the same pair with centres 5 cm apart: the position is ambiguous too, so nothing is published
    far = AD.Pose(flipped.rotation, base.translation + 0.05, base.error)
    monkeypatch.setattr(perc, '_candidates', lambda c: ([base, far], [base, far]))
    assert perc._measure(0, c4, 1.0, 1.0) is None and perc.stats.rejected['ambiguous_pose'] == 1


def test_continuity_resolves_a_branch_tie_from_the_last_attitude(monkeypatch):
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (0.4, 0.3, 0.6, 0.5)}, floor_tags=False)
    (_, c4), = perc.detect(img)
    _, options = perc._candidates(c4)
    base = options[0]
    other = AD.Pose(base.rotation @ np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]),
                    base.translation, base.error)
    perc.attitudes[0] = (0.95, cam.R_cw.T @ base.rotation)
    monkeypatch.setattr(perc, '_candidates', lambda c: ([other, base], [other, base]))
    m = perc._measure(0, c4, 1.0, 1.0)
    assert m.pose_quality == 'continuity-resolved' and ang(m.yaw, 0.5) < math.radians(6)
    perc.attitudes[0] = (0.5, cam.R_cw.T @ base.rotation)                 # prior too old (> 0.2 s)
    assert perc._measure(0, c4, 1.0, 1.0).pose_quality == 'ambiguous'


def test_recovery_backs_off_while_an_expected_marker_is_out_of_view(monkeypatch):
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (0.0, 0.3, 0.0, 0.0)}, floor_tags=False)      # 1, 2, 3 are missing
    calls = []
    real = AD.recover_markers
    monkeypatch.setattr(AD, 'recover_markers', lambda *a, **k: calls.append(1) or real(*a, **k))
    for k in range(60):                                                       # 2 s at 30 fps
        perc.process(img, k / 30.0, k / 30.0)
    assert 2 <= len(calls) <= 3                                               # ~once per second, not every 5th frame


def test_capture_clock_going_backwards_resets_tracking():
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (0.2, 0.1, 0.0, 0.0)}, floor_tags=False)
    perc.process(img, 5.0, 5.0)
    assert 0 in perc.history and 0 in perc.attitudes
    other = render_scene(cam, cfg, {0: (-0.8, -0.5, 0.0, 1.0)}, floor_tags=False)
    meas = perc.process(other, 1.0, 1.0)
    assert len(meas) == 1 and np.allclose(meas[0].position[:2], [-0.8, -0.5], atol=0.03)
    assert perc.history[0][0] == 1.0


@pytest.mark.parametrize('reread_first', [True, False])
def test_search_orders_find_the_same_marker(reread_first):
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (0.5, 0.2, 0.3, 0.4)}, floor_tags=False)
    (d,) = AD.detect_markers(img, perc.detector)
    history = {0: (0.0, d['corners'], np.zeros(2))}
    found = AD.search(img, perc.detector, perc.dictionary, [0], history, 0.03, False, contrast=perc.contrast,
                      reread_first=reread_first)
    assert [x['id'] for x in found] == [0] and np.abs(found[0]['corners'] - d['corners']).max() < 1.0


def test_a_failing_tracking_path_falls_back_to_plain_detection(monkeypatch):
    cfg = make_cfg()
    cam, perc = make(cfg)
    img = render_scene(cam, cfg, {0: (0.3, -0.2, 0.0, 0.0)}, floor_tags=False)

    def broken(*a, **k):
        raise cv2.error('simulated binding failure')
    monkeypatch.setattr(AD, 'search', broken)
    meas = perc.process(img, 0.0, 0.0)
    assert [m.marker_id for m in meas] == [0] and perc.stats.rejected['detector_error'] == 1
