"""Source-level and executable pipeline smoke checks, not physical flight certification."""

import numpy as np
from swarm_v4.simulation.rigid_body import RigidBodyQuad, QuadParameters
from swarm_v4.simulation.image_pipeline import PhysicalMarkerCamera
from swarm_v4.simulation.marker_vision import CameraConfig
from swarm_v4.simulation.integrated_flight import run


def test_marker_pixels_produce_map_measurement():
    cam = PhysicalMarkerCamera(CameraConfig(width=960, height=720, horizontal_fov_deg=80))
    pos = [1.2, -0.8, 0.65]
    body = RigidBodyQuad(pos, angles=np.array([0.09, -0.06, 0.1]))
    image, projected = cam.render_bodies({'D1': body}, {'D1': 12})
    # Deliberately discard projected/pose result. Detector only receives image
    # plus independently supplied sensor altitude and marker-to-radio mapping.
    detected, unknown = cam.detect(image, {12: pos[2] + 0.015}, {12: 'D1'})
    assert not unknown
    assert 'D1' in detected
    assert np.linalg.norm(detected['D1']['xy_m'] - pos[:2]) < 0.04
    assert detected['D1']['corners_px'].shape == (4, 2)


def test_unseen_marker_is_not_hallucinated():
    cam = PhysicalMarkerCamera(CameraConfig(width=960, height=720))
    image = np.full((720, 960), 230, dtype=np.uint8)
    detected, unknown = cam.detect(image, {0: 0.0}, {0: 'D1'})
    assert not detected and not unknown


def test_rigid_body_responds_via_tilt_and_motors():
    body = RigidBodyQuad(np.array([0.0, 0.0, 0.0]))
    body.armed = True
    body.set_rc((1515, 1500, 1500, 1530))
    for _ in range(150):
        body.step(0.01)
    assert body.motors.min() > 0
    assert abs(body.angles[0]) > 0.001
    assert body.p[2] > 0.05


def test_ground_start_drives_real_image_pipeline():
    result = run(n=4, seconds=7.0, seed=22, output_dir=None)
    assert result['preflight_s'] is not None
    assert result['takeoff_start_s'] is not None
    assert result['phase'] in ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE')
    assert result['frames_rendered'] > 20
    assert result['marker_detections'] > 80
    assert result['position_truth_forwarded_to_estimator'] is False
    assert result['min_true_center_separation_m'] > 0.36


def test_fov_must_block_preflight_not_launch_blind():
    result = run(n=7, seconds=4.0, camera_hfov=30, seed=22, output_dir=None)
    assert result['phase'] == 'ABORT'
    assert result['preflight_s'] is None
    assert result['abort_reason'] == 'PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_3S'


def test_camera_dropout_aborts_after_ground_start():
    result = run(n=4, seconds=3.0, camera_drop_after=1.2, seed=22, output_dir=None)
    assert result['phase'] == 'ABORT'
    assert 'MARKER_LOST' in result['abort_reason']
