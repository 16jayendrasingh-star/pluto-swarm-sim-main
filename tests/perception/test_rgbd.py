"""RGB-D renderer, calibration and depth-based reconstruction (standalone, no ROS)."""
import inspect
import cv2
import numpy as np
import pytest
from swarm_v4.simulation.rgbd_camera import (Intrinsics, CameraPose, RGBDCameraSim, Scene, Quad, Disc, DepthNoiseModel,
                                          SensorTiming, RGBDSensor, marker_plate_texture)
from swarm_v4.state_layer import rgbd_perception as P

DIC = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
HALF = P.MARKER_PLATE_HALF


@pytest.fixture(scope='module')
def sim():
    intr = Intrinsics.from_hfov(dist=(-0.12, 0.05, 0.001, -0.001, 0.0))
    return RGBDCameraSim(intr, CameraPose(np.array([0.02, -0.03, 5.01]), np.array([0.004, -0.003, 0.0])))


def _quad(i, x, y, z):
    return Quad(np.array([x, y, z]), np.eye(3), HALF, HALF, marker_plate_texture(DIC, i), name=f'm{i}')


def test_rendered_depth_is_geometric_z_depth(sim):
    sc = Scene(); sc.quads.append(_quad(0, 0.5, 0.3, 1.0))
    bgr, d = sim.render(sc)
    uv = sim.project(np.array([[0.5, 0.3, 1.0]]))[0]
    assert abs(d[int(round(uv[1])), int(round(uv[0]))] - (5.01 - 1.0)) < 0.01
    assert bgr.shape[:2] == d.shape and d.dtype == np.float32


def test_occlusion_nearer_surface_wins(sim):
    sc = Scene(); sc.quads.append(_quad(0, 0.5, 0.3, 1.0)); sc.quads.append(_quad(1, 0.5, 0.3, 1.4))
    _, d = sim.render(sc)
    uv = sim.project(np.array([[0.5, 0.3, 1.0]]))[0]
    assert abs(d[int(round(uv[1])), int(round(uv[0]))] - (5.01 - 1.4)) < 0.01      # the upper plate hides the lower one


def test_markers_detected_from_pixels_and_fov_limits(sim):
    sc = Scene()
    for i, (x, y, z) in enumerate([(0.5, 0.3, 1.0), (-1.5, 1.0, 0.9), (1.2, -1.1, 0.3)]):
        sc.quads.append(_quad(i, x, y, z))
    sc.quads.append(_quad(3, 9.0, 0.0, 0.5))                                      # far outside the field of view
    bgr, _ = sim.render(sc)
    det = cv2.aruco.ArucoDetector(DIC, cv2.aruco.DetectorParameters())
    _, ids, _ = det.detectMarkers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
    assert sorted(ids.ravel().tolist()) == [0, 1, 2]


def test_perception_takes_only_frames_no_truth_channel():
    params = list(inspect.signature(P.RGBDMarkerPerception.process).parameters)
    assert params == ['self', 'fr']
    assert not hasattr(P.RGBDMarkerPerception, 'truth')


def test_calibration_then_reconstruction_without_truth(sim):
    true_pose = sim.pose
    ie, d = P.calibrate_intrinsics(sim, n_views=14, seed=1)
    assert abs(ie.fx / sim.intr.fx - 1) < 0.01 and abs(ie.cx - sim.intr.cx) < 4
    tags = [(-2.6, -2.2), (2.6, -2.2), (-2.6, 2.2), (2.6, 2.2), (0.0, -2.7), (0.0, 2.7), (-2.7, 0.0), (2.7, 0.0)]
    est = P.calibrate_extrinsics(sim, ie, tags)
    assert np.linalg.norm(est.C - true_pose.C) < 0.03
    rot = np.degrees(np.linalg.norm(cv2.Rodrigues(est.R_cw @ true_pose.R_cw.T)[0]))
    assert rot < 0.5
    sensor = RGBDSensor(sim, DepthNoiseModel(), SensorTiming(), seed=3)
    truth = {0: (0.5, 0.3, 1.2), 1: (-1.5, 1.0, 0.9), 2: (1.2, -1.1, 0.2)}

    def prov(t):
        sc = Scene()
        for i, (x, y, z) in truth.items():
            sc.quads.append(_quad(i, x, y, z + 0.015))
        return sc
    sensor.next_t = 1.0
    fr = sensor.capture(prov, 1.0)
    per = P.RGBDMarkerPerception(est, {i: f'D{i+1}' for i in truth})
    meas = {m.drone_id: m for m in per.process(fr)}
    assert set(meas) == {'D1', 'D2', 'D3'}
    for i, (x, y, z) in truth.items():
        err = np.linalg.norm(meas[f'D{i+1}'].position - np.array([x, y, z]))
        assert err < 0.05, (i, err)
        assert np.all(meas[f'D{i+1}'].sigma > 0)
        assert meas[f'D{i+1}'].t_arrival > meas[f'D{i+1}'].t_capture        # latency is carried, not hidden


def test_depth_noise_is_applied_and_provisional():
    from swarm_v4.simulation.rgbd_camera import PROVISIONAL_NOTE
    assert 'PROVISIONAL' in PROVISIONAL_NOTE
    n = DepthNoiseModel(frame_bias_sd_m=0.0, random_dropout=0.0)
    rng = np.random.default_rng(0)
    near = n.apply(np.full((60, 60), 1.0, np.float32), rng)
    far = n.apply(np.full((60, 60), 4.0, np.float32), rng)
    assert np.nanstd(far) > 2.0 * np.nanstd(near) > 0          # sd grows with range (a + b z^2)
