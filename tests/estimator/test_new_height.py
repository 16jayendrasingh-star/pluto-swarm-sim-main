import math
import numpy as np
import pytest
from swarm_v4.state_layer.filter_core import DroneEstimator, Packet, Config
from swarm_v4.state_layer.marker_height import camera_to_world, camera_point_to_packet, detect_aruco_poses


def packet(ch, t, r, z, seq, quality=1, marker_type=''):
    return Packet(
        ch,
        t,
        r,
        (math.nan, math.nan, z),
        (0.03, 0.03, 0.028 if ch == 'cam1' else 0.09),
        seq=seq,
        quality=quality,
        marker_type=marker_type,
    )


def test_marker_calibrated_optical_depth_not_equal_height():
    # camera optical z points horizontally; optical camera y-down -> map z-up
    T = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 3], [0, 0, 0, 1.0]], dtype=float)
    assert camera_to_world((0, 1, 2), T)[2] == pytest.approx(2.0)
    p = camera_point_to_packet(0.1, 0.108, (0, 1, 2), T, np.diag([0.01, 0.04, 0.09]), marker_type='aruco')
    assert p.xyz[2] == pytest.approx(2.0)
    assert p.sigma_xyz[2] == pytest.approx(0.2)
    with pytest.raises(ValueError):
        camera_point_to_packet(0, 0, (0, 1, 2), T, marker_to_center_body_m=(0, 0, -0.1))


def test_velocity_camera_tracks_and_bias_learning():
    f = DroneEstimator('D1')
    seq = 0
    # constant-velocity climb with 12 cm baro bias and 300ms baro delay
    events = []
    for t in np.arange(0.0, 2.0, 0.03):
        z = 1.0 + 0.2 * float(t)
        events.append((float(t + 0.009), packet('cam1', float(t), float(t + 0.009), z, seq, marker_type='aruco')))
        seq += 1
    for t in np.arange(0.0, 2.0, 0.04):
        z = 1.0 + 0.2 * float(t) + 0.12
        events.append((float(t + 0.30), packet('baro', float(t), float(t + 0.30), z, seq)))
        seq += 1
    events.sort(key=lambda item: item[0])
    for arrival, p in events:
        assert f.add(p, arrival)
        f.estimate(arrival)
    s = f.estimate(2.35)
    assert abs(s.baro_bias_m - 0.12) < 0.055
    assert abs(s.x[2] - (1.0 + 0.2 * 2.35)) < 0.07
    assert abs(s.x[5] - 0.2) < 0.12


def test_marker_quality_rejection_and_outlier_gate():
    f = DroneEstimator('D1')
    assert not f.add(packet('cam1', 1, 1.008, 1.0, 1, quality=0.1), 1.008)
    assert f.rejected['marker_quality'] == 1
    assert f.add(packet('cam1', 1, 1.008, 1.0, 2), 1.008)
    f.estimate(1.008)
    assert f.add(packet('cam1', 1.033, 1.041, 5, 3), 1.041)
    s = f.estimate(1.041)
    assert s.rejected['outlier'] >= 1
    assert s.x[2] < 1.5


def test_camera_dropout_does_not_force_wrong_baro_height():
    f = DroneEstimator('D1')
    f.add(packet('cam1', 1.0, 1.008, 1.0, 1), 1.008)
    f.estimate(1.008)
    f.add(packet('baro', 1.0, 1.3, 1.10, 2), 1.30)
    s = f.estimate(1.3)
    assert 'baro' in s.height_sources
    assert s.x[2] < 1.4
    assert s.P[2, 2] > 0
    f.add(packet('baro', 1.4, 1.7, 1.11, 3), 1.7)
    s = f.estimate(1.7)
    assert s.status in ('DEGRADED', 'LOST', 'PREDICTED')


def test_aruco_detection_synthetic_rendered():
    cv2 = pytest.importorskip('cv2')
    if not hasattr(cv2, 'aruco'):
        pytest.skip('opencv ArUco unavailable')
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    if not hasattr(aruco, 'generateImageMarker'):
        pytest.skip('ArUco marker generator not installed')
    img = np.ones((480, 640), dtype=np.uint8) * 255
    marker = aruco.generateImageMarker(dictionary, 7, 140)
    img[160:300, 250:390] = marker
    K = np.array([[800, 0, 320], [0, 800, 240], [0, 0, 1]], dtype=float)
    poses = detect_aruco_poses(img, K, np.zeros(5), 0.14)
    assert any(p.marker_id == 7 and p.camera_xyz_m[2] > 0 and p.reprojection_rms_px < 2 for p in poses)


def test_vz_channel_accepted_and_improves_velocity():
    f = DroneEstimator('D1')
    seq = 0
    for t in np.arange(0.0, 1.5, 0.066):
        z = 1.0 + 0.3 * float(t)
        assert f.add(packet('cam1', float(t), float(t) + 0.01, z, seq), float(t) + 0.01)
        seq += 1
        assert f.add(
            Packet('vz', float(t), float(t) + 0.05, (math.nan, math.nan, 0.3), (0.05, 0.05, 0.05), seq=seq),
            float(t) + 0.05,
        )
        seq += 1
        f.estimate(float(t) + 0.05)
    s = f.estimate(1.5)
    assert s.rejected['invalid'] == 0 and abs(s.x[5] - 0.3) < 0.05
