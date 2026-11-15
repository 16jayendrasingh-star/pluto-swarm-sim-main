import math, struct
import numpy as np
import pytest
from swarm_v4.state_layer import DroneEstimator, Packet, Config, estimate_lag, fit_noise_model
from swarm_v4.state_layer.msp import Altitude, altitude_packets

nan = math.nan


def test_estimate_lag_recovers_known_delay_and_flags_no_motion():
    t = np.arange(0, 20, 1 / 15.0)
    ref = 1.2 + 0.15 * np.sin(2 * np.pi * 0.7 * t) + 0.1 * np.sin(2 * np.pi * 0.3 * t)
    ts = np.arange(0.5, 20, 0.05)
    rng = np.random.default_rng(0)
    sens = (
        1.2
        + 0.15 * np.sin(2 * np.pi * 0.7 * (ts - 0.27))
        + 0.1 * np.sin(2 * np.pi * 0.3 * (ts - 0.27))
        + 0.08
        + rng.normal(0, 0.02, len(ts))
    )
    r = estimate_lag(t, ref, ts, sens)
    assert abs(r['lag_s'] - 0.27) < 0.02
    assert estimate_lag(t, np.full_like(t, 1.2), ts, np.full_like(ts, 1.28)) is None


def test_fit_noise_model_separates_white_and_drift():
    rng = np.random.default_rng(1)
    t = np.arange(0, 40, 1 / 15.0)
    ref = 1.2 + 0.1 * np.sin(t)
    ts = np.arange(0.5, 39, 0.05)
    drift = np.cumsum(rng.normal(0, 0.05 * math.sqrt(0.05), len(ts)))
    sens = 1.2 + 0.1 * np.sin(ts) + 0.05 + drift + rng.normal(0, 0.04, len(ts))
    nm = fit_noise_model(t, ref, ts, sens, 0.0, ref_sigma_m=0.0)
    assert 0.025 < nm['sigma_white_m'] < 0.06 and 0.03 < nm['rw_sd_m_per_sqrt_s'] < 0.08


def test_baro_rezero_does_not_lock_out_baro():
    f = DroneEstimator('D')
    seq = 0
    for k in range(400):
        t = 1 + k * 0.04
        f.add(Packet('cam1', t, t + 0.01, (nan, nan, 1.2), (0.03, 0.03, 0.03), seq=seq), t + 0.01)
        seq += 1
        off = 0.05 if t < 8 else 0.50
        f.add(Packet('baro', t, t + 0.05, (nan, nan, 1.2 + off), (0.05, 0.05, 0.05), seq=seq), t + 0.05)
        seq += 1
        s = f.estimate(t + 0.05)
    assert abs(s.baro_bias_m - 0.50) < 0.05


def test_cam2_bias_is_learned_and_does_not_shift_height():
    f = DroneEstimator('D', Config(weights={'cam1': 1, 'cam2': 1, 'baro': 1, 'vz': 1}))
    seq = 0
    for k in range(500):
        t = 1 + k * 0.02
        if k % 4 == 0:
            f.add(Packet('cam1', t, t + 0.01, (nan, nan, 1.2), (0.03, 0.03, 0.02), seq=seq), t + 0.01)
            seq += 1
        f.add(Packet('cam2', t, t + 0.01, (nan, nan, 1.2 + 0.04), (0.03, 0.03, 0.05), seq=seq), t + 0.01)
        seq += 1
        s = f.estimate(t + 0.01)
    assert abs(s.cam2_bias_m - 0.04) < 0.015 and abs(s.x[2] - 1.2) < 0.02


def test_msp_altitude_packets_undo_firmware_deadband():
    ps = altitude_packets(Altitude(1.2, 0.20), t_recv=10.0, lag_s=0.1, seq=1)
    assert [p.channel for p in ps] == ['baro', 'vz'] and ps[0].t_sample == pytest.approx(9.9)
    assert ps[1].xyz[2] == pytest.approx(0.25)  # 0.20 + 5 cm firmware shrink
    assert altitude_packets(Altitude(1.2, -0.10), 10, 0.1, 2)[1].xyz[2] == pytest.approx(-0.15)
    z = altitude_packets(Altitude(1.2, 0.0), 10, 0.1, 3)[1]
    assert z.xyz[2] == 0.0 and z.sigma_xyz[2] >= 0.06


def test_xy_tracks_maneuver_with_default_process_noise():
    f = DroneEstimator('D')
    seq = 0
    errs = []
    for k in range(300):
        t = 1 + k / 30.0
        x = 0.38 * math.sin(math.pi * t)
        f.add(Packet('xy', t, t + 0.01, (x + 0.0, 0.0, nan), (0.018, 0.018, 0.05), seq=seq), t + 0.01)
        seq += 1
        s = f.estimate(t + 0.01)
        if k > 60:
            errs.append(s.x[0] - 0.38 * math.sin(math.pi * (t + 0.01)))
    assert np.sqrt(np.mean(np.square(errs))) < 0.06
