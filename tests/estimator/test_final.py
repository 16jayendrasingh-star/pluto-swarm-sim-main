import math, struct
import numpy as np
import pytest
from swarm_v4.state_layer import DroneEstimator, Packet, Config, SwarmFusion, fit_yaw_offset
from swarm_v4.state_layer import filter_core as fc
from swarm_v4.state_layer import msp as M

nan = math.nan


# ---------------------------------------------------------------- raw -> state end to end
def test_end_to_end_raw_msp_and_camera_frames():
    from examples import final_bench as fb

    ev = fb.make_raw_events(1, 10.0)
    r = fb.run(ev, 10.0)
    assert r['pos_xy'] < 3.0 and r['pos_z'] < 3.0 and r['vel_xy'] < 0.12 and r['vel_z'] < 0.15  # cm, cm, m/s, m/s


def test_imu_accel_is_opt_in():
    fu = SwarmFusion(['D1'])
    fu.add_msp_frame('D1', M.encode_response(108, struct.pack('<hhh', 0, 0, 90)), 1.0)
    assert fu.add_msp_frame('D1', M.encode_response(102, struct.pack('<9h', 0, 0, 512, 0, 0, 0, 0, 0, 0)), 1.0) is False


# ---------------------------------------------------------------- MSP / calibration helpers
def test_imu_world_accel_gravity_cancels_at_any_tilt_and_heading():
    rng = np.random.default_rng(0)
    for _ in range(100):
        phi, th = rng.uniform(-0.5, 0.5, 2)
        hd = rng.uniform(0, 360)
        g = np.array([-math.sin(th), math.cos(th) * math.sin(phi), math.cos(th) * math.cos(phi)]) * M.ACC_COUNTS_PER_G
        assert np.allclose(M.imu_to_world_accel(g, math.degrees(phi), math.degrees(th), hd), 0, atol=1e-9)


def test_fit_yaw_offset_recovers_rotation_and_mirror():
    rng = np.random.default_rng(1)
    t = np.arange(0, 60, 1 / 15.0)
    pos = np.column_stack([0.5 * np.sin(1.3 * t) + 0.2 * np.sin(2.9 * t), 0.4 * np.sin(1.7 * t + 1)])
    a = np.column_stack(
        [-0.5 * 1.3**2 * np.sin(1.3 * t) - 0.2 * 2.9**2 * np.sin(2.9 * t), -0.4 * 1.7**2 * np.sin(1.7 * t + 1)]
    )
    th = math.radians(37)
    c, s = math.cos(th), math.sin(th)
    ti = np.arange(0.2, 59, 0.05)
    ai = np.column_stack([np.interp(ti, t, a[:, 0]), np.interp(ti, t, a[:, 1])])
    fw = np.column_stack([c * ai[:, 0] + s * ai[:, 1], -s * ai[:, 0] + c * ai[:, 1]]) + rng.normal(
        0, 0.1, ai.shape
    )  # fw = R(-th) map
    r = fit_yaw_offset(t, pos + rng.normal(0, 0.01, pos.shape), ti, fw)
    assert not r['mirrored'] and abs(r['yaw_offset_rad'] - th) < math.radians(4) and r['quality'] > 0.6
    fw_m = fw.copy()
    fw_m[:, 1] *= -1
    assert fit_yaw_offset(t, pos, ti, fw_m)['mirrored']
    assert fit_yaw_offset(t, np.zeros_like(pos), ti, fw) is None  # no excitation -> refuse


# ---------------------------------------------------------------- filter core
def test_propagate_matches_explicit_model_with_accel_bias():
    k = fc.CVKalman(cfg=Config(adaptive_q=False))
    k.x[:] = 0
    k.x[3:6] = [0.4, -0.2, 0.1]
    k.x[fc.IAX] = 0.1
    k.x[fc.IAY] = -0.05
    k.a = np.array([0.5, 0.3, 9.9])
    k.a_until = 0.1
    P0 = k.P.copy()
    x0 = k.x.copy()
    k.propagate(0.25)
    dt, tau = 0.25, 0.1
    gp = 0.5 * tau * tau + tau * (dt - tau)
    ex = x0[0] + 0.4 * dt + (0.5 - 0.1) * gp
    ev = x0[3] + (0.5 - 0.1) * tau
    assert (
        k.x[0] == pytest.approx(ex) and k.x[3] == pytest.approx(ev) and k.x[2] == pytest.approx(0.1 * dt)
    )  # z accel ignored
    F = np.eye(fc.NX)
    for a in range(3):
        F[a, a + 3] = dt
    F[0, fc.IAX] = F[1, fc.IAY] = -gp
    F[3, fc.IAX] = F[4, fc.IAY] = -tau
    c = k.cfg
    Q = np.zeros((fc.NX, fc.NX))
    for a, sd in ((0, c.process_accel_sd_xy_aided), (1, c.process_accel_sd_xy_aided), (2, c.process_accel_sd_z)):
        q = sd**2
        Q[a, a] = q * dt**4 / 4
        Q[a, a + 3] = Q[a + 3, a] = q * dt**3 / 2
        Q[a + 3, a + 3] = q * dt * dt
    # accel was fresh for part of the interval -> aided sd applies; bias random walks
    Q[fc.IB, fc.IB] = c.baro_bias_rw_sd**2 * dt
    Q[fc.IC, fc.IC] = c.cam2_bias_rw_sd**2 * dt
    Q[fc.IV, fc.IV] = c.vz_bias_rw_sd**2 * dt
    Q[fc.IAX, fc.IAX] = Q[fc.IAY, fc.IAY] = c.accel_bias_rw_sd**2 * dt
    assert np.allclose(k.P, (F @ P0 @ F.T + Q + (F @ P0 @ F.T + Q).T) / 2, atol=1e-12)
    assert np.all(np.linalg.eigvalsh(k.P) > 0)


def test_accel_input_is_held_only_for_accel_hold_s():
    f = DroneEstimator('D', Config(accel_hold_s=0.15))
    f.add(Packet('xy', 1.0, 1.008, (0, 0, nan), (0.02, 0.02, 0.05), seq=1), 1.008)
    f.add(Packet('accel', 1.0, 1.008, (0.8, 0, 0), (0.2, 0.2, 0.2), seq=2), 1.008)
    v1 = f.estimate(1.15).x[3]
    v2 = f.estimate(1.6).x[3]
    assert v1 > 0.05 and v2 == pytest.approx(v1, abs=0.02)  # no further integration after the hold


def test_far_start_is_accepted_immediately():
    f = DroneEstimator('D')
    for i in range(6):
        t = 1 + i * 0.033
        f.add(Packet('xy', t, t + 0.008, (14.0, -9.0, nan), (0.02, 0.02, 0.05), seq=i), t + 0.008)
    s = f.estimate(1.2)
    assert abs(s.x[0] - 14) < 0.1 and abs(s.x[1] + 9) < 0.1 and s.rejected['outlier'] == 0


def test_biased_vario_cannot_lock_out_camera():
    """Regression on the firmware-model scenario: +0.08 m/s vario bias, fixed trust, no bias state, drove
    Z off by >1 m (camera gated out).  The final configuration must stay within a few cm."""
    from examples import compare_z_methods as cz

    ev = [(a, c, tc, v + 0.08 if c == 'vz' else v, sg) for a, c, tc, v, sg in cz.make_events(7, 20, 'F')]
    rows = cz.run_kf(ev, 20, Config(baro_bias_rw_sd=0.063), ('cam1',), 0.102, 0.03, True)
    rms, _, mx = cz.stats(rows, 5, 19)
    assert rms < 3.0 and mx < 10.0  # cm
    off = Config(
        baro_bias_rw_sd=0.063,
        adaptive_trust=False,
        camera_conflict_trust=False,
        vz_bias_initial_sigma_mps=1e-4,
        vz_bias_rw_sd=0.0,
    )
    bad = cz.stats(cz.run_kf(ev, 20, off, ('cam1',), 0.102, 0.03, True), 5, 19)[0]
    assert bad > 30.0  # proves the scenario really reproduces the failure


def test_outlier_counter_is_monotonic_across_folds():
    f = DroneEstimator('D')
    seq = 0
    last = 0
    for k in range(400):
        t = 1 + k * 0.033
        z = 1.2 if k % 25 else 3.0  # periodic outliers
        f.add(Packet('cam1', t, t + 0.01, (nan, nan, z), (0.03, 0.03, 0.03), seq=seq), t + 0.01)
        seq += 1
        s = f.estimate(t + 0.01)
        assert s.rejected['outlier'] >= last
        last = s.rejected['outlier']
    assert last >= 10


def test_secondary_camera_does_not_drive_adaptation():
    """Regression: a fast, differently-noisy cam2 stream must not set the process-noise scale."""
    k = fc.CVKalman(cfg=Config())
    k.t = 1.0
    k.cam1_seen_t = 1.0
    q0 = list(k.qs)
    n0 = k.cam_nis
    for _ in range(50):
        k.correct_height('cam2', 5.0, 0.0025, 16.0)  # huge innovations, but only from cam2
    assert k.qs == q0 and k.cam_nis == n0
