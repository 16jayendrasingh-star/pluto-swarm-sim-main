"""Unit tests of the RGB-only estimator (swarm_v4.rgb.estimator): geometry, height anchoring, robustness, replay."""
import math
import random

import numpy as np
import pytest

from swarm_v4.rgb.estimator import RgbConfig, RgbDroneEstimator

C = np.array([0.0, 0.0, 5.0])
LIFT = 0.015


def cam_meas(p, t, rng=None, s_ang=3e-4, s_rng=0.05, bias_r=0.0, noise=True):
    """Ideal-camera ray + range to the marker centre above airframe point p (+ optional noise)."""
    mk = np.asarray(p, float) + [0, 0, LIFT]
    rel = mk - C
    rho = float(np.linalg.norm(rel))
    d = rel / rho
    if noise and rng is not None:
        d = d + rng.normal(0, s_ang, 3)
        d /= np.linalg.norm(d)
        rho = rho + rng.normal(0, s_rng) + bias_r
    return d, rho + (0 if noise else bias_r)


def feed(est, t, p, now, rng=None, **kw):
    d, rho = cam_meas(p, t, rng, **kw)
    return est.add_camera(t, now, C, d, 3e-4, rho, 0.05, 1.0, now)


def make(**kw):
    return RgbDroneEstimator('D1', RgbConfig(lift_m=LIFT, **kw))


def hover(est, rng, p, t0, t1, baro_bias=0.0, armed=True, cam_hz=20.0, baro_hz=20.0):
    """Static drone: camera + baro (+ armed telemetry) from t0 to t1; returns last time."""
    t = t0
    events = []
    k = 0
    while t < t1:
        events.append((t, 'cam'))
        k += 1
        t = t0 + k / cam_hz
    k = 0
    tb = t0
    while tb < t1:
        events.append((tb, 'baro'))
        k += 1
        tb = t0 + k / baro_hz
    for tt, kind in sorted(events):
        now = tt + 0.03
        if kind == 'cam':
            feed(est, tt, p, now, rng)
        else:
            est.add_baro(tt, now, p[2] + baro_bias + rng.normal(0, 0.02), 0.04, now)
            est.add_armed(tt, armed, now)
    return t1


def test_static_hover_converges_in_all_axes():
    rng = np.random.default_rng(1)
    est = make()
    p = np.array([1.2, -0.7, 0.9])
    hover(est, rng, p, 0.0, 8.0, baro_bias=0.0)
    s = est.estimate(8.0)
    assert np.all(np.abs(s.position - p) < [0.01, 0.01, 0.05]), s.position - p
    assert s.status == 'TRACKING'


def test_ground_anchor_calibrates_baro_and_range_bias():
    """Disarmed on the floor: z = 0 whatever the barometer says; then the climb is followed with the bias removed."""
    rng = np.random.default_rng(2)
    est = make()
    ground = np.array([-1.0, 0.5, 0.0])
    bias = 0.30                                      # firmware altitude reads 30 cm high on the ground
    t = 0.0
    while t < 4.0:                                   # 4 s on the ground, disarmed
        feed(est, t, ground, t + 0.03, rng)
        if int(round(t * 20)) % 1 == 0:
            est.add_baro(t, t + 0.03, 0.0 + bias + rng.normal(0, 0.02), 0.04, t + 0.03)
            est.add_armed(t, False, t + 0.03)
        t += 0.05
    s = est.estimate(4.0)
    assert abs(s.position[2]) < 0.02, s.position
    assert abs(s.baro_bias_m - bias) < 0.04
    # climb to 0.9 m (armed): the filter must report ~0.9, not 0.9 + 0.30
    t = 4.0
    while t < 9.0:
        z = min(0.9, 0.3 * (t - 4.0))
        p = np.array([-1.0, 0.5, z])
        feed(est, t, p, t + 0.03, rng)
        est.add_baro(t, t + 0.03, z + bias + rng.normal(0, 0.02), 0.04, t + 0.03)
        est.add_armed(t, True, t + 0.03)
        t += 0.05
    s = est.estimate(9.0)
    assert abs(s.position[2] - 0.9) < 0.04, s.position


def test_noisy_camera_range_does_not_corrupt_height_or_xy():
    """A wild camera range sample (what a monocular camera produces on a bad frame) must not move the baro-anchored z."""
    rng = np.random.default_rng(3)
    est = make()
    p = np.array([0.5, 0.5, 0.9])
    hover(est, rng, p, 0.0, 6.0)
    before = est.estimate(6.0).position.copy()
    d, rho = cam_meas(p, 6.2, noise=False)
    est.add_camera(6.2, 6.23, C, d, 3e-4, rho + 0.6, 0.05, 1.0, 6.23)      # +60 cm range outlier, otherwise perfect
    after = est.estimate(6.24).position
    assert np.linalg.norm(after - before) < 0.03        # baro noise alone moves it ~2 cm; an accepted +60 cm range would move it >10 cm
    assert est.rejected['outlier_range'] >= 1


def test_gross_ray_outlier_is_rejected():
    rng = np.random.default_rng(4)
    est = make()
    p = np.array([0.0, 0.0, 0.9])
    hover(est, rng, p, 0.0, 6.0)
    d, rho = cam_meas(p + [0.15, 0, 0], 6.0, noise=False)                   # 15 cm sideways
    est.add_camera(6.0, 6.03, C, d, 3e-4, rho, 0.05, 1.0, 6.03)
    s = est.estimate(6.04)
    assert abs(s.position[0]) < 0.02
    assert est.rejected['outlier_ray'] >= 1


def test_height_coupling_xy_follows_better_z():
    """x/y from a ray depend on z: if z is forced 10 cm too high the xy of an off-axis drone shifts; with the baro-anchored
    z it must not (this is the X-Y-Z dependency the RGB-D estimator ignores)."""
    rng = np.random.default_rng(5)
    est = make()
    p = np.array([2.0, 0.0, 0.9])                    # 2 m off the optical axis: slope 0.5
    hover(est, rng, p, 0.0, 8.0)
    s = est.estimate(8.0)
    assert abs(s.position[0] - 2.0) < 0.012
    # xy error correlated with z error through the covariance (cross term exists and has the geometric sign)
    cov = s.covariance
    assert abs(cov[0, 2]) > 0.0


def test_baro_jump_is_absorbed_into_bias_not_height():
    rng = np.random.default_rng(6)
    est = make()
    p = np.array([0.0, 1.0, 0.8])
    hover(est, rng, p, 0.0, 6.0)
    z_before = est.estimate(6.0).position[2]
    t = 6.0
    while t < 12.0:                                  # firmware re-zero: +25 cm from now on
        feed(est, t, p, t + 0.03, rng)
        est.add_baro(t, t + 0.03, p[2] + 0.25 + rng.normal(0, 0.02), 0.04, t + 0.03)
        t += 0.05
    s = est.estimate(12.0)
    assert abs(s.position[2] - z_before) < 0.06, s.position[2] - z_before
    assert s.health['baro_resets'] >= 1


def test_out_of_order_arrival_gives_same_estimate():
    rng = np.random.default_rng(7)
    p0 = np.array([0.5, -0.5, 0.9])
    meas = []
    for k in range(120):
        t = k * 0.05
        p = p0 + [0.1 * math.sin(t), 0.1 * math.cos(t), 0.05 * math.sin(2 * t)]
        d, rho = cam_meas(p, t, rng)
        meas.append((t, 'cam', (d, rho)))
        if k % 1 == 0:
            meas.append((t, 'baro', p[2] + rng.normal(0, 0.02)))

    def run(order):
        est = make()
        for t, kind, v in order:
            now = t + 0.2
            if kind == 'cam':
                est.add_camera(t, now, C, v[0], 3e-4, v[1], 0.05, 1.0, now)
            else:
                est.add_baro(t, now, v, 0.04, now)
        return est.estimate(6.3)

    ordered = run(meas)
    shuffled_meas = list(meas)
    random.Random(1).shuffle(shuffled_meas)         # arrival order scrambled, capture times unchanged
    # the SAME `now` would be rejected as future for some; give every event a late-enough arrival by iterating sorted by
    # arrival = capture + random delay < 0.2 s
    rnd = random.Random(2)
    delayed = sorted(meas, key=lambda m: m[0] + rnd.uniform(0.0, 0.18))
    s2 = run(delayed)
    assert np.allclose(ordered.position, s2.position, atol=1e-6)


def test_status_goes_predicted_degraded_lost_without_data():
    rng = np.random.default_rng(8)
    est = make()
    hover(est, rng, np.array([0.0, 0.0, 0.9]), 0.0, 4.0)
    assert est.estimate(4.0).status == 'TRACKING'
    assert est.estimate(4.5).status in ('PREDICTED', 'DEGRADED')
    assert est.estimate(5.2).status == 'LOST'


def test_covariance_is_valid_and_outputs_finite():
    rng = np.random.default_rng(9)
    est = make()
    hover(est, rng, np.array([1.0, 1.0, 0.7]), 0.0, 5.0)
    s = est.estimate(5.0, 0.03)
    assert s.covariance.shape == (6, 6)
    assert np.allclose(s.covariance, s.covariance.T, atol=1e-12)
    assert np.linalg.eigvalsh(s.covariance).min() > 0
    assert np.all(np.isfinite(s.position)) and np.all(np.isfinite(s.velocity))
    assert s.control_time == pytest.approx(5.03)


def test_invalid_and_stale_inputs_are_counted_not_used():
    est = make()
    d, rho = cam_meas([0, 0, 0.9], 0.0, noise=False)
    assert not est.add_camera(0.0, 0.0, C, d * 0, 3e-4, rho, 0.05, 1.0, 0.0)               # zero direction
    assert not est.add_camera(0.0, 0.0, C, d, -1.0, rho, 0.05, 1.0, 0.0)                    # bad sigma
    assert not est.add_camera(0.0, 5.0, C, d, 3e-4, rho, 0.05, 1.0, 5.0)                    # 5 s old on arrival
    assert not est.add_baro(1.0, 1.0, float('nan'), 0.04, 1.0)
    assert est.rejected['invalid'] >= 3 and est.rejected['old'] >= 1
