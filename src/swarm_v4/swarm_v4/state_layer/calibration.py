"""Measure (don't assume) the barometer channel: effective lag, offset and noise model.

Use with a short flight log in which the drone moves vertically (>= ~0.2 m amplitude) inside
the camera's view.  `ref_*` is the camera height (reference, correctly time-stamped at capture),
`sens_*` is the onboard altitude (MSP) stamped with GCS *arrival* time.

    sens(t_arrival) ~= ref(t_arrival - lag) + offset + drift(t) + noise

Everything here is offline / non-realtime; results feed Config and msp.altitude_packets().

WHAT THIS FILE DOES:
  Offline tools to MEASURE (not assume) sensor properties from a short flight log, using the camera as
  the reference: barometer lag, barometer noise/drift model, and the yaw offset between the IMU and camera frames.

HOW IT WORKS:
  - estimate_lag(): slides the camera height signal in time and picks the shift with the smallest RMS
    error to the barometer (with parabolic refinement and a "sharpness" identifiability score).
  - fit_noise_model(): fits Var[e(t+d)-e(t)] = 2*sigma_w^2 + rw^2*d by least squares to split white noise from drift.
  - fit_yaw_offset(): compares camera-derived acceleration with IMU acceleration to find the fixed rotation
    (and mirroring) that aligns them. Results feed Config and msp.altitude_packets().
"""

import math
import numpy as np


def _interp_ref(ref_t, ref_z, t):
    return np.interp(t, ref_t, ref_z, left=np.nan, right=np.nan)


# Time delay (s) that best aligns the onboard altitude to the camera height; None if not identifiable.
def estimate_lag(ref_t, ref_z, sens_t, sens_z, max_lag_s=0.8, step_s=0.005, min_excitation_m=0.04):
    """Effective sensor lag [s] that best aligns sens to ref after removing a constant offset.

    Returns dict(lag_s, rmse_m, rmse_zero_lag_m, sharpness) or None if the log has too little motion
    to identify a delay.  sharpness = rmse(at +-50 ms) / rmse(best); ~1 means the lag is not identifiable.
    """
    ref_t = np.asarray(ref_t, float)
    ref_z = np.asarray(ref_z, float)
    sens_t = np.asarray(sens_t, float)
    sens_z = np.asarray(sens_z, float)
    if len(ref_t) < 10 or len(sens_t) < 10:
        return None
    if np.std(sens_z) < min_excitation_m:
        return None
    lags = np.arange(0.0, max_lag_s + step_s, step_s)
    cost = np.full(len(lags), np.inf)
    for i, L in enumerate(lags):
        r = _interp_ref(ref_t, ref_z, sens_t - L)
        ok = np.isfinite(r)
        if ok.sum() < 0.6 * len(sens_t):
            continue
        e = sens_z[ok] - r[ok]
        e -= e.mean()
        cost[i] = math.sqrt(float(np.mean(e * e)))
    if not np.isfinite(cost).any():
        return None
    j = int(np.argmin(cost))
    lag = float(lags[j])
    if 0 < j < len(lags) - 1 and np.isfinite(cost[j - 1]) and np.isfinite(cost[j + 1]):  # parabolic refinement
        c0, c1, c2 = cost[j - 1], cost[j], cost[j + 1]
        den = c0 - 2 * c1 + c2
        if den > 1e-12:
            lag += 0.5 * (c0 - c2) / den * step_s
    k = max(1, int(round(0.05 / step_s)))
    nb = [cost[x] for x in (j - k, j + k) if 0 <= x < len(lags) and np.isfinite(cost[x])]
    sharp = (min(nb) / cost[j]) if nb and cost[j] > 0 else 1.0
    return dict(lag_s=lag, rmse_m=float(cost[j]), rmse_zero_lag_m=float(cost[0]), sharpness=float(sharp))


# Fit white-noise sigma and random-walk drift of the barometer residual.
def fit_noise_model(ref_t, ref_z, sens_t, sens_z, lag_s, ref_sigma_m, max_dt_s=1.5, min_dt_s=0.1):
    """Fit  Var[e(t+d)-e(t)] = 2*sigma_w^2 + rw^2 * d   to the aligned residual e = sens - ref.

    sigma_w -> Packet sigma_xyz[2] for 'baro';  rw -> Config.baro_bias_rw_sd [m/sqrt(s)].
    ref_sigma_m (camera noise) is subtracted from the white part.  Returns None if underdetermined.
    """
    ref_t = np.asarray(ref_t, float)
    ref_z = np.asarray(ref_z, float)
    sens_t = np.asarray(sens_t, float)
    sens_z = np.asarray(sens_z, float)
    r = _interp_ref(ref_t, ref_z, sens_t - lag_s)
    ok = np.isfinite(r)
    t = sens_t[ok]
    e = sens_z[ok] - r[ok]
    if len(t) < 40:
        return None
    D = []
    V = []
    for i in range(len(t)):
        j = np.searchsorted(t, t[i] + min_dt_s)
        while j < len(t) and t[j] - t[i] <= max_dt_s:
            D.append(t[j] - t[i])
            V.append((e[j] - e[i]) ** 2)
            j += 1
    if len(D) < 50:
        return None
    D = np.array(D)
    V = np.array(V)
    A = np.vstack([np.ones_like(D), D]).T
    (a, s2), *_ = np.linalg.lstsq(A, V, rcond=None)
    sigma_w = math.sqrt(max(a / 2.0 - ref_sigma_m**2, 0.0))
    return dict(
        sigma_white_m=sigma_w,
        rw_sd_m_per_sqrt_s=math.sqrt(max(s2, 0.0)),
        offset_m=float(np.mean(e)),
        n_pairs=int(len(D)),
    )


# Fit the rotation/mirror between IMU horizontal accel and camera-frame acceleration.
def fit_yaw_offset(cam_t, cam_xy, imu_t, imu_axy, win_s=0.5, min_cam_acc_rms=0.15):
    """Fit the fixed rotation (and mirror) between firmware-heading-referenced accel and camera map frame.

    Camera acceleration is the 2nd derivative of local quadratic fits to camera XY; imu_axy are the
    horizontal accelerations from msp.imu_to_world_accel (heading-referenced).  Needs a log with real
    horizontal accelerations (e.g. back-and-forth moves, >= 0.2 m/s^2 rms).

    Returns dict(yaw_offset_rad, mirrored, quality, cam_acc_rms) -- quality is the cosine similarity
    after alignment (use only if > ~0.6) -- or None if there was not enough excitation.
    """
    cam_t = np.asarray(cam_t, float)
    cam_xy = np.asarray(cam_xy, float)
    imu_t = np.asarray(imu_t, float)
    imu_axy = np.asarray(imu_axy, float)
    A_cam = []
    A_imu = []
    for t, a in zip(imu_t[::2], imu_axy[::2]):
        m = np.abs(cam_t - t) <= win_s
        if m.sum() < 8:
            continue
        tt = cam_t[m] - t
        try:
            cx = np.polyfit(tt, cam_xy[m, 0], 2)
            cy = np.polyfit(tt, cam_xy[m, 1], 2)
        except Exception:
            continue
        A_cam.append((2 * cx[0], 2 * cy[0]))
        A_imu.append(a)
    if len(A_cam) < 30:
        return None
    C = np.array(A_cam)
    I = np.array(A_imu)
    C = C - C.mean(0)
    I = I - I.mean(0)  # offsets (accel bias, tilt) do not matter here
    if math.sqrt(float(np.mean(np.sum(C * C, axis=1)))) < min_cam_acc_rms:
        return None
    best = None
    for mirrored in (False, True):
        J = I.copy()
        if mirrored:
            J[:, 1] = -J[:, 1]
        th = math.atan2(float(np.sum(J[:, 0] * C[:, 1] - J[:, 1] * C[:, 0])), float(np.sum(J * C)))
        c, s = math.cos(th), math.sin(th)
        R = np.column_stack([c * J[:, 0] - s * J[:, 1], s * J[:, 0] + c * J[:, 1]])
        q = float(np.sum(R * C) / (np.linalg.norm(R) * np.linalg.norm(C) + 1e-12))
        if best is None or q > best['quality']:
            best = dict(
                yaw_offset_rad=th,
                mirrored=mirrored,
                quality=q,
                cam_acc_rms=math.sqrt(float(np.mean(np.sum(C * C, axis=1)))),
            )
    return best
