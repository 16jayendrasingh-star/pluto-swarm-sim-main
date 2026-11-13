"""GCS translational-state estimator: published [x,y,z,vx,vy,vz] + five internal bias states.

Internal state: [x,y,z,vx,vy,vz, b_baro, b_cam2, b_vario, b_ax, b_ay].  cam1 (ArUco) is the absolute reference;
every other source is bias-calibrated against it, trusted only while it stays consistent with it, and
measurements are applied at their *capture* time (fixed-lag replay = exact, covariance-aware "z = z' + v*dt").
See docs/FINAL_DESIGN.md.

WHAT THIS FILE DOES:
  The heart of state estimation. Turns a stream of asynchronous, delayed, noisy measurements
  (camera XY/Z, secondary camera, barometer, vertical-speed "vario", accelerometer) into one clean
  position + velocity estimate per drone, with covariance and a health status.

HOW IT WORKS:
  1. Packet = one timestamped measurement (channel, capture time, arrival time, value, sigma).
  2. CVKalman = an 11-state constant-velocity Kalman filter:
        [x y z vx vy vz | baro-bias, cam2-bias, vario-bias, accel-bias-x, accel-bias-y].
     The ArUco camera (cam1) is the absolute truth; every other sensor has its bias estimated against it.
  3. DroneEstimator keeps a short history of packets sorted by CAPTURE time. When a late packet arrives it
     rewinds to a cached snapshot and replays forward (fixed-lag out-of-sequence handling), so a delayed
     measurement is applied at the moment it was really taken.
  4. Adaptation: process noise grows while innovations (NIS) are large (manoeuvring); baro/vario variance
     grows when they disagree with the camera; persistent rejection widens the covariance so the filter can
     re-acquire. Gating rejects outliers.
  5. estimate() propagates to "now" (+ command delay) and labels the result TRACKING / PREDICTED /
     DEGRADED / LOST from sensor ages and uncertainty. SwarmEstimator is just a dict of DroneEstimators.
"""

from dataclasses import dataclass, field
from typing import Optional
import bisect
import math
import time
import numpy as np


@dataclass
class Config:
    height_mode: str = 'adaptive_kalman'  # kept for config compatibility; only mode
    # Source multipliers modify each measurement's information: variance / weight.
    weights: dict = field(default_factory=lambda: {'cam1': 1.0, 'cam2': 0.0, 'baro': 1.0, 'vz': 1.0})
    max_age_s: dict = field(default_factory=lambda: {'cam1': 0.18, 'cam2': 0.18, 'baro': 0.75, 'vz': 0.5})
    baro_bias_m: float = 0.0  # manually calibrated fixed offset; filter also estimates residual bias
    baro_bias_initial_sigma_m: float = 0.45
    baro_bias_rw_sd: float = 0.012  # m/sqrt(s); measure with calibration.fit_noise_model
    cam2_bias_initial_sigma_m: float = 0.05
    cam2_bias_rw_sd: float = 0.003
    vz_bias_initial_sigma_mps: float = 0.05
    vz_bias_rw_sd: float = 0.01  # (m/s)/sqrt(s): onboard vario offset, self-calibrated against camera
    history_s: float = 1.0
    future_slack_s: float = 0.025
    process_accel_sd: Optional[float] = None  # legacy: if set, applies to both XY and Z
    process_accel_sd_xy: float = 1.0  # BASE value; adaptive_q scales it up when manoeuvring
    process_accel_sd_z: float = 0.6
    adaptive_q: bool = True
    q_scale_max: float = 25.0  # variance multiplier cap (sd x5)
    q_up: float = 1.25  # per-update growth of the process-noise scale while innovations are large
    q_down: float = 1.005  # per-update decay while innovations are small
    q_nis_hi: float = 2.0  # smoothed NIS above this -> grow
    q_nis_lo: float = 0.9  # smoothed NIS below this -> decay
    adaptive_trust: bool = True  # innovation-based automatic down-weighting of baro / vz
    trust_scale_max: float = 25.0  # variance multiplier cap
    camera_conflict_trust: bool = True  # persistent camera disagreement lowers trust in baro/vz (IMU-derived)
    xy_reacquire_count: int = 6  # consecutive XY rejections -> widen x/y/vx/vy covariance to re-acquire
    cam_reacquire_count: int = 8  # consecutive camera rejections -> widen z/vz covariance to re-acquire
    accel_hold_s: float = 0.15  # 'accel' input is held at most this long
    accel_bias_initial_sigma: float = 0.3  # m/s^2, horizontal accelerometer offset (self-calibrated vs camera)
    accel_bias_rw_sd: float = 0.02  # (m/s^2)/sqrt(s)
    process_accel_sd_xy_aided: float = 0.4  # base XY process sd while a fresh accel input is available
    accel_off_nis: float = 3.0  # smoothed XY NIS above this -> camera says accel is inconsistent: switch off
    accel_on_nis: float = 1.5
    accel_off_hold_s: float = 3.0  # stay off at least this long
    init_pos_sigma_m: float = 0.3  # prior sigma after initialising from the first measurement
    baro_reset_count: int = 6  # consecutive same-sign baro rejections -> re-zero bias (0=off)
    baro_reset_cam_fresh_s: float = 0.3
    gate_nis: float = 16.0
    xy_tracking_s: float = 0.12
    xy_degraded_s: float = 0.40
    xy_lost_s: float = 0.75
    z_lost_s: float = 0.95
    z_camera_degraded_s: float = 0.70
    max_xy_sigma_m: float = 0.35
    max_z_sigma_m: float = 0.30
    max_velocity_mps: float = 4.0
    max_height_m: float = 8.0
    min_marker_quality: float = 0.25

    def __post_init__(self):
        if self.process_accel_sd is not None:
            self.process_accel_sd_xy = self.process_accel_sd_z = float(self.process_accel_sd)


@dataclass(frozen=True)
class Packet:
    channel: str  # xy, cam1, cam2, baro, accel, vz (xyz[2] = vertical velocity, m/s)
    t_sample: float  # physical capture time IN SAME CLOCK DOMAIN as now
    t_receive: float  # GCS arrival time
    xyz: tuple = (math.nan, math.nan, math.nan)
    sigma_xyz: tuple = (0.05, 0.05, 0.06)
    clock_sigma_s: float = 0.0  # timestamp uncertainty, NOT known transport delay
    frame_id: str = 'map'
    seq: int = 0
    quality: float = 1.0  # marker tracking confidence; adjust marker variance
    marker_type: str = ''  # 'aruco', 'whycon', 'rgbd' (diagnostic only)


@dataclass
class State:
    drone_id: str
    time: float
    control_time: float
    x: np.ndarray  # [x,y,z,vx,vy,vz] at control_time
    P: np.ndarray  # 6x6 marginal covariance
    status: str
    height_sources: dict
    freshness: dict
    rejected: dict
    compute_latency_ms: float = 0.0
    baro_bias_m: float = math.nan
    baro_bias_sigma_m: float = math.inf
    cam2_bias_m: float = math.nan
    vz_bias_mps: float = math.nan
    accel_bias_mps2: tuple = (math.nan, math.nan)
    health: dict = field(default_factory=dict)  # adaptive scales: >1 means "less trusted"/"manoeuvring"


NX = 11
IB = 6
IC = 7
IV = 8
IAX = 9
IAY = 10  # state size; baro/cam2/vario biases, horizontal accelerometer biases
_NIS_CLIP = 25.0


class CVKalman:
    """Eleven-state linear filter: [x,y,z,vx,vy,vz, b_baro, b_cam2, b_vario, b_ax, b_ay] with innovation-based adaptation."""

    def __init__(self, t=0.0, x=None, P=None, acc=None, cfg=None):
        self.cfg = cfg or Config()
        c = self.cfg
        self.t = float(t)
        self.x = np.zeros(NX) if x is None else x.copy()
        self.P = (
            np.diag(
                [
                    4.0,
                    4.0,
                    4.0,
                    1.0,
                    1.0,
                    1.0,
                    c.baro_bias_initial_sigma_m**2,
                    c.cam2_bias_initial_sigma_m**2,
                    c.vz_bias_initial_sigma_mps**2,
                    c.accel_bias_initial_sigma**2,
                    c.accel_bias_initial_sigma**2,
                ]
            )
            if P is None
            else P.copy()
        )
        self.a = np.zeros(3) if acc is None else acc.copy()
        self.a_until = -math.inf
        self.baro_rej = 0
        self.baro_rsum = 0.0
        self.baro_pos = 0  # persistent-baro-disagreement tracker
        self.cam_t = -math.inf  # last accepted camera sample time
        self.cam_nis = 1.0
        self.cam_rej = 0  # camera consistency monitor
        self.cam1_seen_t = -math.inf  # last time the reference camera (cam1) was processed
        self.xy_rej = 0
        self.accel_ok = True
        self.accel_off_until = -math.inf
        self.nis_a = 1.0
        self.qs = [1.0, 1.0]
        self.nis_q = [1.0, 1.0]  # adaptive process-noise (xy, z)
        self.trust = {'baro': 1.0, 'vz': 1.0}
        self.nis_s = {'baro': 1.0, 'vz': 1.0}  # adaptive sensor variance

    def clone(self):
        k = CVKalman.__new__(CVKalman)
        k.cfg = self.cfg
        k.t = self.t
        k.x = self.x.copy()
        k.P = self.P.copy()
        k.a = self.a.copy()
        k.a_until = self.a_until
        k.baro_rej = self.baro_rej
        k.baro_rsum = self.baro_rsum
        k.baro_pos = self.baro_pos
        k.cam_t = self.cam_t
        k.cam_nis = self.cam_nis
        k.cam_rej = self.cam_rej
        k.xy_rej = self.xy_rej
        k.cam1_seen_t = self.cam1_seen_t
        k.accel_ok = self.accel_ok
        k.accel_off_until = self.accel_off_until
        k.nis_a = self.nis_a
        k.qs = list(self.qs)
        k.nis_q = list(self.nis_q)
        k.trust = dict(self.trust)
        k.nis_s = dict(self.nis_s)
        return k

    # ---- time update -------------------------------------------------------------------
    def propagate(self, t):
        c = self.cfg
        dt = float(t) - self.t
        if dt < -1e-7:
            raise ValueError('Non-monotonic propagation')
        if dt <= 0:
            return
        tau = min(dt, max(0.0, self.a_until - self.t))  # accel input is held only accel_hold_s
        if not self.accel_ok:
            tau = 0.0
        aided = tau > 0.0
        sdxy = c.process_accel_sd_xy_aided if aided else c.process_accel_sd_xy
        qxy = sdxy**2 * self.qs[0]
        qz = c.process_accel_sd_z**2 * self.qs[1]
        F = np.eye(NX)
        for a in range(3):
            F[a, a + 3] = dt
        gp = 0.5 * tau * tau + tau * (dt - tau)  # position gain of a constant input applied for tau
        F[0, IAX] = F[1, IAY] = -gp
        F[3, IAX] = F[4, IAY] = -tau  # accelerometer bias enters as -b over tau
        Q = np.zeros((NX, NX))
        for a, q in ((0, qxy), (1, qxy), (2, qz)):
            Q[a, a] = q * dt**4 / 4
            Q[a, a + 3] = Q[a + 3, a] = q * dt**3 / 2
            Q[a + 3, a + 3] = q * dt * dt
        Q[IB, IB] = c.baro_bias_rw_sd**2 * dt
        Q[IC, IC] = c.cam2_bias_rw_sd**2 * dt
        Q[IV, IV] = c.vz_bias_rw_sd**2 * dt
        Q[IAX, IAX] = Q[IAY, IAY] = c.accel_bias_rw_sd**2 * dt
        if aided:
            au = np.array([self.a[0] - self.x[IAX], self.a[1] - self.x[IAY], 0.0])  # z input unused (vario covers z)
        else:
            au = np.zeros(3)
        self.x[:3] += self.x[3:6] * dt + au * gp
        self.x[3:6] += au * tau
        self.P = F @ self.P @ F.T + Q
        self.P = (self.P + self.P.T) * 0.5
        self.t = float(t)

    # ---- adaptation ---------------------------------------------------------------------
    def _adapt_q(self, g, nis):
        if not self.cfg.adaptive_q:
            return
        self.nis_q[g] = 0.9 * self.nis_q[g] + 0.1 * min(nis, _NIS_CLIP)
        c = self.cfg
        if self.nis_q[g] > c.q_nis_hi:
            self.qs[g] = min(self.qs[g] * c.q_up, c.q_scale_max)
        elif self.nis_q[g] < c.q_nis_lo:
            self.qs[g] = max(self.qs[g] / c.q_down, 1.0)

    # Variance multiplier that down-weights baro/vario when they disagree with the camera.
    def _trust_scale(self, ch, nis):
        """Track NIS computed with the NOMINAL variance; return the variance multiplier to apply."""
        if not self.cfg.adaptive_trust:
            return 1.0
        self.nis_s[ch] = 0.95 * self.nis_s[ch] + 0.05 * min(nis, _NIS_CLIP)
        scale = max(self.nis_s[ch], 1.0)
        if self.cfg.camera_conflict_trust:  # the camera is the absolute reference: if it keeps
            scale = max(scale, self.cam_nis)  # disagreeing, the onboard (IMU-derived) channels lose weight
        self.trust[ch] = min(scale, self.cfg.trust_scale_max)
        return self.trust[ch]

    # ---- measurement updates --------------------------------------------------------------
    def correct(self, indices, values, variances, gate=16.0):
        """Horizontal position update (XY). Drives the XY process-noise adaptation and the accel supervisor."""
        P = self.P
        x = self.x
        nis = []
        fail = False
        for ix, z, var in zip(indices, values, variances):
            r = float(z - x[ix])
            S = float(P[ix, ix] + var)
            ok = math.isfinite(S) and S > 0
            n = r * r / S if ok else _NIS_CLIP
            nis.append(n)
            if not ok or n > gate:
                fail = True
        if nis and indices[0] < 2:
            m = sum(nis) / len(nis)
            self._adapt_q(0, m)
            self.nis_a = 0.9 * self.nis_a + 0.1 * min(m, _NIS_CLIP)
            if self.accel_ok and self.nis_a > self.cfg.accel_off_nis:
                self.accel_ok = False
                self.accel_off_until = self.t + self.cfg.accel_off_hold_s
            elif (not self.accel_ok) and self.t >= self.accel_off_until and self.nis_a < self.cfg.accel_on_nis:
                self.accel_ok = True
        if fail:
            if indices[0] < 2:
                self.xy_rej += 1
                if self.xy_rej >= self.cfg.xy_reacquire_count:  # persistent rejection: re-acquire
                    for a in (0, 1):
                        P[a, a] = max(P[a, a], 0.15**2)
                        P[a + 3, a + 3] = max(P[a + 3, a + 3], 1.0)
                    self.xy_rej = 0
            return False
        self.xy_rej = 0
        for ix, z, var in zip(indices, values, variances):
            h = np.zeros(NX)
            h[ix] = 1.0
            self._update(h, z, var)
        return True

    def _gate(self, h, z, var, gate):
        r = float(z - h @ self.x)
        S = float(h @ self.P @ h + var)
        return math.isfinite(S) and S > 0 and r * r / S <= gate

    # Scalar Kalman measurement update with a symmetric, floored covariance.
    def _update(self, h, z, var):
        col = self.P @ h
        S = float(h @ col + var)
        self.x += col * (float(z - h @ self.x) / S)
        P = self.P
        P -= np.outer(col, col) / S  # standard (I-KH)P scalar update; re-symmetrised and floored below
        P += P.T
        P *= 0.5
        d = P.ravel()[:: NX + 1]
        np.maximum(d, 1e-12, out=d)

    # Baro jumped/re-zeroed: trust the camera and move the offset into the bias state.
    def reset_baro_bias(self, sigma):
        """Firmware re-zeroed / jumped: trust the camera, move the bias onto the innovation."""
        self.x[IB] += self.baro_rsum / max(self.baro_rej, 1)
        self.P[IB, :] = 0.0
        self.P[:, IB] = 0.0
        self.P[IB, IB] = sigma**2
        self.baro_rej = 0
        self.baro_rsum = 0.0
        self.baro_pos = 0
        self.nis_s['baro'] = 1.0
        self.trust['baro'] = 1.0

    # Gated Z update for cam1/cam2/baro, including bias handling and re-acquire logic.
    def correct_height(self, channel, z, variance, gate, reset_count=0, cam_fresh_s=0.3, reset_sigma=0.45):
        h = np.zeros(NX)
        h[2] = 1.0
        if channel == 'baro':
            h[IB] = 1.0
        elif channel == 'cam2':
            h[IC] = 1.0
        r = float(z - h @ self.x)
        S0 = float(h @ self.P @ h + variance)
        nis0 = r * r / S0 if (math.isfinite(S0) and S0 > 0) else _NIS_CLIP
        var = variance
        if channel == 'baro':
            if reset_count > 0:
                if nis0 > gate:
                    self.baro_rej += 1
                    self.baro_rsum += r
                    self.baro_pos += int(r > 0)
                    if (
                        self.baro_rej >= reset_count
                        and self.baro_pos in (0, self.baro_rej)
                        and self.t - self.cam_t <= cam_fresh_s
                    ):
                        self.reset_baro_bias(reset_sigma)
                        return False
                else:
                    self.baro_rej = 0
                    self.baro_rsum = 0.0
                    self.baro_pos = 0
            var = variance * self._trust_scale('baro', nis0)
        else:
            # Adaptation / conflict statistics are driven by the reference camera (cam1). The secondary camera
            # (often 4x faster, different noise) only drives them when cam1 has been absent for a while.
            if channel == 'cam1':
                self.cam1_seen_t = self.t
            if channel == 'cam1' or self.t - self.cam1_seen_t > 0.5:
                self._adapt_q(1, nis0)
                self.cam_nis = 0.9 * self.cam_nis + 0.1 * min(nis0, _NIS_CLIP)
        S = float(h @ self.P @ h + var)
        if math.isfinite(S) and S > 0 and r * r / S <= gate:
            self._update(h, z, var)
            if channel != 'baro':
                self.cam_t = self.t
                self.cam_rej = 0
            return True
        if channel != 'baro':
            self.cam_rej += 1
            if self.cam_rej >= self.cfg.cam_reacquire_count:  # persistent camera rejection: re-acquire
                self.P[2, 2] = max(self.P[2, 2], 0.15**2)
                self.P[5, 5] = max(self.P[5, 5], 0.6**2)
                self.cam_rej = 0
        return False

    # Vertical-velocity (vario) update with adaptive trust.
    def correct_vz(self, z, variance, gate):
        """Onboard vertical-velocity (vario) update: vz_meas = vz + b_vario, trust adapts to consistency."""
        h = np.zeros(NX)
        h[5] = 1.0
        h[IV] = 1.0
        r = float(z - h @ self.x)
        S0 = float(h @ self.P @ h + variance)
        nis0 = r * r / S0 if (math.isfinite(S0) and S0 > 0) else _NIS_CLIP
        var = variance * self._trust_scale('vz', nis0)
        S = float(h @ self.P @ h + var)
        if math.isfinite(S) and S > 0 and r * r / S <= gate:
            self._update(h, z, var)
            return True
        return False


class DroneEstimator:
    def __init__(self, drone_id: str, cfg: Optional[Config] = None):
        self.id = drone_id
        self.cfg = cfg or Config()
        if self.cfg.height_mode != 'adaptive_kalman':
            raise ValueError('This package uses height_mode=adaptive_kalman')
        self.anchor = CVKalman(cfg=self.cfg)
        self.events = []
        self.latest_now = 0.0
        self.rejected = {'invalid': 0, 'old': 0, 'future': 0, 'outlier': 0, 'duplicate': 0, 'marker_quality': 0}
        self._seen = set()
        self._cached = None
        self._dirty = True
        self._initialized = False
        self._snapshots = []
        self._dirty_since = float('inf')
        self._outlier_base = 0
        self._folded = False
        self._init_xy = False
        self._init_z = False

    # Validate a packet (frame, age, range, duplicates) and insert it in capture-time order.
    def add(self, p: Packet, now: float) -> bool:
        if p.frame_id != 'map' or p.channel not in ('xy', 'cam1', 'cam2', 'baro', 'accel', 'vz'):
            self.rejected['invalid'] += 1
            return False
        if not all(math.isfinite(v) for v in (p.t_sample, p.t_receive, now, p.clock_sigma_s, p.quality)):
            self.rejected['invalid'] += 1
            return False
        if p.t_sample > now + 1e-4 or p.t_receive > now + self.cfg.future_slack_s:
            self.rejected['future'] += 1
            return False
        if (
            p.t_sample < now - self.cfg.history_s
            or p.t_sample < self.anchor.t - 1e-6
            or (p.channel in self.cfg.max_age_s and now - p.t_sample > self.cfg.max_age_s[p.channel])
        ):
            self.rejected['old'] += 1
            return False
        if p.t_receive < p.t_sample - 0.01:
            self.rejected['invalid'] += 1
            return False
        if (
            p.clock_sigma_s < 0
            or not 0 <= p.quality <= 1
            or len(p.xyz) != 3
            or len(p.sigma_xyz) != 3
            or not all(math.isfinite(s) and s > 0 for s in p.sigma_xyz)
        ):
            self.rejected['invalid'] += 1
            return False
        if not all(math.isfinite(v) for v in p.xyz if not math.isnan(v)):
            self.rejected['invalid'] += 1
            return False
        if p.channel == 'accel':
            if not all(math.isfinite(v) and abs(v) < 15 for v in p.xyz):
                self.rejected['invalid'] += 1
                return False
        elif p.channel == 'xy':
            if not all(math.isfinite(v) and abs(v) <= 100 for v in p.xyz[:2]):
                self.rejected['invalid'] += 1
                return False
        elif p.channel == 'vz':
            if not math.isfinite(p.xyz[2]) or abs(p.xyz[2]) > 2 * self.cfg.max_velocity_mps:
                self.rejected['invalid'] += 1
                return False
        else:
            if not math.isfinite(p.xyz[2]) or not -2 <= p.xyz[2] <= self.cfg.max_height_m + 3:
                self.rejected['invalid'] += 1
                return False
            if p.channel in ('cam1', 'cam2') and p.quality < self.cfg.min_marker_quality:
                self.rejected['marker_quality'] += 1
                return False
        key = (p.channel, p.t_sample, p.seq)
        if key in self._seen:
            self.rejected['duplicate'] += 1
            return False
        self._seen.add(key)
        if not self._initialized:
            self.anchor.t = now - self.cfg.history_s
            self._initialized = True
        self._maybe_init_from(p)
        bisect.insort(self.events, p, key=lambda q: (q.t_sample, q.channel, q.seq))
        self._dirty_since = min(self._dirty_since, p.t_sample)
        self._dirty = True
        self.latest_now = max(self.latest_now, now)
        return True

    # Initialise position/height from the first measurement instead of starting at the origin.
    def _maybe_init_from(self, p: Packet):
        """Start position/height at the first measurement instead of at the origin (no far-start lockout)."""
        if self._folded:
            return
        c = self.cfg
        changed = False
        if p.channel == 'xy' and not self._init_xy:
            self.anchor.x[0:2] = p.xyz[:2]
            self.anchor.P[0, 0] = self.anchor.P[1, 1] = c.init_pos_sigma_m**2
            self._init_xy = changed = True
        if p.channel in ('cam1', 'cam2') and not self._init_z and c.weights.get(p.channel, 0.0) > 0:
            self.anchor.x[2] = p.xyz[2]
            self.anchor.P[2, 2] = c.init_pos_sigma_m**2
            self._init_z = changed = True
        if changed:
            self._snapshots = []
            self._dirty_since = float('-inf')

    def _prop(self, k: CVKalman, t: float):
        k.propagate(t)

    # Apply one packet to a filter copy at its capture time (dispatch by channel).
    def _apply(self, k: CVKalman, p: Packet):
        self._prop(k, p.t_sample)
        if p.channel == 'accel':
            k.a = np.array(p.xyz, dtype=float)
            k.a_until = p.t_sample + self.cfg.accel_hold_s
            return True
        if p.channel == 'xy':
            return k.correct([0, 1], p.xyz[:2], [p.sigma_xyz[i] ** 2 for i in (0, 1)], self.cfg.gate_nis)
        if p.channel == 'vz':
            w = self.cfg.weights.get('vz', 0.0)
            if w <= 0:
                return False
            return k.correct_vz(p.xyz[2], p.sigma_xyz[2] ** 2 / w, self.cfg.gate_nis)
        if self.cfg.weights.get(p.channel, 0.0) <= 0:
            return False
        var = p.sigma_xyz[2] ** 2 / self.cfg.weights[p.channel]
        var += (k.x[5] * p.clock_sigma_s) ** 2
        if p.channel in ('cam1', 'cam2'):
            # Lower confidence marker detections can be used but are less trusted.
            var /= max(p.quality, 0.05) ** 2
        z = p.xyz[2] - (self.cfg.baro_bias_m if p.channel == 'baro' else 0.0)
        return k.correct_height(
            p.channel,
            z,
            var,
            self.cfg.gate_nis,
            self.cfg.baro_reset_count,
            self.cfg.baro_reset_cam_fresh_s,
            self.cfg.baro_bias_initial_sigma_m,
        )

    # Fixed-lag replay: restore a checkpoint and re-apply packets so late data is handled exactly.
    def _rewind(self, now):
        """Causal fixed-lag out-of-sequence correction with cached checkpoints."""
        cutoff = now - self.cfg.history_s
        n_old = 0
        while n_old < len(self.events) and self.events[n_old].t_sample < cutoff:
            n_old += 1
        if n_old:
            self._folded = True
            # Snapshots at/after the earliest late-packet time are stale (and no longer
            # index-aligned with self.events); only the clean prefix may seed the anchor.
            valid = 0
            for snap in self._snapshots:
                if snap[0] < self._dirty_since - 1e-9:
                    valid += 1
                else:
                    break
            del self._snapshots[valid:]
            if len(self._snapshots) >= n_old:
                snap = self._snapshots[n_old - 1]
                self.anchor = snap[1].clone()
                self._outlier_base = snap[5]
                self._snapshots = self._snapshots[n_old:]
            else:
                for e in self.events[:n_old]:
                    if e.t_sample >= self.anchor.t:
                        ok = self._apply(self.anchor, e)
                        if not ok and e.channel != 'accel' and self.cfg.weights.get(e.channel, 1) > 0:
                            self._outlier_base += 1
                self._snapshots = []
            self.events = self.events[n_old:]
            self._seen = {(e.channel, e.t_sample, e.seq) for e in self.events}
        prefix_len = 0
        if self._snapshots:
            for snap in self._snapshots:
                if snap[0] < self._dirty_since - 1e-9:
                    prefix_len += 1
                else:
                    break
        if prefix_len:
            _, start, accepted, xy_last, unused, outliers = self._snapshots[prefix_len - 1]
            k = start.clone()
            accepted = accepted.copy()
        else:
            k = self.anchor.clone()
            accepted = {}
            xy_last = None
            outliers = self._outlier_base
        next_snaps = self._snapshots[:prefix_len]
        for e in self.events[prefix_len:]:
            if e.t_sample < k.t - 1e-6:
                continue
            okay = self._apply(k, e)
            if okay and e.channel == 'xy':
                xy_last = e.t_sample
            elif okay and e.channel in ('cam1', 'cam2', 'baro'):
                accepted[e.channel] = e
            elif not okay and self.cfg.weights.get(e.channel, 1) > 0:
                outliers += 1
            next_snaps.append((e.t_sample, k.clone(), accepted.copy(), xy_last, {}, outliers))
        self._snapshots = next_snaps
        self._dirty_since = float('inf')
        self.rejected['outlier'] = outliers
        return k, accepted, xy_last

    # Produce the current State (x, P, status, ages) propagated to now + command delay.
    def estimate(self, now: float, command_delay_s: float = 0) -> State:
        t_start = time.perf_counter()
        if now < self.anchor.t - 1e-6:
            raise ValueError('Cannot estimate before anchor')
        self.latest_now = max(self.latest_now, now)
        if self._dirty or self._cached is None:
            self._cached = self._rewind(now)
            self._dirty = False
        replayed, accepted, last_xy = self._cached
        k = replayed.clone()
        if now >= k.t:
            self._prop(k, now)
        control_time = now + max(0.0, command_delay_s)
        if control_time > now:
            self._prop(k, control_time)
        ages = {ch: now - e.t_sample for ch, e in accepted.items()}
        ages['xy'] = now - last_xy if last_xy is not None else float('inf')
        z_age = min((ages[ch] for ch in ('cam1', 'cam2', 'baro') if ch in ages), default=float('inf'))
        camera_age = min((ages[ch] for ch in ('cam1', 'cam2') if ch in ages), default=float('inf'))
        xy_age = ages['xy']
        z_sigma = math.sqrt(max(float(k.P[2, 2]), 0.0))
        xy_sigma = math.sqrt(max(float(k.P[0, 0]), float(k.P[1, 1]), 0.0))
        if xy_age > self.cfg.xy_lost_s or z_age > self.cfg.z_lost_s:
            status = 'LOST'
        elif (
            np.any(np.abs(k.x[3:6]) > self.cfg.max_velocity_mps)
            or xy_age > self.cfg.xy_degraded_s
            or camera_age > self.cfg.z_camera_degraded_s
            or xy_sigma > self.cfg.max_xy_sigma_m
            or z_sigma > self.cfg.max_z_sigma_m
        ):
            status = 'DEGRADED'
        elif xy_age > self.cfg.xy_tracking_s or z_age > self.cfg.xy_tracking_s:
            status = 'PREDICTED'
        else:
            status = 'TRACKING'
        height_sources = {
            ch: {
                'age_ms': round((now - e.t_sample) * 1000, 2),
                'sigma_m': e.sigma_xyz[2],
                'quality': e.quality,
                'marker_type': e.marker_type or ('baro' if ch == 'baro' else ''),
            }
            for ch, e in accepted.items()
        }
        health = {
            'q_scale_xy': k.qs[0],
            'q_scale_z': k.qs[1],
            'baro_var_scale': k.trust['baro'],
            'vz_var_scale': k.trust['vz'],
            'accel_in_use': float(k.accel_ok),
        }
        return State(
            self.id,
            now,
            control_time,
            k.x[:6].copy(),
            k.P[:6, :6].copy(),
            status,
            height_sources,
            ages,
            self.rejected.copy(),
            compute_latency_ms=(time.perf_counter() - t_start) * 1000.0,
            baro_bias_m=float(k.x[IB]),
            baro_bias_sigma_m=math.sqrt(max(float(k.P[IB, IB]), 0.0)),
            cam2_bias_m=float(k.x[IC]),
            vz_bias_mps=float(k.x[IV]),
            accel_bias_mps2=(float(k.x[IAX]), float(k.x[IAY])),
            health=health,
        )


class SwarmEstimator:
    def __init__(self, cfg: Optional[Config] = None):
        self.cfg = cfg or Config()
        self.drones = {}

    # Create (or fetch) the per-drone estimator.
    def register(self, drone_id):
        if drone_id not in self.drones:
            self.drones[drone_id] = DroneEstimator(drone_id, self.cfg)
        return self.drones[drone_id]

    def unregister(self, drone_id):
        self.drones.pop(drone_id, None)

    def add(self, drone_id: str, packet: Packet, now: float):
        return self.register(drone_id).add(packet, now)

    # Estimate every registered drone at time `now`.
    def states(self, now: float, command_delay_s: float = 0.0):
        return {key: est.estimate(now, command_delay_s) for key, est in self.drones.items()}
