"""RGB-only GCS state estimator: pixel RAY + marker-size RANGE + barometer -> [x y z vx vy vz] with honest covariance.

WHY A NEW ESTIMATOR (see docs/RGB_ESTIMATOR.md)
  A monocular camera measures a *direction* (the pixel ray through the marker) precisely, and the *distance along it*
  poorly (range from the marker's apparent size, sigma ~ rho^2 / (f * side) * pixel_sigma). The RGB-D estimator is built
  around a camera that delivers a full 3-D point: it takes x, y AND z from that point as if independent. With a
  monocular camera the x/y of such a point inherit the range error (error_xy = off-axis slope * error_range), and the
  weak camera z is allowed to pull on a barometer that is, in fact, the better short-term height sensor.

  This filter therefore keeps the camera's three degrees of freedom separate:

    ray    2 scalar constraints  e_i . (marker - camera) = 0, e_i perpendicular to the measured ray.  Noise is angular
           (sigma_ang * rho), so metric error grows with distance, not with the (poor) range error.
    range  1 scalar, measured as INVERSE range 1/rho (= apparent marker size / (f * side)): 1/|marker - camera| + b_inv.
           Weak, and biased by image effects that are constant in PIXELS (edge growth from blur / threshold / corner
           refinement: measured +0.5 px on the simulator's marker = -11 cm at 4 m). In range units that bias grows as
           rho^2, so a constant range offset is the wrong model; a constant pixel-size offset is a constant b_inv.
           b_inv is learnt while the drone sits on the floor (height known) and then anchors the baro bias.
    baro   z + b_baro = z_baro.  Primary height source; b_baro is a random walk that the range measurement observes
           over time. Jumps / re-zeroing are detected and moved into the bias instead of the height.
    ground a drone that is DISARMED and low is on the floor: z = 0 (this is what makes both biases observable at start).

  Because ray and range constrain different directions of (x, y, z), a better z (baro) automatically tightens x/y
  through the covariance, and a bad range sample can no longer corrupt x/y or the baro-derived height.

STATE  [x y z vx vy vz | b_baro b_range]   constant-velocity + adaptive process noise, fixed-lag replay for
       late (out-of-order) measurements. Camera data is applied at its CAPTURE time. No ground truth is used.

Interfaces mirror what the RGB-D estimator node publishes (Odometry + estimator_health), see nodes/rgb_estimator_node.py.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

NX = 8
IB = 6      # baro bias [m]
IR = 7      # camera inverse-range bias [1/m] (= pixel-size offset / (f * marker side))
_NIS_CLIP = 25.0


@dataclass
class RgbConfig:
    lift_m: float = 0.015                  # marker centre above the airframe centre
    # --- priors ---
    init_pos_sigma_m: float = 0.30
    baro_bias_init_sigma_m: float = 0.50
    inv_range_bias_init_sigma: float = 0.012   # 1/m  (about 1 px of marker size for a 6-16 cm marker)
    # --- slow states ---
    baro_bias_rw: float = 0.010            # m / sqrt(s)   (baro drift)
    inv_range_bias_rw: float = 2e-5        # (1/m) / sqrt(s): a pixel-size offset is essentially constant
    # --- motion model (white-noise acceleration, adaptive) ---
    q_xy: float = 0.6
    q_z: float = 1.2
    adaptive_q: bool = True
    q_scale_max: float = 25.0
    q_up: float = 1.25
    q_down: float = 1.005
    q_nis_hi: float = 2.0
    q_nis_lo: float = 0.9
    # --- camera ---
    sigma_ext_m: float = 0.010             # extrinsic (mount / calibration) error added to the metric ray error
    range_scale_sd: float = 0.015          # relative range scale error (focal length / printed marker size)
    range_var_scale: float = 4.0           # >1: trust the (correlated-error) range less; baro stays the primary height source
    range_huber: float = 0.0               # >0: robust range update, variance scaled by nis/range_huber beyond that (outlier-ish
                                           # samples are down-weighted instead of pulling the height)
    range_min_dt_s: float = 0.10           # use at most one range sample per this interval: marker-size errors are time-
                                           # correlated (sub-pixel phase drifts slowly as the marker grows / shrinks), so 20 Hz
                                           # of them carry far less than 20 Hz of independent information
    range_on_ground: bool = False          # a marker at rest has a FIXED sub-pixel-phase size error (not averaged out by
                                           # repeating it): learn the pixel-size bias in flight, against the baro-calibrated height
    min_quality: float = 0.25
    gate_ray: float = 11.8                 # chi2 gates (2 dof / 1 dof)
    gate_range: float = 12.0
    gate_baro: float = 6.0                 # ~2.4 sigma: a +-15 cm firmware jump (3.7 sigma at a 4 cm sigma) must be caught quickly
    ray_reacquire_count: int = 6           # consecutive ray rejections -> widen x,y,vx,vy
    range_reacquire_count: int = 8         # consecutive range rejections -> widen z / b_range
    # --- barometer ---
    baro_trust_max: float = 9.0            # cap on the NIS-driven baro variance inflation
    baro_trust_min: float = 0.25           # floor: a barometer that is consistently better than its stated sigma is trusted up to 2x more
    baro_reset_count: int = 4              # consecutive same-sign rejections -> move the jump into b_baro
    baro_reset_cam_fresh_s: float = 0.35   # ... only while the camera is fresh enough to say the baro is the odd one out
    baro_reset_sigma_m: float = 0.30
    # --- ground anchor ---
    ground_sigma_m: float = 0.012
    ground_max_z_m: float = 0.35           # only anchor while the filter itself says the drone is low
    ground_max_vz: float = 0.30
    # --- timing / status ---
    history_s: float = 1.2
    future_slack_s: float = 0.03
    max_age_s: float = 0.8                 # measurements older than this on arrival are dropped (webcam latency!)
    xy_tracking_s: float = 0.30
    xy_degraded_s: float = 0.60
    xy_lost_s: float = 1.00
    z_lost_s: float = 1.20
    z_camera_degraded_s: float = 1.00
    max_xy_sigma_m: float = 0.35
    max_z_sigma_m: float = 0.30
    max_velocity_mps: float = 4.0
    max_height_m: float = 8.0


@dataclass
class Event:
    kind: str                # 'cam' | 'baro' | 'armed'
    t: float                 # capture time
    seq: int
    data: dict = field(default_factory=dict)
    t_receive: float = 0.0


_KIND_ORDER = {'armed': 0, 'baro': 1, 'cam': 2}


class RgbKalman:
    """8-state filter. Pure numpy, small enough to clone at every event (fixed-lag replay)."""

    def __init__(self, cfg: RgbConfig, t: float, x_pos, sigma_pos):
        self.cfg = cfg
        self.t = float(t)
        self.x = np.zeros(NX)
        self.x[:3] = x_pos
        c = cfg
        self.P = np.diag([sigma_pos ** 2] * 3 + [1.0, 1.0, 1.0, c.baro_bias_init_sigma_m ** 2,
                                                  c.inv_range_bias_init_sigma ** 2])
        self.qs = [1.0, 1.0]
        self.nis_q = [1.0, 1.0]
        self.nis_baro = 1.0
        self.baro_trust = 1.0
        self.baro_rej = 0
        self.baro_rsum = 0.0
        self.baro_pos = 0
        self.ray_rej = 0
        self.range_rej = 0
        self.cam_t = -math.inf          # last accepted camera sample
        self.armed = None               # None unknown / True / False
        self.baro_resets = 0
        self.range_t = -math.inf        # time of the last range sample used
        self.rho_last = 4.0             # last predicted camera range [m] (converts the range-bias sigma to metres)

    def clone(self):
        k = RgbKalman.__new__(RgbKalman)
        k.__dict__.update(self.__dict__)
        k.x = self.x.copy()
        k.P = self.P.copy()
        k.qs = list(self.qs)
        k.nis_q = list(self.nis_q)
        return k

    # ---------------------------------------------------------------- time update
    def propagate(self, t):
        dt = float(t) - self.t
        if dt < -1e-7:
            raise ValueError('non-monotonic propagation')
        if dt <= 0:
            return
        c = self.cfg
        F = np.eye(NX)
        for a in range(3):
            F[a, a + 3] = dt
        Q = np.zeros((NX, NX))
        for a, q in ((0, c.q_xy ** 2 * self.qs[0]), (1, c.q_xy ** 2 * self.qs[0]), (2, c.q_z ** 2 * self.qs[1])):
            Q[a, a] = q * dt ** 4 / 4
            Q[a, a + 3] = Q[a + 3, a] = q * dt ** 3 / 2
            Q[a + 3, a + 3] = q * dt * dt
        Q[IB, IB] = c.baro_bias_rw ** 2 * dt
        Q[IR, IR] = c.inv_range_bias_rw ** 2 * dt
        self.x[:3] += self.x[3:6] * dt
        self.P = F @ self.P @ F.T + Q
        self.P = (self.P + self.P.T) * 0.5
        self.t = float(t)

    # ---------------------------------------------------------------- helpers
    def _adapt_q(self, g, nis):
        if not self.cfg.adaptive_q:
            return
        c = self.cfg
        self.nis_q[g] = 0.9 * self.nis_q[g] + 0.1 * min(nis, _NIS_CLIP)
        if self.nis_q[g] > c.q_nis_hi:
            self.qs[g] = min(self.qs[g] * c.q_up, c.q_scale_max)
        elif self.nis_q[g] < c.q_nis_lo:
            self.qs[g] = max(self.qs[g] / c.q_down, 1.0)

    def _joseph(self, H, r, R):
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T          # P H^T S^-1  (P symmetric)
        self.x += K @ r
        I_KH = np.eye(NX) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = (self.P + self.P.T) * 0.5
        d = self.P.ravel()[:: NX + 1]
        np.maximum(d, 1e-12, out=d)

    @staticmethod
    def _nis(H, P, r, R):
        S = H @ P @ H.T + R
        try:
            return float(r @ np.linalg.solve(S, r)), S
        except np.linalg.LinAlgError:
            return math.inf, S

    # ---------------------------------------------------------------- camera: ray (2 dof) + range (1 dof)
    def update_ray(self, origin, direction, sigma_ang, quality):
        c = self.cfg
        d = np.asarray(direction, float)
        o = np.asarray(origin, float)
        marker = np.array([self.x[0], self.x[1], self.x[2] + c.lift_m])
        rel = marker - o
        rho = max(float(np.linalg.norm(rel)), 0.3)
        e1 = np.cross(d, [1.0, 0.0, 0.0])
        if np.linalg.norm(e1) < 0.2:
            e1 = np.cross(d, [0.0, 1.0, 0.0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(d, e1)
        H = np.zeros((2, NX))
        H[0, :3] = e1
        H[1, :3] = e2
        r = -np.array([e1 @ rel, e2 @ rel])
        sig = math.sqrt((sigma_ang * rho) ** 2 + c.sigma_ext_m ** 2) / max(quality, 0.05)
        R = np.eye(2) * sig ** 2
        nis, _ = self._nis(H, self.P, r, R)
        self._adapt_q(0, min(nis, _NIS_CLIP) / 2.0)
        if not math.isfinite(nis) or nis > c.gate_ray:
            self.ray_rej += 1
            if self.ray_rej >= c.ray_reacquire_count:
                for a in (0, 1):
                    self.P[a, a] = max(self.P[a, a], 0.15 ** 2)
                    self.P[a + 3, a + 3] = max(self.P[a + 3, a + 3], 1.0)
                self.ray_rej = 0
            return False
        self.ray_rej = 0
        self._joseph(H, r, R)
        return True

    def update_range(self, origin, rho_meas, sigma_range, quality):
        """Marker-size range as inverse range: 1/rho_meas = 1/|marker - camera| + b_inv (noise is ~Gaussian in 1/rho)."""
        c = self.cfg
        o = np.asarray(origin, float)
        marker = np.array([self.x[0], self.x[1], self.x[2] + c.lift_m])
        rel = marker - o
        rho = max(float(np.linalg.norm(rel)), 0.3)
        self.rho_last = rho
        u = rel / rho
        H = np.zeros((1, NX))
        H[0, :3] = -u / rho ** 2
        H[0, IR] = 1.0
        r = np.array([1.0 / rho_meas - (1.0 / rho + self.x[IR])])
        var = c.range_var_scale * (sigma_range / rho_meas ** 2) ** 2 + (c.range_scale_sd / rho) ** 2
        R = np.array([[var / max(quality, 0.05) ** 2]])
        nis, _ = self._nis(H, self.P, r, R)
        if c.range_huber > 0 and math.isfinite(nis) and nis > c.range_huber:
            R = R * (nis / c.range_huber)
        if not math.isfinite(nis) or nis > c.gate_range:
            self.range_rej += 1
            if self.range_rej >= c.range_reacquire_count:
                self.P[2, 2] = max(self.P[2, 2], 0.10 ** 2)
                self.P[IR, IR] = max(self.P[IR, IR], c.inv_range_bias_init_sigma ** 2)
                self.range_rej = 0
            return False
        self.range_rej = 0
        if self.baro_trust < 3.0:               # camera innovations also reveal vertical manoeuvring (baro may be told a loose sigma)
            self._adapt_q(1, nis)
        self._joseph(H, r, R)
        return True

    # ---------------------------------------------------------------- barometer
    def update_baro(self, z, sigma, cam_fresh):
        c = self.cfg
        H = np.zeros((1, NX))
        H[0, 2] = 1.0
        H[0, IB] = 1.0
        r = np.array([z - (self.x[2] + self.x[IB])])
        R0 = np.array([[sigma ** 2]])
        nis0, S0 = self._nis(H, self.P, r, R0)
        if not math.isfinite(nis0) or nis0 > c.gate_baro:
            self.baro_rej += 1
            self.baro_rsum += float(r[0])
            self.baro_pos += int(r[0] > 0)
            if (self.baro_rej >= c.baro_reset_count and self.baro_pos in (0, self.baro_rej) and cam_fresh):
                # the baro stepped away from a camera-anchored estimate: it is the baro offset that changed
                self.x[IB] += self.baro_rsum / self.baro_rej
                self.P[IB, :] = 0.0
                self.P[:, IB] = 0.0
                self.P[IB, IB] = c.baro_reset_sigma_m ** 2
                self.baro_rej, self.baro_rsum, self.baro_pos = 0, 0.0, 0
                self.nis_baro, self.baro_trust = 1.0, 1.0
                self.baro_resets += 1
            return False
        self.baro_rej, self.baro_rsum, self.baro_pos = 0, 0.0, 0
        self._adapt_q(1, nis0)
        self.nis_baro = 0.95 * self.nis_baro + 0.05 * min(nis0, _NIS_CLIP)
        self.baro_trust = min(max(self.nis_baro, c.baro_trust_min), c.baro_trust_max)
        self._joseph(H, r, R0 * self.baro_trust)
        return True

    def update_ground(self):
        """Drone disarmed and low: it is on the floor, z = 0."""
        c = self.cfg
        if self.armed is not False or abs(self.x[2]) > c.ground_max_z_m or abs(self.x[5]) > c.ground_max_vz:
            return False
        H = np.zeros((1, NX))
        H[0, 2] = 1.0
        self._joseph(H, np.array([0.0 - self.x[2]]), np.array([[c.ground_sigma_m ** 2]]))
        return True


class RgbDroneEstimator:
    """One drone: sorted event buffer + fixed-lag replay (late camera frames are applied at their capture time)."""

    def __init__(self, drone_id: str, cfg: RgbConfig | None = None):
        self.id = drone_id
        self.cfg = cfg or RgbConfig()
        self.events: list[Event] = []
        self.base: RgbKalman | None = None        # state before events[0]
        self.ckpt: list[RgbKalman] = []           # ckpt[i] = state after events[i]
        self.acc: list[dict] = []                 # accepted-time bookkeeping after events[i]
        self.base_acc = {'xy': None, 'range': None, 'baro': None, 'cam': None}
        self.rejected = {'invalid': 0, 'old': 0, 'future': 0, 'duplicate': 0, 'quality': 0, 'outlier_ray': 0,
                         'outlier_range': 0, 'outlier_baro': 0}
        self._seen = set()
        self.latest_now = 0.0
        self._seq = 0
        self._cached = None

    # ---------------------------------------------------------------- ingestion
    def _next(self):
        self._seq += 1
        return self._seq

    def _insert(self, ev: Event, now: float) -> bool:
        c = self.cfg
        if not all(math.isfinite(v) for v in (ev.t, ev.t_receive, now)):
            self.rejected['invalid'] += 1
            return False
        if ev.t > now + 1e-4 or ev.t_receive > now + c.future_slack_s:
            self.rejected['future'] += 1
            return False
        if ev.t < now - c.history_s or now - ev.t > c.max_age_s or (self.base is not None and ev.t < self.base.t - 1e-6):
            self.rejected['old'] += 1
            return False
        key = (ev.kind, ev.t, ev.seq)
        if key in self._seen:
            self.rejected['duplicate'] += 1
            return False
        self._seen.add(key)
        sk = (ev.t, _KIND_ORDER[ev.kind], ev.seq)
        idx = self._bisect(sk)
        self.events.insert(idx, ev)
        del self.ckpt[idx:]
        del self.acc[idx:]
        self.latest_now = max(self.latest_now, now)
        self._cached = None
        return True

    def _bisect(self, sk):
        lo, hi = 0, len(self.events)
        while lo < hi:
            mid = (lo + hi) // 2
            e = self.events[mid]
            if (e.t, _KIND_ORDER[e.kind], e.seq) < sk:
                lo = mid + 1
            else:
                hi = mid
        return lo

    def add_camera(self, t_capture, t_receive, origin, direction, sigma_ang, range_m, sigma_range, quality, now,
                   seq=None):
        c = self.cfg
        d = np.asarray(direction, float)
        o = np.asarray(origin, float)
        if (d.shape != (3,) or o.shape != (3,) or not np.all(np.isfinite(d)) or not np.all(np.isfinite(o))
                or not (math.isfinite(sigma_ang) and sigma_ang > 0 and math.isfinite(range_m) and range_m > 0
                        and math.isfinite(sigma_range) and sigma_range > 0 and math.isfinite(quality))):
            self.rejected['invalid'] += 1
            return False
        n = float(np.linalg.norm(d))
        if not 0.5 < n < 1.5:
            self.rejected['invalid'] += 1
            return False
        if quality < c.min_quality:
            self.rejected['quality'] += 1
            return False
        return self._insert(Event('cam', float(t_capture), self._next() if seq is None else seq,
                                  dict(o=o, d=d / n, sa=float(sigma_ang), rho=float(range_m), sr=float(sigma_range),
                                       q=float(min(max(quality, 0.0), 1.0))), float(t_receive)), now)

    def add_baro(self, t_capture, t_receive, z_m, sigma_m, now, seq=None):
        if not (math.isfinite(z_m) and math.isfinite(sigma_m) and 0 < sigma_m < 2
                and -2 <= z_m <= self.cfg.max_height_m + 3):
            self.rejected['invalid'] += 1
            return False
        return self._insert(Event('baro', float(t_capture), self._next() if seq is None else seq,
                                  dict(z=float(z_m), s=float(sigma_m)), float(t_receive)), now)

    def add_armed(self, t_capture, armed: bool, now):
        return self._insert(Event('armed', float(t_capture), self._next(), dict(armed=bool(armed)), float(t_capture)),
                            now)

    # ---------------------------------------------------------------- replay
    def _apply(self, k: RgbKalman | None, ev: Event, acc: dict):
        """Apply one event; returns the (possibly newly created) filter."""
        if ev.kind == 'armed':
            if k is not None:
                k.propagate(ev.t)
                k.armed = ev.data['armed']
            else:
                self._pending_armed = ev.data['armed']
            return k
        if k is None:
            if ev.kind != 'cam':
                return None            # nothing to anchor a baro sample to yet
            d = ev.data
            pos = d['o'] + d['rho'] * d['d'] - np.array([0.0, 0.0, self.cfg.lift_m])
            k = RgbKalman(self.cfg, ev.t, pos, self.cfg.init_pos_sigma_m)
            k.armed = getattr(self, '_pending_armed', None)
            acc.update(xy=ev.t, range=ev.t, cam=ev.t)
            k.cam_t = ev.t
            return k
        k.propagate(ev.t)
        d = ev.data
        if ev.kind == 'cam':
            ok_ray = k.update_ray(d['o'], d['d'], d['sa'], d['q'])
            use_rng = ((k.armed is not False or self.cfg.range_on_ground)
                       and ev.t - k.range_t >= self.cfg.range_min_dt_s)
            ok_rng = k.update_range(d['o'], d['rho'], d['sr'], d['q']) if use_rng else None
            if use_rng:
                k.range_t = ev.t
            if ok_ray:
                acc['xy'] = ev.t
            else:
                self.rejected['outlier_ray'] += 1
            if ok_rng:
                acc['range'] = ev.t
            elif ok_rng is not None:
                self.rejected['outlier_range'] += 1
            if ok_ray or ok_rng:
                acc['cam'] = ev.t
                k.cam_t = ev.t
        elif ev.kind == 'baro':
            fresh = ev.t - k.cam_t <= self.cfg.baro_reset_cam_fresh_s
            if k.update_baro(d['z'], d['s'], fresh):
                acc['baro'] = ev.t
                k.update_ground()
            else:
                self.rejected['outlier_baro'] += 1
        return k

    def _replay(self):
        start = len(self.ckpt)
        if start:
            k = self.ckpt[-1].clone() if self.ckpt[-1] is not None else None
            acc = dict(self.acc[-1])
        else:
            k = self.base.clone() if self.base is not None else None
            acc = dict(self.base_acc)
        for ev in self.events[start:]:
            k = self._apply(k, ev, acc)
            self.ckpt.append(k.clone() if k is not None else None)
            self.acc.append(dict(acc))
        return k, acc

    def _prune(self, now):
        cutoff = now - self.cfg.history_s
        n_old = 0
        while n_old < len(self.events) and self.events[n_old].t < cutoff:
            n_old += 1
        if n_old and len(self.ckpt) >= n_old:
            self.base = self.ckpt[n_old - 1]
            self.base_acc = dict(self.acc[n_old - 1])
            self._seen -= {(e.kind, e.t, e.seq) for e in self.events[:n_old]}
            del self.events[:n_old], self.ckpt[:n_old], self.acc[:n_old]

    # ---------------------------------------------------------------- output
    def estimate(self, now: float, command_delay_s: float = 0.0):
        t0 = time.perf_counter()
        c = self.cfg
        self.latest_now = max(self.latest_now, now)
        k, acc = self._replay()
        self._prune(now)
        if k is None:
            raise ValueError('no camera measurement yet')
        k = k.clone()
        if now >= k.t:
            k.propagate(now)
        control_time = now + max(0.0, command_delay_s)
        if control_time > k.t:
            k.propagate(control_time)
        ages = {'xy': now - acc['xy'] if acc.get('xy') is not None else math.inf,
                'cam1': now - acc['cam'] if acc.get('cam') is not None else math.inf,
                'range': now - acc['range'] if acc.get('range') is not None else math.inf,
                'baro': now - acc['baro'] if acc.get('baro') is not None else math.inf}
        z_age = min(ages['range'], ages['baro'])
        sd = np.sqrt(np.maximum(np.diag(k.P), 0.0))
        xy_sigma = max(sd[0], sd[1])
        if ages['xy'] > c.xy_lost_s or z_age > c.z_lost_s:
            status = 'LOST'
        elif (np.any(np.abs(k.x[3:6]) > c.max_velocity_mps) or ages['xy'] > c.xy_degraded_s
              or ages['cam1'] > c.z_camera_degraded_s or xy_sigma > c.max_xy_sigma_m or sd[2] > c.max_z_sigma_m):
            status = 'DEGRADED'
        elif ages['xy'] > c.xy_tracking_s or z_age > c.xy_tracking_s:
            status = 'PREDICTED'
        else:
            status = 'TRACKING'
        P6 = k.P[:6, :6].copy()
        if k.armed is False:
            # On the floor z is pinned by the ground anchor, but what matters after lift-off is how well the height
            # sources are calibrated: report that (the better of the baro-bias and the range-bias path) so that
            # a pre-flight sigma check cannot pass before the biases have been learnt.
            P6[2, 2] += min(float(k.P[IB, IB]), (k.rho_last ** 2 * math.sqrt(max(float(k.P[IR, IR]), 0.0))) ** 2)
        return RgbState(self.id, now, control_time, k.x[:6].copy(), P6, status, ages,
                        dict(self.rejected), baro_bias_m=float(k.x[IB]), baro_bias_sigma_m=float(sd[IB]),
                        inv_range_bias=float(k.x[IR]), inv_range_bias_sigma=float(sd[IR]),
                        health={'q_scale_xy': k.qs[0], 'q_scale_z': k.qs[1], 'baro_var_scale': k.baro_trust,
                                'baro_resets': float(k.baro_resets), 'on_ground_anchor': float(k.armed is False)},
                        compute_latency_ms=(time.perf_counter() - t0) * 1000.0)


@dataclass
class RgbState:
    drone_id: str
    time: float
    control_time: float
    x: np.ndarray
    P: np.ndarray
    status: str
    freshness: dict
    rejected: dict
    baro_bias_m: float = math.nan
    baro_bias_sigma_m: float = math.inf
    inv_range_bias: float = math.nan          # 1/m
    inv_range_bias_sigma: float = math.inf
    health: dict = field(default_factory=dict)
    compute_latency_ms: float = 0.0

    @property
    def position(self):
        return self.x[:3]

    @property
    def velocity(self):
        return self.x[3:6]

    @property
    def covariance(self):
        return self.P

    @property
    def pos_sigma(self):
        return np.sqrt(np.maximum(np.diag(self.P)[:3], 0.0))

    @property
    def vel_sigma(self):
        return np.sqrt(np.maximum(np.diag(self.P)[3:6], 0.0))


class SwarmRgbEstimator:
    def __init__(self, drone_ids=(), cfg: RgbConfig | None = None):
        self.cfg = cfg or RgbConfig()
        self.drones: dict[str, RgbDroneEstimator] = {}
        for d in drone_ids:
            self.register(d)

    def register(self, drone_id):
        if drone_id not in self.drones:
            self.drones[drone_id] = RgbDroneEstimator(drone_id, self.cfg)
        return self.drones[drone_id]

    def get_state(self, drone_id, now, command_delay_s=0.0):
        return self.drones[drone_id].estimate(now, command_delay_s)

    def states(self, now, command_delay_s=0.0):
        out = {}
        for d, e in self.drones.items():
            try:
                out[d] = e.estimate(now, command_delay_s)
            except ValueError:
                pass
        return out
