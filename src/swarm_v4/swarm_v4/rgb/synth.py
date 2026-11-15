"""Pixel-level synthetic sensor world for evaluating RGB estimators (no ROS, no images, no ground truth to the filters).

Truth trajectory (takeoff, formation, rotating circle with a vertical travelling wave, landing) -> marker corners
projected through a TRUE camera (+ pixel noise) -> the SAME perception code that runs on real frames
(RgbMarkerPerception._pose, IPPE solvePnP) with a PERTURBED (estimated) camera -> measurement streams with latency,
jitter, loss and outliers. Barometer: lagged height + random-walk bias + drift + scale error + noise + spikes + a jump
+ dropouts. Identical streams feed every estimator under comparison.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace

import cv2
import numpy as np

from swarm_v4.rgb.perception import RgbMarkerPerception, make_cfg
from swarm_v4.simulation.rgbd_camera import Intrinsics, NADIR, rot_vec
from swarm_v4.state_layer.rgbd_perception import EstimatedCamera

G = 9.81


@dataclass(frozen=True)
class Profile:
    name: str
    width: int
    height: int
    hfov_deg: float
    cam_height_m: float
    marker_m: float
    lift_m: float
    arena_x: float
    arena_y: float
    hover_m: float
    wave_amp_m: float
    wave_period_s: float
    spacing_m: float
    cam_hz: float
    baro_sigma_m: float          # what the estimator is TOLD
    lens_dist: tuple = (-0.12, 0.05, 0.001, -0.001, 0.0)


SIM_RGB = Profile('sim_rgb', 1280, 960, 100.0, 5.01, 0.16, 0.015, 6.0, 6.0, 0.90, 0.22, 6.0, 0.68, 20.0, 0.04)
C920_ARENA = Profile('c920_arena', 1920, 1080, 70.4, 2.7432, 0.06, 0.015, 2.7432, 2.1336, 0.65, 0.10, 6.0, 0.68, 30.0,
                     0.10, lens_dist=(-0.03, 0.01, 0.0005, -0.0005, 0.0))


@dataclass
class Faults:
    """Everything that makes real sensors worse than the happy path. Defaults = a well-calibrated, quiet setup."""
    pixel_sigma: float = 0.30
    static_phase_sd_px: float = 0.25       # extra FIXED per-drone size error while the marker is at rest on the floor
    phase_alias_px: float = 0.35           # amplitude of the SIZE error that cycles with the marker's sub-pixel phase: slowly
                                           # time-correlated (period = 1 px of apparent size), the ROS simulator shows +-7 cm at 4 m
    edge_growth_px: float = 0.28           # detected marker corners sit this far OUTWARD (blur / threshold / refinement); the
                                           # ROS simulator measures +0.28 px per corner (+0.56 px of side)
    corner_outlier_prob: float = 0.0       # fraction of detections whose corners are off by ~12 px
    frame_drop_prob: float = 0.0
    latency_s: float = 0.06
    latency_jitter_s: float = 0.01
    blackout: tuple = ()                    # ((drone index, t0, t1), ...) marker not seen
    # camera calibration the GCS believes vs the truth
    focal_err: float = 0.0                  # relative
    pp_err_px: float = 0.0
    tilt_err_deg: float = 0.0
    cam_pos_err_m: float = 0.0
    marker_size_err: float = 0.0            # relative: the printed marker is not exactly the configured size
    # barometer
    baro_sigma_m: float = 0.02
    baro_bias_init_sd: float = 0.04
    baro_bias_rw: float = 0.004             # m / sqrt(s)
    baro_drift_mps: float = 0.0             # slow ramp
    baro_scale_err: float = 0.0             # z_baro = z * (1 + e)
    baro_lag_s: float = 0.10                # true sensor lag
    baro_lag_assumed_s: float = -1.0        # lag the stamping side subtracts (-1 = exact, like the sim plant)
    baro_hz: float = 20.0
    baro_spike_prob: float = 0.0
    baro_spike_m: float = 0.5
    baro_jump: tuple = ()                   # ((drone index, t, delta_m), ...)
    baro_dropout: tuple = ()                # ((t0, t1), ...) all drones
    arm_hz: float = 20.0


def circle_radius(n, spacing):
    return spacing / 2 if n < 2 else spacing / (2 * math.sin(math.pi / n)) + 0.03


class Truth:
    """Analytic multi-drone mission: ground -> staggered takeoff -> formation -> rotating circle + wave -> landing."""

    def __init__(self, prof: Profile, n: int, seed: int, wave_amp=None, wave_period=None, duration=60.0):
        rng = np.random.default_rng(seed)
        self.prof, self.n, self.dur = prof, n, duration
        self.R = circle_radius(n, prof.spacing_m)
        lim_x, lim_y = prof.arena_x / 2 - 0.35, prof.arena_y / 2 - 0.35
        starts = []
        while len(starts) < n:                                   # scattered ground starts, >=0.5 m apart, in view
            p = np.array([rng.uniform(-lim_x, lim_x), rng.uniform(-lim_y, lim_y)])
            if all(np.linalg.norm(p - q) > 0.5 for q in starts):
                starts.append(p)
        self.start = np.array(starts)
        self.A = prof.wave_amp_m if wave_amp is None else wave_amp
        self.T = prof.wave_period_s if wave_period is None else wave_period
        self.stagger = 0.6
        self.t_start = 5.0                     # preflight dwell on the ground (disarmed) before the first takeoff
        self.t_climb = 4.0
        self.t_acq = 8.0
        self.t_land = duration - 8.0
        self.omega = 2 * math.pi / 18.0
        # slot assignment: by angle order of the starts (any bijection is fine for the evaluation)
        ang = np.arctan2(self.start[:, 1], self.start[:, 0])
        self.slot = np.empty(n, int)
        self.slot[np.argsort(ang)] = np.arange(n)

    def armed(self, i, t):
        return t >= self.t_start + i * self.stagger - 0.5 and t < self.t_land + 7.0

    def pos(self, i, t):
        P, n = self.prof, self.n
        t0 = self.t_start + i * self.stagger
        s = lambda x: x * x * (3 - 2 * min(max(x, 0.0), 1.0)) if 0 <= x <= 1 else (0.0 if x < 0 else 1.0)
        hover = P.hover_m
        z_up = hover * s((t - t0) / self.t_climb)
        t_a0 = self.t_start + n * self.stagger + self.t_climb
        a = s((t - t_a0) / self.t_acq)
        th = 2 * math.pi * self.slot[i] / n + self.omega * max(t - (t_a0 + self.t_acq), 0.0)
        slot_xy = self.R * np.array([math.cos(th), math.sin(th)])
        xy = (1 - a) * self.start[i] + a * slot_xy
        t_w = t_a0 + self.t_acq
        ramp = s((t - t_w) / 3.0) * (1 - s((t - (self.t_land - 3.0)) / 3.0))
        z = z_up + ramp * self.A * math.sin(2 * math.pi * (t - t_w) / self.T - 2 * math.pi * self.slot[i] / n)
        if t > self.t_land:
            sink = s((t - self.t_land) / 6.5)
            z = z * (1 - sink)
            hold = np.array([self.R * math.cos(th), self.R * math.sin(th)])
            xy = hold
        return np.array([xy[0], xy[1], max(z, 0.0)])

    def state(self, i, t, dt=1e-3):
        p = self.pos(i, t)
        v = (self.pos(i, t + dt) - self.pos(i, t - dt)) / (2 * dt)
        acc = (self.pos(i, t + dt) - 2 * p + self.pos(i, t - dt)) / dt ** 2
        return p, v, acc

    def normal(self, i, t):
        _, _, acc = self.state(i, t, 5e-3)
        n = np.array([acc[0], acc[1], G + acc[2]])
        return n / np.linalg.norm(n)


def _perturbed(prof: Profile, f: Faults, rng):
    intr_t = Intrinsics.from_hfov(prof.width, prof.height, prof.hfov_deg, prof.lens_dist)
    C_t = np.array([0.02, -0.03, prof.cam_height_m])
    R_t = rot_vec([0.004, -0.003, 0.0]) @ NADIR
    intr_e = Intrinsics(prof.width, prof.height, intr_t.fx * (1 + f.focal_err), intr_t.fy * (1 + f.focal_err),
                        intr_t.cx + f.pp_err_px, intr_t.cy - f.pp_err_px, prof.lens_dist)
    tilt = np.deg2rad(f.tilt_err_deg) * np.array([0.8, -0.6, 0.0])
    R_e = rot_vec(tilt) @ R_t
    C_e = C_t + f.cam_pos_err_m * np.array([0.5, -0.5, 0.7])
    return intr_t, C_t, R_t, EstimatedCamera(intr_e, C_e, R_e, 0.0, 0.010, 0.005, {})


@dataclass
class Stream:
    t_arrive: float
    kind: str                 # 'cam' | 'baro' | 'arm'
    drone: int
    payload: dict


def generate(prof: Profile, n: int, seed: int, faults: Faults, truth: Truth | None = None, duration=60.0):
    """-> (truth, streams sorted by arrival, perception stats). Same streams for every estimator."""
    rng = np.random.default_rng(seed + 1000)
    truth = truth or Truth(prof, n, seed, duration=duration)
    intr_t, C_t, R_t, cam_e = _perturbed(prof, faults, rng)
    rvec_t, _ = cv2.Rodrigues(np.asarray(R_t, float))
    tvec_t = (-R_t @ C_t).reshape(3, 1)
    side_true = prof.marker_m * (1 + faults.marker_size_err)
    cfg = make_cfg(prof.marker_m, prof.lift_m, prof.arena_x + 2.0, prof.arena_y + 2.0, pixel_sigma=max(faults.pixel_sigma, 0.2) * 1.0,
                   min_side_px=8.0, max_tilt_deg=45.0, max_reproj_px=4.0, xy_margin_m=1.5, z_margin_m=1.0)
    m2d = {i: f'D{i + 1}' for i in range(n)}
    perc = RgbMarkerPerception(cam_e, m2d, cfg)
    h = side_true / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    out: list[Stream] = []
    static_phase = rng.normal(0, faults.static_phase_sd_px, n)
    alias_phase = rng.uniform(0, 2 * math.pi, n)
    dt = 1.0 / prof.cam_hz
    ns = int(truth.dur / dt)
    for k in range(ns):
        tc = k * dt + 0.5
        if rng.random() < faults.frame_drop_prob:
            continue
        lat = max(0.005, faults.latency_s + rng.normal(0, faults.latency_jitter_s))
        for i in range(n):
            if any(i == b[0] and b[1] <= tc < b[2] for b in faults.blackout):
                continue
            p, _, _ = truth.state(i, tc)
            nrm = truth.normal(i, tc)
            xax = np.array([1.0, 0, 0]) - nrm[0] * nrm
            xax /= np.linalg.norm(xax)
            yax = np.cross(nrm, xax)
            Rm = np.stack([xax, yax, nrm], 1)
            w = (p + np.array([0, 0, prof.lift_m])) + obj @ Rm.T
            uv, _ = cv2.projectPoints(w, rvec_t, tvec_t, intr_t.K, intr_t.D)
            uv4 = uv.reshape(4, 2)
            cc = uv4.mean(0)
            outward = (uv4 - cc) / np.linalg.norm(uv4 - cc, axis=1, keepdims=True)
            size_px = float(np.mean([np.linalg.norm(uv4[j] - uv4[(j + 1) % 4]) for j in range(4)]))
            growth = faults.edge_growth_px + 0.5 * faults.phase_alias_px * math.sin(2 * math.pi * size_px + alias_phase[i])
            if p[2] < 0.02:                                    # at rest: sub-pixel phase never changes -> fixed error
                growth += static_phase[i]
            c4 = uv4 + outward * growth + rng.normal(0, faults.pixel_sigma, (4, 2))
            if rng.random() < faults.corner_outlier_prob:
                c4 = c4 + rng.normal(0, 12.0, (1, 2))
            m = perc.measure_corners(i, c4, tc, tc + lat)
            if m is not None:
                # RGB-D reference sensor: pixel of the marker centre + TRUE depth, back-projected with the same
                # (mis-calibrated) camera the GCS holds. Used only to build the 'rgbd' comparison line.
                ctr = p + np.array([0, 0, prof.lift_m])
                uvc, _ = cv2.projectPoints(ctr.reshape(1, 3), rvec_t, tvec_t, intr_t.K, intr_t.D)
                depth = float((R_t @ (ctr - C_t))[2])
                ray = cam_e.pixel_to_ray(uvc.reshape(1, 2) + rng.normal(0, faults.pixel_sigma / 2, (1, 2)))[0]
                pc = np.array([ray[0] * depth, ray[1] * depth, depth])
                out.append(Stream(tc + lat, 'cam', i, dict(t=tc, m=m, depth=depth,
                                                           rgbd_point=cam_e.cam_to_world(pc) - np.array([0, 0, prof.lift_m]))))
    # barometer + armed telemetry
    nb = int(truth.dur * faults.baro_hz)
    bias = rng.normal(0, faults.baro_bias_init_sd, n)
    for k in range(nb):
        tb = k / faults.baro_hz + 0.5
        if any(a <= tb < b for a, b in faults.baro_dropout):
            bias += rng.normal(0, faults.baro_bias_rw / math.sqrt(faults.baro_hz), n)
            continue
        bias += rng.normal(0, faults.baro_bias_rw / math.sqrt(faults.baro_hz), n)
        for i in range(n):
            zt = truth.pos(i, tb - faults.baro_lag_s)[2]
            jump = sum(j[2] for j in faults.baro_jump if j[0] == i and tb >= j[1])
            spike = faults.baro_spike_m * rng.choice([-1, 1]) if rng.random() < faults.baro_spike_prob else 0.0
            zb = zt * (1 + faults.baro_scale_err) + bias[i] + faults.baro_drift_mps * tb + jump + spike \
                + rng.normal(0, faults.baro_sigma_m)
            out.append(Stream(tb + 0.02, 'baro', i, dict(t=tb - (faults.baro_lag_s if faults.baro_lag_assumed_s < 0 else faults.baro_lag_assumed_s), z=zb, s=prof.baro_sigma_m, diag_bias=float(bias[i]))))
    na = int(truth.dur * faults.arm_hz)
    for k in range(na):
        ta = k / faults.arm_hz + 0.5
        for i in range(n):
            out.append(Stream(ta + 0.03, 'arm', i, dict(t=ta, armed=truth.armed(i, ta))))
    out.sort(key=lambda s: s.t_arrive)
    return truth, out, perc.stats
