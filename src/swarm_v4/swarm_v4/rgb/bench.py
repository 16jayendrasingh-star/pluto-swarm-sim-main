"""Run estimators over identical synthetic streams (rgb.synth) and score them against truth, per axis.

Estimators under comparison
  rgb      swarm_v4.rgb.estimator.SwarmRgbEstimator        (ray + range + baro, this package)
  legacy   state_layer.fusion.SwarmFusion, v4 construction  (what estimator_node(v4_mode) runs today: it is fed the SAME
           monocular detections the hardware path produces today, i.e. a back-projected 3-D point + sigma)
  rgbd     the same legacy filter fed with an RGB-D-style point (depth sensor noise model), as a reference line only
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

from swarm_v4.rgb.estimator import RgbConfig, SwarmRgbEstimator
from swarm_v4.rgb.synth import Faults, Profile, Truth, generate
from swarm_v4.state_layer.filter_core import Config, Packet
from swarm_v4.state_layer.fusion import SwarmFusion

EVAL_SETTLE_S = 2.0       # seconds after a drone's first estimate before it is scored
CMD_DELAY_S = 0.03


@dataclass
class Trace:
    t: list
    drone: list
    err: list
    sig: list
    ms: list
    z_true: list
    status: list
    verr: list = None
    jump: list = None


def _legacy_estimator(ids, loose=False):
    cfg = None
    if loose:    # same filter, packet-age gates widened to webcam latency (what a user would try first)
        cfg = Config(max_age_s={'cam1': 0.8, 'cam2': 0.8, 'baro': 0.8, 'vz': 0.5}, xy_tracking_s=0.35,
                     xy_degraded_s=0.6, xy_lost_s=1.0, z_lost_s=1.2, z_camera_degraded_s=1.0)
    return SwarmFusion(ids, cfg=cfg, whycon_weight=0.0, use_imu_accel=False, use_vario=False, xy_from=('rgbd',))


def run(prof: Profile, truth: Truth, streams, which: str, rgb_cfg: RgbConfig | None = None, tick_hz=50.0,
        rgbd_seed=0):
    n = truth.n
    ids = [f'D{i + 1}' for i in range(n)]
    if which == 'rgb':
        cfg = rgb_cfg or RgbConfig(lift_m=prof.lift_m)
        est = SwarmRgbEstimator(ids, cfg)
    else:
        est = _legacy_estimator(ids, loose=(which == 'legacy_loose'))
    rng = np.random.default_rng(rgbd_seed)
    first = {}
    tr = Trace([], [], [], [], [], [], [], [], [])
    tr.hist = {}
    tick = 1.0 / tick_hz
    next_tick = 0.5
    for s in streams:
        while next_tick <= s.t_arrive:
            _score(est, which, truth, ids, next_tick, first, tr)
            next_tick += tick
        d = ids[s.drone]
        now = s.t_arrive
        p = s.payload
        try:
            if which == 'rgb':
                e = est.register(d)
                if s.kind == 'cam':
                    m = p['m']
                    e.add_camera(p['t'], now, m.origin, m.direction, m.sigma_ang, m.range_m, m.sigma_range_m,
                                 m.quality, now)
                elif s.kind == 'baro':
                    e.add_baro(p['t'], now, p['z'], p['s'], now)
                else:
                    e.add_armed(p['t'], p['armed'], now)
            else:
                if s.kind == 'cam':
                    m = p['m']
                    pos, sg = m.position, tuple(m.sigma)
                    if which in ('rgbd',):  # reference only: depth camera, true depth (a + b z^2 noise) via the GCS camera
                        sz = 0.005 + 0.002 * p['depth'] ** 2
                        pos = p['rgbd_point'] + np.array([0.0, 0.0, rng.normal(0, sz)])
                        sg = (0.004, 0.004, sz)
                    est.add_camera_detection(d, t_capture=p['t'], t_receive=now, point_map_m=pos, sigma_m=sg,
                                             marker_type='rgbd', quality=max(float(m.quality), 0.3), now=now)
                elif s.kind == 'baro':
                    est.swarm.add(d, Packet('baro', p['t'], now, (math.nan, math.nan, p['z']),
                                            (0.06, 0.06, p['s']), seq=est._next()), now)
        except (ValueError, KeyError):
            pass
    return tr


def _score(est, which, truth, ids, now, first, tr: Trace):
    for i, d in enumerate(ids):
        try:
            st = est.get_state(d, now, CMD_DELAY_S) if which != 'rgb' else est.get_state(d, now, CMD_DELAY_S)
        except (ValueError, KeyError):
            continue
        first.setdefault(d, now)
        if now - first[d] < EVAL_SETTLE_S:
            continue
        pt, vt, _ = truth.state(i, now + CMD_DELAY_S)
        sig = st.pos_sigma if hasattr(st, 'pos_sigma') else st.pos_sigma
        ms = st.compute_latency_ms if which == 'rgb' else st.raw.compute_latency_ms
        tr.t.append(now)
        tr.drone.append(i)
        tr.err.append(np.asarray(st.position, float) - pt)
        tr.sig.append(np.asarray(sig, float))
        tr.ms.append(ms)
        tr.z_true.append(pt[2])
        h = tr.hist.setdefault(d, [])
        h.append((now, np.asarray(st.position, float), np.asarray(st.velocity, float)))
        while h and now - h[0][0] > 0.5:
            h.pop(0)
        old = next((x for x in h if now - x[0] >= 0.3 - 1e-9), None)
        tr.jump.append(float(np.linalg.norm(np.asarray(st.position, float) - (old[1] + old[2] * (now - old[0])))) if old else 0.0)
        tr.verr.append(np.asarray(st.velocity, float) - vt)
        tr.status.append(st.status)


def metrics(tr: Trace, only_airborne=True):
    if not tr.t:
        return None
    E = np.array(tr.err)
    S = np.array(tr.sig)
    z = np.array(tr.z_true)
    mask = z > 0.05 if only_airborne else np.ones(len(z), bool)
    E, S = E[mask], S[mask]
    out = {'n': int(mask.sum())}
    for a, name in enumerate('xyz'):
        e = E[:, a]
        s = np.maximum(S[:, a], 1e-6)
        out[name] = {'rms_cm': float(100 * np.sqrt(np.mean(e ** 2))), 'bias_cm': float(100 * np.mean(e)),
                     'p95_cm': float(100 * np.percentile(np.abs(e), 95)), 'max_cm': float(100 * np.max(np.abs(e))),
                     'sigma_cm': float(100 * np.mean(s)), 'nees': float(np.mean((e / s) ** 2)),
                     'cover95': float(np.mean(np.abs(e) < 1.96 * s))}
    out['rms3d_cm'] = float(100 * np.sqrt(np.mean(np.sum(E ** 2, axis=1))))
    V = np.array(tr.verr)[mask]
    out['vel_rms_cm_s'] = [float(100 * np.sqrt(np.mean(V[:, a] ** 2))) for a in range(3)]
    J = np.array(tr.jump)[mask]
    out['jump_max_m'] = float(J.max()) if len(J) else 0.0   # supervisor trips ESTIMATE_JUMP at 0.30 m
    out['jump_p999_m'] = float(np.percentile(J, 99.9)) if len(J) else 0.0
    out['vel_max_cm_s'] = [float(100 * np.max(np.abs(V[:, a]))) for a in range(3)]
    ms = np.array(tr.ms)
    out['ms_mean'] = float(ms.mean())
    out['ms_p95'] = float(np.percentile(ms, 95))
    st = np.array(tr.status)
    out['frac_tracking'] = float(np.mean(st[mask] == 'TRACKING'))
    out['frac_lost'] = float(np.mean(st[mask] == 'LOST'))
    return out


def compare(prof: Profile, n: int, seed: int, faults: Faults, duration=70.0, which=('rgb', 'legacy', 'legacy_loose', 'rgbd'),
            rgb_cfg=None, truth_kwargs=None):
    truth = Truth(prof, n, seed, duration=duration, **(truth_kwargs or {}))
    truth, streams, pstats = generate(prof, n, seed, faults, truth=truth, duration=duration)
    res = {}
    for w in which:
        t0 = time.perf_counter()
        tr = run(prof, truth, streams, w, rgb_cfg=rgb_cfg)
        res[w] = metrics(tr)
        if res[w]:
            res[w]['wall_s'] = time.perf_counter() - t0
    res['_perception'] = {'detections': pstats.detections, 'rejected': dict(pstats.rejected)}
    return res
