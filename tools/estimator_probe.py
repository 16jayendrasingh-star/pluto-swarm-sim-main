#!/usr/bin/env python3
"""Scoring probe for a RUNNING simulation: per-axis estimator error against simulator truth (evaluation only).

  source install/setup.bash && python3 tools/estimator_probe.py --out /tmp/probe.json [--drones 4] [--label rgb]

Subscribes to /swarm/<id>/estimated_state, /swarm/<id>/ground_truth and /swarm/<id>/estimator_health. It never publishes,
so it cannot influence the run. Works for both camera modes (same topics). Samples are scored while the drone is airborne
(truth z > 5 cm). Ctrl-C (or --seconds) prints and saves X / Y / Z rms, p95, max, mean sigma and NEES separately.
"""
import argparse
import bisect
import json
import math
import time
from collections import defaultdict, deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class Probe(Node):
    def __init__(self, n, label, record=''):
        super().__init__('estimator_probe', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.rec = open(record, 'w') if record else None
        self.ids = [f'D{i + 1}' for i in range(n)]
        self.label = label
        self.truth = {d: deque(maxlen=600) for d in self.ids}      # (t, pos)
        self.pending = {d: deque(maxlen=400) for d in self.ids}    # estimates waiting for truth to catch up
        self.rows = []
        self.det = defaultdict(list)           # drone -> (t, range_err, lateral_err, sigma_range, sigma_lat, side_px)
        self.bias = defaultdict(list)          # drone -> (t_wall, baro_bias, range_bias)
        self.create_subscription(String, '/swarm/perception/detections', self.on_det, 50)
        self.perc_status = {}
        self.create_subscription(String, '/swarm/perception/status', self.on_perc_status, 10)
        self.health = {}
        self.ms = defaultdict(list)
        for d in self.ids:
            self.create_subscription(Odometry, f'/swarm/{d}/ground_truth', lambda m, d=d: self.on_truth(d, m), 50)
            self.create_subscription(Odometry, f'/swarm/{d}/estimated_state', lambda m, d=d: self.on_est(d, m), 50)
            self.create_subscription(String, f'/swarm/{d}/estimator_health', lambda m, d=d: self.on_health(d, m), 20)
            if self.rec:
                from geometry_msgs.msg import Vector3Stamped
                self.create_subscription(Vector3Stamped, f'/swarm/{d}/baro_sample', lambda m, d=d: self.log(
                    'baro', d=d, stamp=m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, z=m.vector.z, s=m.vector.y), 50)
                self.create_subscription(String, f'/swarm/{d}/telemetry', lambda m, d=d: self.log(
                    'tel', d=d, data=m.data), 50)

    def on_perc_status(self, m):
        try:
            self.perc_status = json.loads(m.data)
        except ValueError:
            pass

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, kind, **kw):
        if self.rec:
            self.rec.write(json.dumps({'k': kind, 'now': self.now(), **kw}) + '\n')

    @staticmethod
    def ts(m):
        return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec

    def on_truth(self, d, m):
        p = m.pose.pose.position
        self.truth[d].append((self.ts(m), np.array([p.x, p.y, p.z])))
        if self.rec and int(self.ts(m) * 50) % 5 == 0:
            self.log('truth', d=d, t=self.ts(m), p=[p.x, p.y, p.z])
        self.flush(d)

    def on_health(self, d, m):
        try:
            h = json.loads(m.data)
            self.health[d] = h
            if 'baro_bias_m' in h:
                self.bias[d].append((time.time(), h.get('baro_bias_m'), h.get('range_bias_m')))
            if 'filter_ms' in h:
                self.ms[d].append(float(h['filter_ms']))
        except ValueError:
            pass

    def on_est(self, d, m):
        p = m.pose.pose.position
        cov = m.pose.covariance
        sig = np.sqrt(np.maximum([cov[0], cov[7], cov[14]], 0.0))
        self.pending[d].append((self.ts(m), np.array([p.x, p.y, p.z]), sig, self.health.get(d, {}).get('status', '?')))
        self.flush(d)

    def on_det(self, m):
        try:
            fr = json.loads(m.data)
        except ValueError:
            return
        self.log('det', frame=fr)
        tc = float(fr.get('t_capture', 0.0))
        for x in fr.get('detections', []):
            d, ray = x.get('drone_id'), x.get('ray')
            if not ray or d not in self.truth or len(self.truth[d]) < 2:
                continue
            tr = self.truth[d]
            times = [t for t, _ in tr]
            i = bisect.bisect_left(times, tc)
            if i == 0 or i >= len(times):
                continue
            t0, p0 = tr[i - 1]
            t1, p1 = tr[i]
            pt = (1 - (tc - t0) / (t1 - t0)) * p0 + ((tc - t0) / (t1 - t0)) * p1
            mk = pt + np.array([0, 0, float(ray['lift_m'])])
            rel = mk - np.array(ray['o'])
            rho = float(np.linalg.norm(rel))
            lat = float(np.linalg.norm(np.cross(rel / rho, np.array(ray['d']))) * rho)
            self.det[d].append((tc, float(ray['range_m']) - rho, lat, float(ray['sigma_range_m']),
                                float(ray['sigma_ang']) * rho, float(x.get('side_px', 0.0)), float(pt[2])))

    def flush(self, d):
        tr = self.truth[d]
        if len(tr) < 2:
            return
        times = [t for t, _ in tr]
        while self.pending[d] and self.pending[d][0][0] <= times[-1]:
            t, pos, sig, st = self.pending[d].popleft()
            i = bisect.bisect_left(times, t)
            if i == 0:
                continue
            t0, p0 = tr[i - 1]
            t1, p1 = tr[i]
            w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
            pt = (1 - w) * p0 + w * p1
            self.rows.append((t, d, *(pos - pt), *sig, pt[2], st))


def summarize(rows, label, extra):
    A = [r for r in rows if r[8] > 0.05]
    if not A:
        return {'label': label, 'error': 'no airborne samples'}
    E = np.array([r[2:5] for r in A])
    S = np.maximum(np.array([r[5:8] for r in A]), 1e-6)
    out = {'label': label, 'samples': len(A)}
    for k, a in enumerate('xyz'):
        e, s = E[:, k], S[:, k]
        out[a] = {'rms_cm': float(100 * np.sqrt(np.mean(e ** 2))), 'bias_cm': float(100 * np.mean(e)),
                  'p95_cm': float(100 * np.percentile(np.abs(e), 95)), 'max_cm': float(100 * np.max(np.abs(e))),
                  'sigma_cm': float(100 * np.mean(s)), 'nees': float(np.mean((e / s) ** 2))}
    out['rms3d_cm'] = float(100 * np.sqrt(np.mean(np.sum(E ** 2, axis=1))))
    out["frac_tracking"] = float(np.mean([r[9] == "TRACKING" for r in A]))
    out.update(extra)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', type=int, default=4)
    ap.add_argument('--label', default='')
    ap.add_argument('--out', default='')
    ap.add_argument('--seconds', type=float, default=0.0, help='0 = until Ctrl-C')
    ap.add_argument('--csv', default='')
    ap.add_argument('--record', default='', help='write raw detections / baro / telemetry / truth (jsonl) for offline replay')
    a = ap.parse_args()
    rclpy.init()
    node = Probe(a.drones, a.label, a.record)
    t0 = time.time()
    try:
        while rclpy.ok() and (a.seconds <= 0 or time.time() - t0 < a.seconds):
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    ms = [x for v in node.ms.values() for x in v]
    res = summarize(node.rows, a.label, {'filter_ms_mean': float(np.mean(ms)) if ms else None,
                                         'filter_ms_p95': float(np.percentile(ms, 95)) if ms else None})
    det = {}
    for d, v in node.det.items():
        arr = np.array(v)
        arr = arr[arr[:, 6] > 0.05]
        if len(arr):
            det[d] = {'n': len(arr), 'range_err_mean_cm': float(100 * arr[:, 1].mean()), 'range_err_std_cm': float(100 * arr[:, 1].std()),
                      'range_sigma_mean_cm': float(100 * arr[:, 3].mean()), 'lateral_rms_cm': float(100 * np.sqrt((arr[:, 2] ** 2).mean() / 2)),
                      'lateral_sigma_mean_cm': float(100 * arr[:, 4].mean()), 'side_px_mean': float(arr[:, 5].mean())}
    res['detections_vs_truth'] = det
    ps = node.perc_status
    res['perception'] = {k: ps.get(k) for k in ('mode', 'frames', 'detections', 'processing_ms_mean', 'processing_ms_max',
                                                'capture_to_detection_ms_mean', 'capture_to_detection_ms_p95', 'rejected')}
    print(json.dumps(res, indent=1))
    if a.out:
        json.dump(res, open(a.out, 'w'), indent=1)
    if a.csv:
        with open(a.csv, 'w') as f:
            f.write('t,drone,ex,ey,ez,sx,sy,sz,z_true,status\n')
            for r in node.rows:
                f.write(','.join(str(x) for x in r) + '\n')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
