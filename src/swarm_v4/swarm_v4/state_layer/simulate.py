"""Standalone no-hardware test bench: sub-10ms camera marker and delayed onboard altitude.

WHAT THIS FILE DOES:
  Standalone, hardware-free benchmark for the estimator: it generates a known true trajectory for N drones,
  produces delayed/noisy camera and barometer packets, runs the filter and reports accuracy and timing.

HOW IT WORKS:
  truth() is the ground-truth motion; run() queues synthetic packets by their ARRIVAL time (camera ~8 ms,
  baro ~300 ms late, optional dropouts), feeds them to SwarmEstimator at a fixed publish rate, and compares the
  output to truth (RMSE x/y/z/vz, baro-bias estimate, compute time, deadline misses, status counts).
"""

import argparse, heapq, json, math, random, time
import numpy as np
from .filter_core import SwarmEstimator, Packet, Config


# Ground-truth [x,y,z,vx,vy,vz] of drone i at time t.
def truth(i, t):
    phase = i * 0.35
    omega = 2 * math.pi / 4
    x = 0.45 * i + 0.09 * math.sin(0.8 * t + phase)
    y = 0.12 * math.cos(0.7 * t + phase)
    z = 1.25 + 0.20 * math.sin(omega * t + phase)
    return (
        x,
        y,
        z,
        0.072 * math.cos(0.8 * t + phase),
        -0.084 * math.sin(0.7 * t + phase),
        0.20 * omega * math.cos(omega * t + phase),
    )


# Run the synthetic estimator test and return accuracy / timing statistics.
def run(
    n=4,
    duration=8,
    seed=42,
    delay_baro_s=0.30,
    depth_dropout_start=-1,
    depth_dropout_end=-1,
    enable_cam2=False,
    publish_hz=100,
    baro_hz=25,
    camera_delay_s=0.008,
    baro_bias_true_m=0.08,
):
    random.seed(seed)
    cfg = Config()
    if enable_cam2:
        cfg.weights['cam2'] = 0.7
    swarm = SwarmEstimator(cfg)
    for i in range(n):
        swarm.register(f"D{i+1}")
    queue = []
    order = 0
    t = 0.0
    while t < duration:
        for i in range(n):
            d = f'D{i+1}'
            x, y, z, *_ = truth(i, t)
            for channel, delay, std in [
                ('xy', camera_delay_s, (0.018, 0.018, 0.04)),
                ('cam1', camera_delay_s, (0.03, 0.03, 0.035)),
            ]:
                if channel == 'cam1' and depth_dropout_start <= t < depth_dropout_end:
                    continue
                if channel == 'xy' and depth_dropout_start <= t < depth_dropout_end:
                    continue
                jitter = max(-0.004, random.gauss(0, 0.001))
                at = t + delay + jitter
                p = Packet(
                    channel,
                    t,
                    at,
                    (x + random.gauss(0, std[0]), y + random.gauss(0, std[1]), z + random.gauss(0, std[2])),
                    std,
                    seq=order,
                    marker_type="aruco" if channel == "cam1" else "",
                )
                heapq.heappush(queue, (at, order, d, p))
                order += 1
            if enable_cam2 and not (depth_dropout_start <= t < depth_dropout_end):
                at = t + camera_delay_s + 0.001 + max(-0.002, random.gauss(0, 0.001))
                p = Packet(
                    'cam2', t, at, (math.nan, math.nan, z + random.gauss(0, 0.045)), (0.05, 0.05, 0.045), seq=order
                )
                heapq.heappush(queue, (at, order, d, p))
                order += 1
        t += 1 / 30
    # Independent barometer sampling clock, not gated by camera frame times.
    for tb in np.arange(0, duration, 1.0 / baro_hz):
        for i in range(n):
            d = f'D{i+1}'
            z = truth(i, float(tb))[2]
            at = float(tb) + delay_baro_s + max(-0.006, random.gauss(0, 0.002))
            p = Packet(
                'baro',
                float(tb),
                at,
                (math.nan, math.nan, z + baro_bias_true_m + random.gauss(0, 0.09)),
                (0.09, 0.09, 0.09),
                seq=order,
            )
            heapq.heappush(queue, (at, order, d, p))
            order += 1
    outputs = []
    status_counts = {status: 0 for status in ("TRACKING", "PREDICTED", "DEGRADED", "LOST")}
    per_call_ms = []
    per_batch_ms = []
    # Bounded 100 Hz publication; newly arrived packets added to matching estimators.
    start = time.perf_counter()
    interval = 1.0 / publish_hz
    for tick in np.arange(0, duration + interval, interval):
        batch_started = time.perf_counter()
        while queue and queue[0][0] <= tick:
            at, _, d, p = heapq.heappop(queue)
            swarm.add(d, p, float(tick))
        for i in range(n):
            d = f'D{i+1}'
            call_started = time.perf_counter()
            estimate = swarm.drones[d].estimate(float(tick))
            per_call_ms.append((time.perf_counter() - call_started) * 1000)
            status_counts[estimate.status] += 1
            if 0.8 < tick < duration - 0.31 and estimate.status != 'LOST':
                gt = truth(i, tick)
                outputs.append(
                    (estimate.x[0] - gt[0], estimate.x[1] - gt[1], estimate.x[2] - gt[2], estimate.x[5] - gt[5])
                )
        per_batch_ms.append((time.perf_counter() - batch_started) * 1000)
    compute_elapsed = time.perf_counter() - start
    arr = np.array(outputs)
    return {
        'drones': n,
        'duration_s': duration,
        'accepted_state_samples': len(outputs),
        'rmse_x_m': round(float(np.sqrt(np.mean(arr[:, 0] ** 2))), 4) if len(arr) else None,
        'rmse_y_m': round(float(np.sqrt(np.mean(arr[:, 1] ** 2))), 4) if len(arr) else None,
        'rmse_z_m': round(float(np.sqrt(np.mean(arr[:, 2] ** 2))), 4) if len(arr) else None,
        'rmse_vz_mps': round(float(np.sqrt(np.mean(arr[:, 3] ** 2))), 4) if len(arr) else None,
        'sim_wall_s': round(compute_elapsed, 3),
        'camera_assumed_delay_ms': camera_delay_s * 1000,
        'baro_assumed_delay_ms': delay_baro_s * 1000,
        'baro_true_bias_m': baro_bias_true_m,
        'baro_bias_estimates_m': {d: round(est.estimate(duration).baro_bias_m, 4) for d, est in swarm.drones.items()},
        'state_call_p95_ms': round(float(np.percentile(per_call_ms, 95)), 3),
        'batch_10ms_deadline_miss_fraction': round(sum(x > 10 for x in per_batch_ms) / len(per_batch_ms), 3),
        'batch_deadline_ms': round(1000 / publish_hz, 2),
        'batch_deadline_miss_fraction': round(sum(x > 1000 / publish_hz for x in per_batch_ms) / len(per_batch_ms), 3),
        'batch_p95_ms': round(float(np.percentile(per_batch_ms, 95)), 3),
        'status_counts': status_counts,
        'statuses': {d: est.estimate(duration).status for d, est in swarm.drones.items()},
        'rejections': {d: dict(est.rejected) for d, est in swarm.drones.items()},
    }


# Command-line wrapper around run().
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drones', type=int, default=4)
    ap.add_argument('--duration', type=float, default=8)
    ap.add_argument('--baro-delay-ms', type=float, default=300)
    ap.add_argument('--camera-delay-ms', type=float, default=8)
    ap.add_argument('--baro-bias-m', type=float, default=0.08)
    ap.add_argument('--baro-hz', type=float, default=25)
    ap.add_argument('--dropout-start', type=float, default=-1)
    ap.add_argument('--dropout-end', type=float, default=-1)
    ap.add_argument('--enable-cam2', action='store_true')
    ap.add_argument('--publish-hz', type=float, default=100)
    args = ap.parse_args()
    print(
        json.dumps(
            run(
                args.drones,
                args.duration,
                delay_baro_s=args.baro_delay_ms / 1000,
                depth_dropout_start=args.dropout_start,
                depth_dropout_end=args.dropout_end,
                enable_cam2=args.enable_cam2,
                publish_hz=args.publish_hz,
                baro_hz=args.baro_hz,
                camera_delay_s=args.camera_delay_ms / 1000,
                baro_bias_true_m=args.baro_bias_m,
            ),
            indent=2,
        )
    )


if __name__ == '__main__':
    main()
