"""Analyze TRUE capture/receive timestamps from synchronized-clock CSV logs.

CSV columns: stream,sample_stamp_s,arrival_stamp_s
For camera: sample_stamp_s = exposure/capture time, never estimator publish time.
For commands: separately log receipt/actuator response on the hardware side.
This script DOES NOT select safe control gains or automatically change loop rates.
"""

from __future__ import annotations
import argparse, csv, math
from collections import defaultdict
from statistics import median
import numpy as np


def analyze(path: str, outer_hz: float = 10.0, inner_hz: float = 50.0):
    rows = defaultdict(list)
    with open(path, encoding='utf-8-sig', newline='') as f:
        read = csv.DictReader(f)
        expected = {'stream', 'sample_stamp_s', 'arrival_stamp_s'}
        if read.fieldnames is None or not expected.issubset(read.fieldnames):
            raise ValueError('CSV must have stream,sample_stamp_s,arrival_stamp_s')
        for row in read:
            name = row['stream'].strip()
            t = float(row['sample_stamp_s'])
            recv = float(row['arrival_stamp_s'])
            if not name or not (math.isfinite(t) and math.isfinite(recv)):
                raise ValueError('Only finite numeric timestamps and nonempty stream names accepted')
            rows[name].append((t, recv))
    result = {}
    for stream, values in sorted(rows.items()):
        values.sort(key=lambda x: x[0])
        stamp = np.array([v[0] for v in values])
        recv = np.array([v[1] for v in values])
        periods = np.diff(np.unique(stamp))
        periods = periods[periods > 0]
        latency = recv - stamp
        if np.any(latency < -0.001):
            raise ValueError(f'{stream}: negative receive-minus-capture delay; clock alignment unverified')
        rec = {
            'records': len(values),
            'unique_samples': len(np.unique(stamp)),
            'median_capture_hz': round(float(1 / median(periods)), 2) if len(periods) else None,
            'sample_interval_p99_ms': round(float(np.percentile(periods, 99) * 1000), 2) if len(periods) else None,
            'capture_to_receive_p50_ms': round(float(np.percentile(latency, 50) * 1000), 2),
            'capture_to_receive_p95_ms': round(float(np.percentile(latency, 95) * 1000), 2),
            'capture_to_receive_p99_ms': round(float(np.percentile(latency, 99) * 1000), 2),
        }
        if len(periods):
            rec['fresh_samples_per_outer_period_approx'] = round(1 / median(periods) / outer_hz, 2)
            rec['inner_ticks_per_sample_approx'] = round(inner_hz * median(periods), 2)
        result[stream] = rec
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--csv', required=True, help='CSV with real sample and arrival times')
    p.add_argument('--outer-hz', type=float, default=10)
    p.add_argument('--inner-hz', type=float, default=50)
    args = p.parse_args()
    if args.outer_hz <= 0 or args.inner_hz < args.outer_hz:
        raise ValueError('Bad loop rates')
    import json

    print(json.dumps(analyze(args.csv, args.outer_hz, args.inner_hz), indent=2))
    print('Timing alone cannot validate safe gains, rate choice, or real collision avoidance.')


if __name__ == '__main__':
    main()
