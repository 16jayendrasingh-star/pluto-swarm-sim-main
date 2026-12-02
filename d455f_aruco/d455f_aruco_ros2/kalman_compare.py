"""Paired raw/Kalman trials for one ArUco ID in the live tracker."""
import csv
from dataclasses import dataclass, field
from datetime import datetime
import json
import sys
from threading import Lock

import cv2
import numpy as np

from latency_metrics import frame_age_ms, statistics


CHANNELS = ('x', 'y', 'z', 'depth')
VALUE_FIELDS = tuple(f'{kind}_{channel}_m' for channel in CHANNELS
                     for kind in ('raw', 'kalman'))
TIMING_FIELDS = ('raw_ready_ms', 'kalman_ready_ms', 'kalman_extra_ms',
                 'rgb_raw_age_ms', 'rgb_kalman_age_ms',
                 'depth_raw_age_ms', 'depth_kalman_age_ms')
CSV_FIELDS = ('frame', 'capture_s', 'trial_s', 'generation', 'profile_fps', 'world_valid',
              'calibration', 'xyz_state', 'xyz_reason', 'depth_state', 'depth_detail',
              *VALUE_FIELDS, *TIMING_FIELDS)


def result_times(capture_s, capture_unix_s, raw_ready_s, kalman_ready_s,
                 rgb_clock, depth_clock, *, raw_xyz, raw_depth, paired_xyz, paired_depth):
    """Measure when the shared raw and filtered results are available on the host."""
    raw_ms = (raw_ready_s - capture_s)*1000
    kalman_ms = (kalman_ready_s - capture_s)*1000
    raw_unix = capture_unix_s + raw_ms/1000
    kalman_unix = capture_unix_s + kalman_ms/1000
    paired = paired_xyz or paired_depth
    return dict(raw_ready_ms=raw_ms if raw_xyz or raw_depth else None,
                kalman_ready_ms=kalman_ms if paired else None,
                kalman_extra_ms=(kalman_ready_s - raw_ready_s)*1000 if paired else None,
                rgb_raw_age_ms=frame_age_ms(*rgb_clock, raw_unix) if raw_xyz else None,
                rgb_kalman_age_ms=frame_age_ms(*rgb_clock, kalman_unix) if paired_xyz else None,
                depth_raw_age_ms=frame_age_ms(*depth_clock, raw_unix) if raw_depth else None,
                depth_kalman_age_ms=frame_age_ms(*depth_clock, kalman_unix) if paired_depth else None)


def midpoint_crossing(t, signal, midpoint, direction, earliest, max_gap):
    """Find a crossing sustained for three samples without a large frame gap."""
    distance = direction * (signal - midpoint)
    for i in range(1, len(t)-2):
        if (t[i] >= earliest and distance[i-1] < 0 and np.all(distance[i:i+3] >= 0)
                and np.max(np.diff(t[i-1:i+3])) <= max_gap):
            fraction = -distance[i-1] / (distance[i]-distance[i-1])
            return float(t[i-1] + fraction*(t[i]-t[i-1]))
    return None


def step_delay(t, raw, filtered, seconds, fps):
    early, late = t <= .2*seconds, t >= .8*seconds
    if early.sum() < 3 or late.sum() < 3:
        return None
    first, last = float(np.median(raw[early])), float(np.median(raw[late]))
    step = last - first
    endpoint_noise = max(np.std(raw[early]), np.std(raw[late]))
    if abs(step) < max(.03, 6*endpoint_noise):
        return None
    midpoint = (first+last)/2
    direction = np.sign(step)
    raw_cross = midpoint_crossing(t, raw, midpoint, direction, .2*seconds, 3/fps)
    kalman_cross = midpoint_crossing(t, filtered, midpoint, direction, .2*seconds, 3/fps)
    if raw_cross is None or kalman_cross is None:
        return None
    return dict(step_m=step, raw_crossing_ms=raw_cross*1000,
                kalman_crossing_ms=kalman_cross*1000,
                kalman_minus_raw_ms=(kalman_cross-raw_cross)*1000)


def summarize_trial(rows, mode, seconds, truth):
    channels = {}
    for channel, reference in zip(CHANNELS, truth):
        raw_key, kalman_key = f'raw_{channel}_m', f'kalman_{channel}_m'
        paired = [row for row in rows if row[raw_key] is not None and row[kalman_key] is not None]
        values = np.array([(row[raw_key], row[kalman_key]) for row in paired])
        result = dict(raw_samples=sum(row[raw_key] is not None for row in rows),
                      paired_samples=len(paired))
        if mode == 'stationary' and len(paired) >= 2:
            for kind, series in zip(('raw', 'kalman'), values.T):
                stats = dict(mean_m=float(np.mean(series)),
                             jitter_std_mm=float(np.std(series, ddof=1)*1000))
                if reference is not None:
                    errors = (series-reference)*1000
                    stats.update(bias_mm=float(np.mean(errors)),
                                 rmse_mm=float(np.sqrt(np.mean(errors**2))))
                result[kind] = stats
        if mode == 'step' and paired:
            t = np.array([row['trial_s'] for row in paired])
            result['step'] = step_delay(t, values[:,0], values[:,1], seconds,
                                        paired[0]['profile_fps'])
        channels[channel] = result
    any_pairs = [row for row in rows if row['kalman_ready_ms'] is not None]
    timing = {key: statistics([row[key] for row in any_pairs]) for key in TIMING_FIELDS[:3]}
    for prefix, channel in (('rgb', 'x'), ('depth', 'depth')):
        pairs = [row for row in any_pairs if row[f'kalman_{channel}_m'] is not None]
        for kind in ('raw', 'kalman'):
            key = f'{prefix}_{kind}_age_ms'
            timing[key] = statistics([row[key] for row in pairs])
    return dict(channels=channels, timing_ms=timing, frames=len(rows), frames_with_pairs=len(any_pairs))


@dataclass
class Trial:
    mode: str
    start_s: float
    end_s: float
    rows: list = field(default_factory=list)
    interrupted: bool = False


class KalmanComparison:
    extra_fields = ()

    def __init__(self, args):
        self.args = args
        self.marker_id = args.compare_id
        self.depth_key = ('center_depth_m' if args.compare_depth_source == 'center'
                          else 'corner_avg_depth_m')
        self.depth_label = ('Center depth' if args.compare_depth_source == 'center'
                            else '4-probe depth avg')
        self.lock = Lock()
        self.trial = None
        self.summary_lines = []

    def start(self, mode, now):
        with self.lock:
            if self.trial is not None:
                return
            # Let the rig and filter settle after the user starts the static trial.
            start = now + (1. if mode == 'stationary' else 0.)
            self.trial = Trial(mode, start, start+self.args.compare_seconds)
        self.summary_lines = []
        action = 'Keep the marker still.' if mode == 'stationary' else 'Hold the starting position.'
        print(f'{mode.title()} comparison started. {action}', flush=True)

    def record(self, sample):
        with self.lock:
            trial = self.trial
            if trial is None or trial.interrupted or not trial.start_s <= sample['capture_s'] < trial.end_s:
                return
            if trial.rows and sample['generation'] != trial.rows[0]['generation']:
                trial.interrupted = True
                return
            trial.rows.append(dict(sample, trial_s=sample['capture_s']-trial.start_s))

    def finish(self, now, *, exiting=False):
        with self.lock:
            trial = self.trial
            if trial is None:
                return
            if not (exiting or trial.interrupted or now >= trial.end_s+self.args.stale_seconds):
                return
            self.trial = None
        status = ('camera_reconnected' if trial.interrupted else
                  'partial' if now < trial.end_s else 'complete')
        self.save_trial(trial, status)

    def save_trial(self, trial, status):
        truth = tuple(self.args.truth_xyz or (None, None, None)) + (self.args.truth_depth,)
        report = summarize_trial(trial.rows, trial.mode, self.args.compare_seconds, truth)
        report.update(mode=trial.mode, status=status, marker_id=self.marker_id,
                      seconds=self.args.compare_seconds, depth_source=self.args.compare_depth_source,
                      depth_kalman_sigma_m=self.args.compare_depth_sigma,
                      marker_size_m=self.args.marker_sizes[self.args.ids.index(self.marker_id)],
                      truth_m=dict(zip(CHANNELS, truth)))
        report.update(self.additional_metrics(trial, truth))
        stem = self.args.log_dir / f'kalman_id{self.marker_id}_{trial.mode}_{datetime.now():%Y%m%d_%H%M%S_%f}'
        csv_path, json_path = stem.with_suffix('.csv'), stem.with_suffix('.json')
        try:
            with csv_path.open('w', newline='', encoding='utf-8') as handle:
                writer = csv.DictWriter(handle, fieldnames=(*CSV_FIELDS, *self.extra_fields))
                writer.writeheader()
                writer.writerows(trial.rows)
            json_path.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
        except OSError as exc:
            print(f'Could not save comparison: {exc}', file=sys.stderr, flush=True)
        else:
            print(f'Comparison CSV: {csv_path}\nComparison summary: {json_path}', flush=True)
            self.save_graphs(stem, trial)
        self.summary_lines = self.describe(report)
        print('\n'.join(self.summary_lines), flush=True)

    def additional_metrics(self, trial, truth):
        return {}

    def save_graphs(self, stem, trial):
        pass

    @staticmethod
    def describe(report):
        results = report['channels']
        n = report['frames']
        lines = [f"{report['mode'].title()} {report['status']} | Paired XYZ {results['x']['paired_samples']}/{n}"
                 f" | Depth {results['depth']['paired_samples']}/{n}"]
        if report['mode'] == 'stationary':
            jitter, accuracy = [], []
            for key, result in results.items():
                if 'raw' not in result:
                    continue
                raw, kalman = result['raw'], result['kalman']
                jitter.append(f"{key} {raw['jitter_std_mm']:.1f}/{kalman['jitter_std_mm']:.1f}")
                if 'rmse_mm' in raw:
                    accuracy.append(f"{key} {raw['rmse_mm']:.1f}/{kalman['rmse_mm']:.1f}")
            lines.append('Jitter mm raw/KF: ' + (' | '.join(jitter) or 'no paired samples'))
            if accuracy:
                lines.append('RMSE mm raw/KF: ' + ' | '.join(accuracy))
        else:
            delays = [f"{key} {result['step']['kalman_minus_raw_ms']:+.1f}"
                      for key,result in results.items() if result.get('step')]
            lines.append('KF step delay ms: ' + (' | '.join(delays) or 'no clear step measured'))
        timing = report['timing_ms']
        raw_p95, kalman_p95 = timing['raw_ready_ms']['p95'], timing['kalman_ready_ms']['p95']
        if raw_p95 is not None and kalman_p95 is not None:
            extra = timing['kalman_extra_ms']['p95']
            lines.append(f"Host ready p95 raw/KF: {raw_p95:.2f}/{kalman_p95:.2f} ms | KF +{extra:.2f} ms")
        return lines

    def prompt(self, now):
        with self.lock:
            trial = self.trial
        if trial is None:
            return 'S: stationary trial | M: move once | Q: quit'
        if now < trial.start_s:
            return 'Stationary trial warming up | Keep still'
        remaining = max(0., trial.end_s-now)
        if trial.mode == 'stationary':
            action = 'Keep still'
        elif remaining > .8*self.args.compare_seconds:
            action = 'Hold the starting position'
        elif remaining > .2*self.args.compare_seconds:
            action = 'Move once, then hold the end position'
        else:
            action = 'Hold the end position'
        return f'{trial.mode.title()} {remaining:.1f}s | {action}'

    def panel(self, image, event, health, fps, now):
        if image is None:
            image = np.zeros((480,640,3),np.uint8)
        sample = event.get('kalman_comparison', {}) if event else {}
        state = event['calibration'] if event else 'NO FRESH FRAME'
        floor = event.get('floor') if event else None
        height = f"{floor['height_m']:.2f} m" if floor else '--'
        depth_ok = sample.get('raw_depth_m') is not None
        depth_detail = 'confirmed' if depth_ok else sample.get('depth_detail') or 'unavailable'
        if not depth_ok and depth_detail == 'depth confirmed':
            depth_detail = 'selected probe missing'
        lines = [(f'ID {self.marker_id} | {health} | {fps:.1f} processed FPS', '', ''),
                 (f'{state} | floor {height} | XYZ {sample.get("xyz_state", "--")}', '', ''),
                 (f'{self.depth_label}: {depth_detail}', '', ''),
                 ('Same frame', 'RAW', 'KALMAN')]
        for key, label in zip(CHANNELS, ('Floor X (m)', 'Floor Y (m)', 'Floor Z (m)', self.depth_label+' (m)')):
            lines.append((label, *self.pair_text(sample, f'raw_{key}_m', f'kalman_{key}_m', 4)))
        lines.extend([
            ('Host ready (ms)', *self.pair_text(sample, 'raw_ready_ms', 'kalman_ready_ms', 2)),
            ('SDK depth age (ms)', *self.pair_text(sample, 'depth_raw_age_ms', 'depth_kalman_age_ms', 2)),
            (self.prompt(now), '', ''),
            *((line, '', '') for line in self.summary_lines),
        ])
        footer = np.zeros((368,image.shape[1],3),np.uint8)
        for i, row in enumerate(lines):
            for x, text, color in zip((8,238,412), row, ((230,230,230),(230,210,110),(130,235,145))):
                if text:
                    cv2.putText(footer,text,(x,19+i*22),cv2.FONT_HERSHEY_SIMPLEX,.46,color,1)
        return np.vstack((image,footer))

    @staticmethod
    def pair_text(sample, raw_key, kalman_key, precision):
        return tuple('--' if sample.get(key) is None else f'{sample[key]:.{precision}f}'
                     for key in (raw_key, kalman_key))
