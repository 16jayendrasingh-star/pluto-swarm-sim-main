"""Timing statistics for the camera-to-JSON path; not motion-to-photon timing."""
import json
import math
from pathlib import Path
import time
import numpy as np


def frame_age_ms(timestamp_ms, domain, now_unix_s):
    # Hardware-clock values cannot be subtracted from host Unix timestamps.
    if domain not in ('timestamp_domain.global_time', 'timestamp_domain.system_time'):
        return None
    age = now_unix_s * 1000 - timestamp_ms
    return round(age, 3) if math.isfinite(age) and age >= 0 else None


def statistics(values):
    values = [v for v in values if v is not None and math.isfinite(v)]
    if not values:
        return {'count': 0, 'mean': None, 'p50': None, 'p95': None, 'max': None}
    return {'count': len(values), 'mean': round(float(np.mean(values)), 3),
            'p50': round(float(np.percentile(values, 50)), 3),
            'p95': round(float(np.percentile(values, 95)), 3),
            'max': round(float(max(values)), 3)}


class LatencyProbe:
    def __init__(self, seconds, warmup, report_path):
        self.seconds, self.warmup = seconds, warmup
        self.report_path = Path(report_path)
        self.started = None
        self.ended = None
        self.samples = []
        self.capture_config = None

    def start(self):
        self.started = time.perf_counter()

    def done(self):
        return self.started is not None and time.perf_counter()-self.started >= self.warmup+self.seconds

    def finish(self):
        self.ended = time.perf_counter()

    def add(self, record, received_perf, publish_ms=None, file_written=False):
        self.capture_config = record.get('capture_config', self.capture_config)
        if self.started is None or received_perf < self.started+self.warmup:
            return
        self.samples.append({'elapsed_s': received_perf-self.started-self.warmup,
                             'frame_number': record['depth_frame_number'],
                             'visible_markers': len(record['markers']),
                             'valid_markers': sum(m['valid'] for m in record['markers']),
                             'published': publish_ms is not None,
                             'file_written': file_written,
                             'json_publish_call_ms': publish_ms,
                             **record['latency_ms']})

    def save(self, run_status):
        end = self.ended if self.ended is not None else time.perf_counter()
        duration = max(0, end-self.started-self.warmup) if self.started is not None else 0
        valid = [s for s in self.samples if s['valid_markers'] > 0]
        published = [s for s in self.samples if s['published']]
        written = [s for s in self.samples if s['file_written']]
        gaps = [(b['elapsed_s']-a['elapsed_s'])*1000 for a,b in zip(written, written[1:])]
        fields = ('processing_ms', 'marker_detection_ms', 'aruco_detection_ms', 'whycode_detection_ms', 'depth_mapping_ms',
                  'depth_age_at_json_ready_ms', 'color_age_at_json_ready_ms', 'json_publish_call_ms',
                  'controller_callback_ms')
        def summary(rows):
            return {key: statistics([s.get(key) for s in rows]) for key in fields}
        report = {'run_status': run_status, 'requested_seconds': self.seconds,
                  'capture_config': self.capture_config,
                  'warmup_seconds_excluded': self.warmup, 'observed_seconds': round(duration, 3),
                  'processed_frames': len(self.samples), 'frames_with_valid_marker_position': len(valid),
                  'representative_marker_test': bool(valid),
                  'valid_marker_frame_fraction': round(len(valid)/len(self.samples), 4) if self.samples else None,
                  'processing_fps': round(len(self.samples)/duration, 2) if duration else 0,
                  'json_calls_per_second': round(len(published)/duration, 2) if duration else 0,
                  'successful_file_updates_per_second': round(len(written)/duration, 2) if duration else 0,
                  'all_frames_ms': summary(self.samples), 'valid_marker_frames_ms': summary(valid),
                  'file_update_interval_ms': statistics(gaps),
                  'notes': ['Processing starts when wait_for_frames returns and ends before JSON publication.',
                            'Frame ages are estimates from host-correlated SDK timestamps, not optical ground truth.',
                            'Frame ages are null for hardware-clock or future timestamps; nulls are excluded from statistics.',
                            'JSON publish time includes serialization, stdout and latest-file replacement, but not a downstream reader.',
                            'In direct mode, age-at-JSON-ready fields mean age just before callback; no JSON is emitted. Callback time includes receiver work.',
                            'Update interval is cadence, not sensor latency. No ROS or drone-response delay is measured.',
                            'Compare the valid-marker subset; a no-marker run does not test marker depth-mapping cost.']}
        self.report_path.parent.mkdir(parents=True, exist_ok=True)
        self.report_path.write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
        samples_path = self.report_path.with_name(self.report_path.stem+'_samples.jsonl')
        samples_path.write_text(''.join(json.dumps(s, allow_nan=False)+'\n' for s in self.samples), encoding='utf-8')
        return report
