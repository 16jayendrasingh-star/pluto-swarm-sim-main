"""Asynchronous CSV, JSON, and SVG exports for paired localization trials."""
from concurrent.futures import ThreadPoolExecutor
import math
import sys
from xml.sax.saxutils import escape

import numpy as np

from kalman_compare import KalmanComparison
from latency_metrics import statistics


AXES = 'xyz'


class DronePoseComparison(KalmanComparison):
    extra_fields = ('observed','predicted','observation_age_s','prediction_sigma_m',
                    'camera_frame_gap','mailbox_drops',
                    *(f'predicted_{axis}_m' for axis in AXES),
                    *(f'{kind}_v{axis}_m_s' for kind in ('raw','kalman') for axis in AXES))

    def __init__(self, args):
        super().__init__(args)
        self.worker = ThreadPoolExecutor(max_workers=1,thread_name_prefix='aruco-report')

    def save_trial(self, trial, status):
        self.worker.submit(self.export,trial,status)

    def export(self, trial, status):
        try:
            super().save_trial(trial,status)
        except Exception as exc:
            print(f'Comparison report failed: {exc}',file=sys.stderr,flush=True)

    def close(self):
        self.worker.shutdown()

    def additional_metrics(self, trial, truth):
        losses = 0
        recovery = []
        lost_at = None
        previous = None
        for row in trial.rows:
            if row['observed']:
                if lost_at is not None:
                    recovery.append((row['trial_s']-lost_at)*1000)
                    lost_at = None
            elif previous is not None and previous['observed']:
                losses += 1
                lost_at = row['trial_s']
            dt = row['capture_s']-previous['capture_s'] if previous is not None else 0.
            for axis in AXES:
                current = row[f'raw_{axis}_m']
                before = previous[f'raw_{axis}_m'] if previous is not None else None
                contiguous = (previous is not None and row['observed'] and previous['observed']
                              and 0 < dt <= 3/row['profile_fps'])
                row[f'raw_v{axis}_m_s'] = ((current-before)/dt
                                          if contiguous and current is not None and before is not None else None)
            previous = row
        depth = np.array([row['raw_depth_m'] for row in trial.rows if row['raw_depth_m'] is not None])
        depth_report = {'samples':len(depth), 'temporally_filtered':False}
        if trial.mode == 'stationary' and len(depth):
            depth_report['mean_m'] = float(np.mean(depth))
            if len(depth) >= 2:
                depth_report['jitter_std_mm'] = float(np.std(depth,ddof=1)*1000)
            if truth[3] is not None:
                depth_report['rmse_mm'] = float(np.sqrt(np.mean((depth-truth[3])**2))*1000)
        camera_gaps = sum(row['camera_frame_gap'] for row in trial.rows)
        mailbox = trial.rows[-1]['mailbox_drops']-trial.rows[0]['mailbox_drops'] if trial.rows else 0
        return dict(tracking_dropouts=losses, recovery_ms=statistics(recovery),
                    last_dropout_unrecovered=lost_at is not None,
                    camera_frame_gaps=camera_gaps, mailbox_overwrites=mailbox,
                    predicted_frames=sum(row['predicted'] for row in trial.rows),
                    prediction_sigma_m=statistics([row['prediction_sigma_m'] for row in trial.rows]),
                    measured_depth=depth_report)

    def save_graphs(self, stem, trial):
        if not trial.rows:
            return
        traces = [(f'{axis.upper()} position (m)', (f'raw_{axis}_m',f'kalman_{axis}_m',f'predicted_{axis}_m'))
                  for axis in AXES]
        traces += [(f'V{axis} (m/s)',(f'raw_v{axis}_m_s',f'kalman_v{axis}_m_s')) for axis in AXES]
        traces += [('Measured depth (m)',('raw_depth_m',)),
                   ('Host result ready (ms)',('raw_ready_ms','kalman_ready_ms')),
                   ('Prediction sigma (m)',('prediction_sigma_m',))]
        path = stem.with_suffix('.svg')
        graph_svg(path,traces,trial.rows,self.args.compare_seconds,self.marker_id)
        print(f'Comparison plots: {path}',flush=True)

    @staticmethod
    def describe(report):
        lines = KalmanComparison.describe(report)
        depth = report['measured_depth']
        lines[0] = f"{report['mode'].title()} {report['status']} | XYZ pairs {report['channels']['x']['paired_samples']}/{report['frames']}"
        text = f"Measured depth: {depth['samples']} samples | dropouts {report['tracking_dropouts']}"
        if 'jitter_std_mm' in depth:
            text += f" | depth SD {depth['jitter_std_mm']:.1f} mm"
        lines.insert(1,text)
        return lines


def graph_svg(path, traces, rows, seconds, marker_id):
    """Write a standalone diagnostic plot, with gaps left blank."""
    width, height = 1170, 738
    colors = ('#e48122','#2372c8','#8a57be')
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="#ffffff"/>',
           '<g font-family="sans-serif" fill="#1b2531" font-size="12">',
           f'<text x="25" y="26" font-size="20">ArUco ID {marker_id} comparison</text>']
    for i,name in enumerate(('Raw measurement','Kalman estimate','Prediction')):
        svg.append(f'<text x="{25+i*158}" y="48" fill="{colors[i]}">{name}</text>')
    for i,(title,fields) in enumerate(traces):
        x, y = 69+(i%3)*390, 85+(i//3)*220
        w, h = 292, 146
        series = [[(row['trial_s'],row.get(field)) for row in rows] for field in fields]
        values = [value for values in series for _,value in values if value is not None and math.isfinite(value)]
        svg.append(f'<text x="{x}" y="{y-10}">{escape(title)}</text>')
        svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="#f8fafc" stroke="#c5ced8"/>')
        if not values:
            svg.append(f'<text x="{x+12}" y="{y+25}">No valid samples</text>')
            continue
        lower, upper = min(values),max(values)
        margin = max((upper-lower)*.07, .0001)
        lower,upper = lower-margin,upper+margin
        for fraction in (0.,.5,1.):
            yy = y+(1-fraction)*h
            xx = x+fraction*w
            svg.append(f'<text x="{x-5}" y="{yy+4:.1f}" text-anchor="end">{lower+fraction*(upper-lower):.4g}</text>')
            svg.append(f'<text x="{xx:.1f}" y="{y+h+17}" text-anchor="middle">{fraction*seconds:g} s</text>')
        gap = 3/rows[0]['profile_fps']
        for line_index, line in enumerate(series):
            last_t, commands = None, []
            for stamp,value in line:
                if value is None or not math.isfinite(value):
                    last_t = None
                    continue
                op = 'M' if last_t is None or stamp-last_t > gap else 'L'
                px,py = x+w*stamp/seconds, y+h*(upper-value)/(upper-lower)
                commands.append(f'{op}{px:.2f},{py:.2f}')
                if op == 'M':  # A single valid sample should also be visible.
                    commands.append(f'l.01,0')
                last_t = stamp
            data = ' '.join(commands)
            svg.append(f'<path d="{data}" fill="none" stroke="{colors[line_index]}" '
                       'stroke-width="1.5" stroke-linecap="round"/>')
    svg.append('</g></svg>')
    path.write_text('\n'.join(svg)+'\n',encoding='utf-8')
