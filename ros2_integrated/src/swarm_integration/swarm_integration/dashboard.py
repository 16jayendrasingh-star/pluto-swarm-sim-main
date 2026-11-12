"""Offline, self-contained dashboard. Reads logger CSV; never used by control."""
import argparse
import csv
import json
import math
from pathlib import Path
import re


def build_dashboard(run_dir, output=None):
    run_dir = Path(run_dir).expanduser().resolve()
    with (run_dir / 'timeseries.csv').open(newline='') as stream:
        reader = csv.DictReader(stream)
        ids = sorted({m.group(1) for key in reader.fieldnames or []
                      if (m := re.fullmatch(r'(D\d+)_x', key))}, key=lambda d: int(d[1:]))
        if not ids:
            raise ValueError('No drone position columns found in timeseries.csv')
        rows = []
        for row in reader:
            clean = {}
            for key, value in row.items():
                if key in ('phase', 'ctrl_status'):
                    clean[key] = value
                elif key is not None:
                    try:
                        number = float(value)
                        clean[key] = number if math.isfinite(number) else None
                    except (TypeError, ValueError):
                        clean[key] = None
            if clean.get('t_s') is not None:
                rows.append(clean)
    if not rows:
        raise ValueError('No valid samples recorded yet')
    reports = sorted(run_dir.glob('mission_v4_n*_report.json'))
    report = json.loads(reports[0].read_text()) if reports else {}
    aligned_path = run_dir / 'aligned_metrics.json'
    aligned = json.loads(aligned_path.read_text()) if aligned_path.exists() else {}
    data = dict(name=run_dir.name, path=str(run_dir), ids=ids, rows=rows,
                outcome=report.get('outcome', 'Not recorded / run in progress'), aligned=aligned)
    assets = Path(__file__).with_name('dashboard_assets')
    template = (assets / 'dashboard.html').read_text()
    payload = json.dumps(data, allow_nan=False, separators=(',', ':')).replace('<', '\\u003c')
    document = template.replace('/*__PLOTLY__*/', (assets / 'plotly.min.js').read_text())
    document = document.replace('/*__DATA__*/null', payload)
    output = Path(output).expanduser().resolve() if output else run_dir / 'dashboard.html'
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_suffix('.html.tmp')
    temporary.write_text(document)
    temporary.replace(output)
    return output


def main():
    parser = argparse.ArgumentParser(description='Create an offline 3D trajectory and error dashboard from a ROS simulation run')
    parser.add_argument('run_dir', help='Folder containing timeseries.csv')
    parser.add_argument('--out', help='Output HTML path (default: RUN_DIR/dashboard.html)')
    args = parser.parse_args()
    print(build_dashboard(args.run_dir, args.out))


if __name__ == '__main__':
    main()
