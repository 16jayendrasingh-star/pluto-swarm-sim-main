"""Run the previous five finalists through the merged ROS 2 simulation."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

PROFILES = [('inner-thrust','hybrid-warmup'), ('inner-thrust','kalman'),
            ('none','hybrid-warmup'), ('none','kalman'), ('full','hybrid-warmup')]


def run(index, dob, filter_type, root, native=False):
    out = root / ('native' if native else f'{index:02d}-{dob}-{filter_type}')
    if (out/'result.json').exists():
        return json.loads((out/'result.json').read_text())
    out.mkdir(parents=True, exist_ok=False)
    command = ['ros2','launch','swarm_integration','v4_mission.launch.py',
               'drones:=6','task:=circle','wave_seconds:=20.0','seed:=101','gui:=false',
               'max_seconds:=150.0','physics_engine:=pybullet', 'real_time_factor:=0.25',
               'compute_deadline_s:=0.08',
               f'controller_profile:={"native" if native else "baseline_pid"}',
               f'dob_mode:={dob}', f'filter_type:={"native" if native else filter_type}',
               'wave_period_s:=2.0','circle_radius_m:=0.6','wave_amplitude_m:=0.2',
               'orbit_period_s:=9.666438934',f'log_dir:={out}']
    (out/'command.json').write_text(json.dumps(command,indent=2))
    start = time.monotonic()
    environment = {**os.environ,'ROS_DOMAIN_ID':str(90+index),'PYTHONUNBUFFERED':'1',
                   'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'}
    reason = 'wall_timeout'
    with (out/'console.log').open('w') as log:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                 env=environment, start_new_session=True)
        try:
            while time.monotonic()-start < 900:
                if (out/'mission_v4_n6_report.json').exists():
                    time.sleep(5)  # let final metrics and logger see the terminal phase
                    reason = 'mission_ended'
                    break
                if child.poll() is not None:
                    reason = 'launch_exited'
                    break
                time.sleep(2)
        finally:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
    metrics = json.loads((out/'aligned_metrics.json').read_text()) if (out/'aligned_metrics.json').exists() else {}
    report = json.loads((out/'mission_v4_n6_report.json').read_text()) if (out/'mission_v4_n6_report.json').exists() else {}
    result = dict(profile=index, dob=dob, filter=filter_type, output=str(out),
                  outcome=report.get('outcome',reason), stop_reason=report.get('stop_reason'),
                  elapsed_s=round(time.monotonic()-start,1),
                  tracking_rms_cm=metrics.get('wave_tracking_rms_cm'),
                  visual_rms_cm=metrics.get('wave_estimate_rms_cm'),
                  minimum_separation_m=metrics.get('minimum_true_separation_m'),
                  wave_tracking_samples=metrics.get('wave_tracking_samples',0),
                  wave_visual_samples=metrics.get('wave_estimate_samples',0))
    (out/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result),flush=True)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--limit',type=int,default=5)
    parser.add_argument('--native',action='store_true')
    parser.add_argument('--workers',type=int,default=1)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    rows=[]
    if args.native:
        rows.append(run(0,'none','native',args.out,native=True))
    else:
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            jobs = [pool.submit(run,index,dob,filter_type,args.out)
                    for index,(dob,filter_type) in enumerate(PROFILES[:args.limit],1)]
            for job in as_completed(jobs):
                rows.append(job.result())
    for row in rows:
        row.pop('rank', None)
        folder = Path(row['output'])
        report_path = folder/'mission_v4_n6_report.json'
        report = json.loads(report_path.read_text()) if report_path.exists() else {}
        row['mission_outcome'] = report.get('outcome', row['outcome'])
        row['hard_landings'] = report.get('plant', {}).get('hard_landings', [])
        impacts = report.get('plant', {}).get('touchdown_impact_speeds_m_s', {})
        row['peak_impact_speed_m_s'] = max(impacts.values(), default=None)
        if row['hard_landings']:
            row['evaluation_status'] = 'HARD_LANDING'
        elif row['mission_outcome'] != 'COMPLETED':
            row['evaluation_status'] = 'INCOMPLETE_MISSION'
        elif row['tracking_rms_cm'] is None or row['visual_rms_cm'] is None:
            row['evaluation_status'] = 'MISSING_METRICS'
        elif row['wave_tracking_samples'] < 6000 or row['wave_visual_samples'] < 6000:
            row['evaluation_status'] = 'INCOMPLETE_WAVE'
        elif row['minimum_separation_m'] < .35:
            row['evaluation_status'] = 'SEPARATION_BREACH'
        else:
            row['evaluation_status'] = 'PASS'
        (folder/'result.json').write_text(json.dumps(row, indent=2)+'\n')
    complete=[r for r in rows if r['evaluation_status']=='PASS']
    complete.sort(key=lambda row:(row['tracking_rms_cm'],row['visual_rms_cm']))
    for rank,row in enumerate(complete,1):
        row['rank']=rank
    rows=complete+[r for r in rows if r not in complete]
    columns=['rank',*next(iter(rows)).keys()] if rows else []
    columns=list(dict.fromkeys(columns))
    with (args.out/'results.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=columns)
        writer.writeheader();writer.writerows(rows)


if __name__=='__main__':
    main()
