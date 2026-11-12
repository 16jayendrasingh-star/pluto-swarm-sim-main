"""Reproducible ROS/PyBullet PID tuning with fixed plant, sensors and safety limits.

Run after sourcing ROS + workspace. JSON plan: [{name, gains, seed?, wave_seconds?}].
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time


def diagnostics(folder):
    with (folder/'timeseries.csv').open() as stream:
        rows = [r for r in csv.DictReader(stream) if r['phase']=='WAVE']
    radial=[]; tangent=[]; axis=[[],[],[]]
    from statistics import mean
    for r in rows:
        try:
            refs=[[float(r[f'D{i}_ref{a}']) for a in 'xyz'] for i in range(1,7)]
            truth=[[float(r[f'D{i}_{a}']) for a in 'xyz'] for i in range(1,7)]
            if not all(math.isfinite(v) for point in refs+truth for v in point):continue
            center=[mean(p[a] for p in refs) for a in range(2)]
            for p,q in zip(truth,refs):
                error=[p[a]-q[a] for a in range(3)]
                for a in range(3):axis[a].append(error[a])
                x,y=q[0]-center[0],q[1]-center[1];n=math.hypot(x,y)
                if n>.1:
                    radial.append((error[0]*x+error[1]*y)/n)
                    tangent.append((error[1]*x-error[0]*y)/n)
        except (ValueError,KeyError):continue
    rms=lambda values:100*math.sqrt(mean(v*v for v in values)) if values else None
    text=(folder/'simulation_log.txt').read_text()
    import re
    saturation=[float(v) for v in re.findall(r'sat=([0-9.e+-]+)',text)]
    return dict(radial_mean_cm=100*mean(radial) if radial else None,radial_rms_cm=rms(radial),
                tangential_rms_cm=rms(tangent),axis_rms_cm=[rms(a) for a in axis],csv_wave_samples=len(rows),
                observed_motor_saturation_max=max(saturation,default=None))


def run(job,root,domain):
    folder=root/job['name']
    if (folder/'result.json').exists():return json.loads((folder/'result.json').read_text())
    folder.mkdir(parents=True,exist_ok=False)
    seed=job.get('seed',101);wave=job.get('wave_seconds',8.0)
    command=['ros2','launch','swarm_integration','v4_mission.launch.py',
             'drones:=6','task:=circle',f'wave_seconds:={wave}',f'seed:={seed}','gui:=false',
             'max_seconds:=150.0','physics_engine:=pybullet','real_time_factor:=0.25','compute_deadline_s:=0.08',
             'controller_profile:=baseline_pid','dob_mode:=full','filter_type:=hybrid-warmup',
             'wave_period_s:=2.0','circle_radius_m:=0.6','wave_amplitude_m:=0.2','orbit_period_s:=9.666438934',
             'pid_gains_json:='+json.dumps(job['gains'],separators=(',',':')),f'log_dir:={folder}']
    (folder/'command.json').write_text(json.dumps(command,indent=2)+'\n')
    environment={**os.environ,'ROS_DOMAIN_ID':str(domain),'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1','PYTHONUNBUFFERED':'1'}
    start=time.monotonic();reason='wall_timeout'
    with (folder/'console.log').open('w') as log:
        child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,env=environment,start_new_session=True)
        try:
            while child.poll() is None and time.monotonic()-start<800:time.sleep(.5)
            reason='launch_exited' if child.poll() is not None else reason
        finally:
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid,signal.SIGKILL);child.wait()
    load=lambda name:json.loads((folder/name).read_text()) if (folder/name).exists() else {}
    metrics=load('aligned_metrics.json');report=load('mission_v4_n6_report.json')
    plant=report.get('plant',{});impacts=plant.get('touchdown_impact_speeds_m_s') or {}
    result=dict(**job,seed=seed if 'seed' not in job else job['seed']) if 'seed' not in job else dict(job)
    result.update(output=str(folder),elapsed_s=round(time.monotonic()-start,1),launch_exit_code=child.returncode,
                  outcome=report.get('outcome',reason),stop_reason=report.get('stop_reason'),
                  tracking_rms_cm=metrics.get('wave_tracking_rms_cm'),estimation_rms_cm=metrics.get('wave_estimate_rms_cm'),
                  minimum_separation_m=metrics.get('minimum_true_separation_m'),
                  wave_samples=metrics.get('wave_tracking_samples',0),hard_landings=plant.get('hard_landings') or [],
                  peak_impact_speed_m_s=max(impacts.values(),default=None),controller_status_counts=metrics.get('controller_status_counts'))
    if (folder/'timeseries.csv').exists():result.update(diagnostics(folder))
    good=(result['outcome']=='COMPLETED' and result['launch_exit_code']==0 and not result['hard_landings']
          and result['tracking_rms_cm'] is not None and result['estimation_rms_cm'] is not None
          and result['wave_samples']>=wave*6*50*.9 and (result['minimum_separation_m'] or 0)>=.35)
    result['evaluation_status']='PASS' if good else 'REJECTED'
    (folder/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result),flush=True)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--workers',type=int,default=2);p.add_argument('--domain-base',type=int,default=120)
    a=p.parse_args();a.out=a.out.resolve();a.out.mkdir(parents=True,exist_ok=True)
    jobs=json.loads(a.plan.read_text());results=[]
    if len(jobs)>40:raise ValueError('Use at most 40 private ROS domains per batch')
    with ThreadPoolExecutor(max_workers=a.workers) as pool:
        futures=[pool.submit(run,job,a.out,a.domain_base+i) for i,job in enumerate(jobs)]
        for future in as_completed(futures):
            results.append(future.result())
            results.sort(key=lambda r:(r['evaluation_status']!='PASS',r.get('tracking_rms_cm') or math.inf))
            temp=a.out/'results.tmp';temp.write_text(json.dumps(results,indent=2)+'\n');temp.replace(a.out/'results.json')


if __name__=='__main__':main()
