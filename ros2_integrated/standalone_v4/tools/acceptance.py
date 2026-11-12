# LEGACY: drives the v3 integrated_flight path. The v4 acceptance campaign is tools/run_validation.py.
"""Repeatable 4/7/8/10-drone end-to-end simulation acceptance, never flight certification.

Usage: python tools/acceptance.py --seconds 35 --seeds 22 42
Returns nonzero when any run fails, including a 50Hz timing violation when requested.
"""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from swarm_simulation.integrated_flight import run

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--drones',type=int,nargs='+',default=[4,7,8,10])
    p.add_argument('--seeds',type=int,nargs='+',default=[22,42])
    p.add_argument('--seconds',type=float,default=35)
    p.add_argument('--strict-50hz',action='store_true')
    p.add_argument('--out',default='acceptance_outputs')
    a=p.parse_args()
    reports=[]
    for n in a.drones:
        for seed in a.seeds:
            from pathlib import Path
            path=str(Path(a.out)/f'n{n}_seed{seed}')
            r=run(n=n,seed=seed,seconds=a.seconds,output_dir=path)
            wave=r['wave_started_s'] is not None
            noabort=r['abort_reason'] is None
            sep=r['min_true_center_separation_m']>=.36
            vision=r['camera_detections_from_rendered_pixels'] and not r['position_truth_forwarded_to_estimator']
            timing=r['inner_control_compute_p99_ms'] is not None and r['inner_control_compute_p99_ms']<=20.
            passed=wave and noabort and sep and vision and (timing if a.strict_50hz else True)
            reports.append((n,seed,passed,wave,noabort,sep,timing,r['abort_reason']))
            print(json.dumps(dict(drones=n,seed=seed,pass_case=passed,wave=wave,
                 no_abort=noabort,separation_pass=sep,vision_pass=vision,
                 timing_50hz_pass=timing,abort_reason=r['abort_reason'])),flush=True)
    print('Summary:',sum(r[2] for r in reports),'/',len(reports),'passes')
    return 0 if all(r[2] for r in reports) else 2

if __name__=='__main__':sys.exit(main())
