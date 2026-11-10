"""AUDIT DIAGNOSTIC: success-rate sweeps over seeds / acquisition speed, using the project's run() unmodified.
Only knob changed: PlannerConfig.acquisition_velocity_max/accel_max (to test the 'slower acquisition fixed it' claim)."""
import sys, json, itertools, multiprocessing as mp
from unittest import mock
PROJ='/home/claude/audit_src/InterIIT_Swarm_Integrated'
sys.path.insert(0, PROJ)

def one(args):
    n, seed, secs, va, aa = args
    import swarm_simulation.integrated_flight as IF
    from swarm_planner.models import PlannerConfig as PC
    def factory(**kw):
        if va is not None: kw['acquisition_velocity_max'] = va
        if aa is not None: kw['acquisition_accel_max'] = aa
        return PC(**kw)
    try:
        with mock.patch.object(IF, 'PlannerConfig', factory):
            r = IF.run(n=n, task='circle', seconds=secs, seed=seed, output_dir=None)
        return dict(n=n, seed=seed, va=va, aa=aa, phase=r['phase'], wave_s=r['wave_started_s'], abort=r['abort_reason'],
                    minsep=r['min_true_center_separation_m'], plan_end=r['planned_transition_end_s'], events=[e[1] for e in r['events']],
                    est_err=r['mean_estimation_error_m'], track=r['mean_tracking_error_m'], abort_diag=r['abort_diagnostics'])
    except Exception as ex:
        return dict(n=n, seed=seed, va=va, aa=aa, phase='EXCEPTION', abort=repr(ex)[:300])

if __name__ == '__main__':
    jobs=[]
    for seed in range(1,13): jobs.append((10,seed,50,None,None))        # project default 0.22/0.40
    for seed in range(1,13): jobs.append((10,seed,50,0.30,0.45))        # documented earlier "fast" config
    for seed in range(1,9):  jobs.append((7,seed,45,None,None))
    for seed in range(1,9):  jobs.append((8,seed,45,None,None))
    for seed in range(1,7):  jobs.append((4,seed,45,None,None))
    out=open('/home/claude/audit_out/seed_sweep.jsonl','w')
    with mp.Pool(2) as pool:
        for r in pool.imap_unordered(one, jobs):
            out.write(json.dumps(r, default=str)+'\n'); out.flush()
    out.write(json.dumps({'DONE':True})+'\n'); out.close()
