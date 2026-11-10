"""AUDIT DIAGNOSTIC (auditor's addition): fault-injection battery on N=7 circle seed 22 (WAVE starts ~16.4 s). Faults injected at t=20 s
via inst.py monkeypatch hooks (project source untouched)."""
import sys, json, numpy as np, multiprocessing as mp
sys.path.insert(0,'/home/claude/audit_src/InterIIT_Swarm_Integrated'); sys.path.insert(0,'/home/claude/audit_diag')
T0=20.0
def spec():
    S=[]
    S.append(('multi_marker_loss_D2D5D6_0.13s',{'blackout':dict(t0=T0,t1=T0+0.13,who=['D2','D5','D6'])}))
    S.append(('multi_marker_loss_D2D5D6_0.3s',{'blackout':dict(t0=T0,t1=T0+0.3,who=['D2','D5','D6'])}))
    S.append(('blackout_all_0.13s+rc_loss_30pct',{'blackout':dict(t0=T0,t1=T0+0.13,who=None),'rc_loss':dict(t0=T0,t1=None,p=0.3)}))
    S.append(('two_unresponsive_B2B5',{'unresponsive':dict(bodies=['B2','B5'],t0=T0)}))
    S.append(('rc_loss_30pct+motor_cap_B3_55pct',{'rc_loss':dict(t0=T0,t1=None,p=0.3),'motor_cap':dict(bodies=['B3'],motor=0,frac=0.55,t0=T0)}))
    S.append(('three_drones_motor_cap_75pct+rc_loss_50pct',{'rc_loss':dict(t0=T0,t1=None,p=0.5),'motor_cap':dict(bodies=['B1','B3','B5'],motor=0,frac=0.75,t0=T0)}))
    return S
def one(item):
    name,f=item
    from inst import run_instrumented
    import analyze
    f=dict(f)
    if 'rc_loss' in f: f['rc_loss']=dict(f['rc_loss'],rng=np.random.default_rng(5))
    try:
        res,rec=run_instrumented(7,34,seed=22,task='circle',faults=f)
        ev=[(round(e[0],2),str(e[1])[:90]) for e in res['events']]
        ab=[e for e in ev if e[1].startswith('ABORT')]
        # truth separation + tracking after T0
        out=dict(name=name,phase=res['phase'],abort=(res['abort_reason'] or '')[:150],abort_t=(ab[0][0] if ab else None),
                 wave_s=res['wave_started_s'],minsep=res['min_true_center_separation_m'],track=res['mean_tracking_error_m'],
                 events=[e for e in ev if 'WAVE_STARTED' not in e[1] and 'ARM' not in e[1] and 'ALTITUDE' not in e[1] and 'HUNGARIAN' not in e[1]][:4])
    except Exception as ex:
        out=dict(name=name,phase='EXCEPTION',abort=repr(ex)[:200])
    return out
if __name__=='__main__':
    out=open('/home/claude/audit_out/fault_battery3.jsonl','w')
    with mp.Pool(2) as pool:
        for r in pool.imap_unordered(one,spec()):
            out.write(json.dumps(r,default=str)+'\n'); out.flush()
    out.write(json.dumps({'DONE':1})+'\n'); out.close()
