"""AUDIT DIAGNOSTIC (auditor's addition): fault-injection battery on N=7 circle seed 22 (WAVE starts ~16.4 s). Faults injected at t=20 s
via inst.py monkeypatch hooks (project source untouched)."""
import sys, json, numpy as np, multiprocessing as mp
sys.path.insert(0,'/home/claude/audit_src/InterIIT_Swarm_Integrated'); sys.path.insert(0,'/home/claude/audit_diag')
T0=20.0
def spec():
    S=[]
    for d in (0.07,0.10,0.13,0.17): S.append((f'blackout_all_{d}s',{'blackout':dict(t0=T0,t1=T0+d,who=None)}))
    S.append(('marker_loss_D3_0.13s',{'blackout':dict(t0=T0,t1=T0+0.13,who=['D3'])}))
    S.append(('outlier_D3_+0.15m_0.3s',{'outlier':dict(t0=T0,t1=T0+0.3,who='D3',offset=(0.15,0.0))}))
    S.append(('outlier_D3_+0.40m_0.1s',{'outlier':dict(t0=T0,t1=T0+0.1,who='D3',offset=(0.40,0.0))}))
    S.append(('outlier_D3_+0.10m_0.03s_1frame',{'outlier':dict(t0=T0,t1=T0+0.03,who='D3',offset=(0.10,0.0))}))
    for d in (0.02,0.03,0.05,0.10): S.append((f'rc_delay_{int(d*1000)}ms_LONG',{'rc_delay_s':d,'_secs':75}))
    return S
def one(item):
    name,f=item
    from inst import run_instrumented
    import analyze
    f=dict(f)
    if 'rc_loss' in f: f['rc_loss']=dict(f['rc_loss'],rng=np.random.default_rng(5))
    try:
        secs=f.pop('_secs',34)
        res,rec=run_instrumented(7,secs,seed=22,task='circle',faults=f)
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
    out=open('/home/claude/audit_out/fault_battery2.jsonl','w')
    with mp.Pool(2) as pool:
        for r in pool.imap_unordered(one,spec()):
            out.write(json.dumps(r,default=str)+'\n'); out.flush()
    out.write(json.dumps({'DONE':1})+'\n'); out.close()
