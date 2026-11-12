"""AUDIT DIAGNOSTIC: instrumented base runs -> timing + physical metrics (not the project's own report)."""
import sys, json, time
sys.path.insert(0, '/home/claude/audit_diag')
import inst; inst.setup('/home/claude/audit_src/InterIIT_Swarm_Integrated')
import analyze
seed = int(sys.argv[1]) if len(sys.argv) > 1 else 22
cases = [(4, 40), (7, 40), (8, 40), (10, 45)]
allr = {}
for n, secs in cases:
    t0 = time.time()
    res, rec = inst.run_instrumented(n, secs, seed=seed)
    wm = analyze.wave_metrics(res, rec, n)
    em = analyze.estimation_metrics(rec, n)
    vm = analyze.visibility_margin(rec, n)
    tm = analyze.timing_summary(rec, res)
    allr[n] = dict(project_report={k: res[k] for k in ('phase','wave_started_s','abort_reason','min_true_center_separation_m','inner_control_compute_p99_ms','mean_tracking_error_m','mean_estimation_error_m')},
                   wave=wm, est=em, vis=vm, timing=tm, wall_s=time.time() - t0)
    print(f"N={n} done wall={time.time()-t0:.1f}s phase={res['phase']} wave@{res['wave_started_s']}", flush=True)
json.dump(allr, open(f'/home/claude/audit_out/profile_seed{seed}.json', 'w'), indent=1, default=str)
print('saved')
