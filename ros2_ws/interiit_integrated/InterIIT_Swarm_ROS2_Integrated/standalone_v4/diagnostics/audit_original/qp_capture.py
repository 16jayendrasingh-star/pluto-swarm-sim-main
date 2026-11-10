"""AUDIT DIAGNOSTIC (auditor's addition): capture the exact QP that raises QP_INFEASIBLE in closed loop
and test with an LP witness (HiGHS) whether the constraint polytope was actually non-empty (=> numerical false-abort)."""
import sys, json, numpy as np
PROJ='/home/claude/audit_src/InterIIT_Swarm_Integrated'
sys.path.insert(0, PROJ)
from scipy.optimize import linprog, minimize
import swarm_cascaded_controller.core as C
import swarm_simulation.integrated_flight as IF

cap=[]
orig=C.CoupledSafety.project
def wrapped(self, ids, pos, vel, sigma, nominal):
    try:
        return orig(self, ids, pos, vel, sigma, nominal)
    except ValueError as e:
        if 'QP_INFEASIBLE' not in str(e): raise
        c=self.c; n=len(ids); d=3*n
        A,b,_=self.constraints(ids,pos,vel,sigma,tighten=c.quantization_tighten)
        lo=np.tile([-c.max_accel_xy,-c.max_accel_xy,-c.max_accel_z],n); hi=-lo
        w=linprog(np.zeros(d),A_ub=-A,b_ub=-b,bounds=list(zip(lo,hi)),method='highs')
        rec=dict(msg=str(e)[:120], n=n, nconstr=len(b), lp_feasible=bool(w.status==0))
        A0,b0,_=self.constraints(ids,pos,vel,sigma,tighten=False)
        w0=linprog(np.zeros(d),A_ub=-A0,b_ub=-b0,bounds=list(zip(lo,hi)),method='highs')
        rec['lp_feasible_without_quant_tightening']=bool(w0.status==0)
        dist=[float(np.linalg.norm(pos[i]-pos[j])) for i in range(n) for j in range(i+1,n)]
        rec['min_pair_dist']=min(dist); rec['max_speed']=float(np.max(np.linalg.norm(vel,axis=1)))
        if w.status==0:
            rec['lp_min_slack']=float(np.min(A@w.x-b))
            # can a better-conditioned solver recover the projection?  trust-constr from the LP witness
            u0=nominal.reshape(d)
            r=minimize(lambda x:.5*np.dot(x-u0,x-u0),w.x,jac=lambda x:x-u0,bounds=list(zip(lo,hi)),
                       constraints=[{'type':'ineq','fun':lambda x:A@x-b,'jac':lambda x:A}],method='SLSQP',
                       options={'maxiter':200,'ftol':1e-9})
            rec['slsqp_from_lp_witness_ok']=bool(np.all(A@r.x-b>=-c.constraint_tol)); rec['slsqp_from_lp_msg']=r.message
        cap.append(rec)
        raise
C.CoupledSafety.project=wrapped
cases=[(7,'circle',5,45,None),(10,'line',42,50,None)]
out=[]
for n,task,seed,secs,_ in cases:
    cap.clear()
    try:
        r=IF.run(n=n,task=task,seconds=secs,seed=seed,output_dir=None)
        out.append(dict(case=(n,task,seed),phase=r['phase'],abort=r['abort_reason'],capture=list(cap)))
    except Exception as ex:
        out.append(dict(case=(n,task,seed),exc=repr(ex)[:200],capture=list(cap)))
print(json.dumps(out,indent=1,default=str))
