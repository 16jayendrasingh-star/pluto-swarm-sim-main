"""AUDIT DIAGNOSTIC HARNESS (auditor's addition - NOT part of the audited ZIP).

Wraps (monkey-patches in-process, never edits files) the project's integrated flight
`run()` so that we can:
  * time every pipeline stage per call (camera render, ArUco detect, fusion update,
    fusion get_state, planner.step, controller.step incl. SLSQP QP, phase-sync QP, recovery QP)
  * log ground truth vs. planner reference vs. estimator output at the control rate
    (truth is used ONLY for evaluation here, exactly like the project's own evaluator)
  * inject faults through explicit, named hooks (camera blackout, marker loss, ID swap,
    outliers, RC delay / loss, unresponsive drone, motor cap, plant mismatch ...)
The project's control flow is untouched; every wrapper calls through to the original.
"""
from __future__ import annotations
import sys, time, math, json, collections, contextlib
from unittest import mock
import numpy as np

PROJ = None


def setup(proj):
    global PROJ
    PROJ = proj
    if proj not in sys.path:
        sys.path.insert(0, proj)


class Rec:
    def __init__(self):
        self.timers = collections.defaultdict(list)       # name -> [ms]
        self.timer_status = collections.defaultdict(list)  # name -> [planner status at call]
        self.ticks = []          # per control tick: dict(now, status, ms_total, parts)
        self.truth = []          # (k, id, p, v, angles, rc)
        self.refs = []           # (now, status, {id:(p,v,a)})
        self.est = []            # (now, id, p, v, sig, status)
        self.bodies = {}         # id(body) -> label
        self.body_list = []
        self.step_count = collections.Counter()
        self.last_status = 'DISCOVER'
        self.cur_tick = None
        self.events = []


def _timed(rec, name, fn):
    def wrapper(*a, **k):
        t0 = time.perf_counter()
        try:
            return fn(*a, **k)
        finally:
            dt = (time.perf_counter() - t0) * 1e3
            rec.timers[name].append(dt)
            rec.timer_status[name].append(rec.last_status)
            if rec.cur_tick is not None and name in ('planner.update',):
                rec.cur_tick['parts'][name] = rec.cur_tick['parts'].get(name, 0.) + dt
    return wrapper


@contextlib.contextmanager
def instrument(rec, faults=None):
    """Context manager that patches the project classes. `faults` is a dict of optional hooks."""
    faults = faults or {}
    import swarm_simulation.integrated_flight as IF
    from swarm_simulation.image_pipeline import PhysicalMarkerCamera
    from swarm_simulation.rigid_body import RigidBodyQuad
    from swarm_state_layer.fusion import SwarmFusion
    from swarm_planner.mission import SwarmPlanner
    from swarm_planner.phase_sync import LocalPhaseCoordinator
    from swarm_planner.acquisition_safety import AcquisitionSafety
    from swarm_cascaded_controller.core import SwarmController, CoupledSafety

    orig = dict(render=PhysicalMarkerCamera.render_bodies, detect=PhysicalMarkerCamera.detect,
                add=SwarmFusion.add_camera_detection, get=SwarmFusion.get_state,
                pupd=SwarmPlanner.update, pstep=SwarmPlanner.step, cstep=SwarmController.step,
                cproj=CoupledSafety.project, sync=LocalPhaseCoordinator.update, rproj=AcquisitionSafety.project,
                bstep=RigidBodyQuad.step, bset=RigidBodyQuad.set_rc, binit=RigidBodyQuad.__post_init__,
                assess=AcquisitionSafety.assess)

    def tphys(body):
        return rec.step_count[id(body)] * 0.01   # physics_dt = 0.01 (project default)

    # ------------------------------ bodies ---------------------------------
    def binit(self):
        orig['binit'](self)
        rec.body_list.append(self)
        rec.bodies[id(self)] = f'B{len(rec.body_list)}'
    def bstep(self, dt):
        # fault: pending delayed RC release
        pend = getattr(self, '_pending', None)
        t = tphys(self)
        if pend:
            while pend and pend[0][0] <= t + 1e-9:
                orig['bset'](self, pend.popleft()[1])
        r = orig['bstep'](self, dt)
        rec.step_count[id(self)] += 1
        cap = faults.get('motor_cap')
        if cap and rec.bodies[id(self)] in cap['bodies'] and t >= cap['t0']:
            self.motors[cap['motor']] = min(self.motors[cap['motor']], cap['frac'] * self.q.max_motor_rad_s)
        k = rec.step_count[id(self)]
        if k % 2 == 0:
            rec.truth.append((k, rec.bodies[id(self)], self.p.copy(), self.v.copy(), self.angles.copy(), self.rc[3]))
        return r
    def bset(self, rc):
        t = tphys(self)
        lab = rec.bodies[id(self)]
        rl = faults.get('rc_loss')
        if rl and t >= rl['t0'] and (rl.get('t1') is None or t < rl['t1']):
            if rl['rng'].random() < rl['p']:
                return
        unr = faults.get('unresponsive')
        if unr and lab in unr['bodies'] and t >= unr['t0']:
            return    # keeps last RC (bridge w/o hold policy)
        dly = faults.get('rc_delay_s', 0.)
        if dly > 0:
            if not hasattr(self, '_pending'):
                self._pending = collections.deque()
            self._pending.append((t + dly, tuple(rc)))
            # validate like the original
            if len(rc) != 4 or not all(np.isfinite(rc)):
                raise ValueError('Malformed RC packet')
            return
        return orig['bset'](self, rc)

    # ------------------------------ camera ---------------------------------
    def render(self, bodies, marker_ids, seed=0):
        t = None
        for b in bodies.values():
            t = tphys(b); break
        ids = list(bodies.keys())
        bl = faults.get('blackout')
        mids = marker_ids
        use = bodies
        if bl and bl['t0'] <= t < bl['t1']:
            if bl.get('who') is None:
                use = {}
            else:
                use = {d: b for d, b in bodies.items() if d not in bl['who']}
        sw = faults.get('id_swap')
        if sw and sw['t0'] <= t < sw['t1']:
            mids = dict(marker_ids); a, b = sw['pair']
            mids[a], mids[b] = marker_ids[b], marker_ids[a]
        t0 = time.perf_counter()
        out = orig['render'](self, use, mids, seed)
        rec.timers['camera.render'].append((time.perf_counter() - t0) * 1e3)
        rec.timer_status['camera.render'].append(rec.last_status)
        return out
    def detect(self, image, heights, m2d):
        t0 = time.perf_counter()
        dets, unk = orig['detect'](self, image, heights, m2d)
        rec.timers['camera.detect(aruco)'].append((time.perf_counter() - t0) * 1e3)
        rec.timer_status['camera.detect(aruco)'].append(rec.last_status)
        ol = faults.get('outlier')
        if ol and dets:
            t = tphys(rec.body_list[0])
            if ol['t0'] <= t < ol['t1'] and ol['who'] in dets:
                dets[ol['who']] = dict(dets[ol['who']]); dets[ol['who']]['xy_m'] = dets[ol['who']]['xy_m'] + np.array(ol['offset'])
        return dets, unk

    # ------------------------------ planner/ctl logging --------------------
    def pstep(self, now):
        t0 = time.perf_counter()
        out = orig['pstep'](self, now)
        dt = (time.perf_counter() - t0) * 1e3
        rec.timers['planner.step'].append(dt); rec.timer_status['planner.step'].append(out.status)
        if rec.cur_tick is not None:
            rec.cur_tick['parts']['planner.step'] = dt
            rec.cur_tick['status'] = out.status
        rec.last_status = out.status
        if out.setpoints:
            rec.refs.append((now, out.status, {d: (r.position.copy(), r.velocity.copy(), r.acceleration.copy()) for d, r in out.setpoints.items()}))
        return out
    def get(self, drone_id, now, command_delay_s=0.0):
        t0 = time.perf_counter()
        s = orig['get'](self, drone_id, now, command_delay_s)
        dt = (time.perf_counter() - t0) * 1e3
        rec.timers['fusion.get_state'].append(dt); rec.timer_status['fusion.get_state'].append(rec.last_status)
        if rec.cur_tick is None or rec.cur_tick.get('now') != now:
            rec.cur_tick = dict(now=now, parts={}, status='PRE')
            rec.ticks.append(rec.cur_tick)
        rec.cur_tick['parts']['fusion.get_state'] = rec.cur_tick['parts'].get('fusion.get_state', 0.) + dt
        rec.est.append((now, drone_id, s.position.copy(), s.velocity.copy(), s.pos_sigma.copy(), s.status))
        return s
    def add(self, *a, **k):
        t0 = time.perf_counter()
        r = orig['add'](self, *a, **k)
        rec.timers['fusion.add_camera_detection'].append((time.perf_counter() - t0) * 1e3)
        rec.timer_status['fusion.add_camera_detection'].append(rec.last_status)
        return r
    def cstep(self, now, *a, **k):
        t0 = time.perf_counter()
        r = orig['cstep'](self, now, *a, **k)
        dt = (time.perf_counter() - t0) * 1e3
        rec.timers['ctl.step'].append(dt); rec.timer_status['ctl.step'].append(rec.last_status)
        if rec.cur_tick is not None:
            rec.cur_tick['parts']['ctl.step'] = dt
            rec.cur_tick['ctl_status'] = r.status
            rec.cur_tick['ctl_reason'] = r.reason
            rec.cur_tick['qp'] = r.diagnostics.get('constraints') if r.diagnostics else None
            rec.cur_tick['solver'] = (r.diagnostics or {}).get('modified_by_safety')
        return r

    def mk_timer(name, fn):
        return _timed(rec, name, fn)

    patches = [
        mock.patch.object(RigidBodyQuad, '__post_init__', binit),
        mock.patch.object(RigidBodyQuad, 'step', bstep),
        mock.patch.object(RigidBodyQuad, 'set_rc', bset),
        mock.patch.object(PhysicalMarkerCamera, 'render_bodies', render),
        mock.patch.object(PhysicalMarkerCamera, 'detect', detect),
        mock.patch.object(SwarmFusion, 'get_state', get),
        mock.patch.object(SwarmFusion, 'add_camera_detection', add),
        mock.patch.object(SwarmPlanner, 'step', pstep),
        mock.patch.object(SwarmPlanner, 'update', mk_timer('planner.update', orig['pupd'])),
        mock.patch.object(SwarmController, 'step', cstep),
        mock.patch.object(CoupledSafety, 'project', mk_timer('ctl.CoupledSafety.project(SLSQP)', orig['cproj'])),
        mock.patch.object(LocalPhaseCoordinator, 'update', mk_timer('phase_sync.update(SLSQP)', orig['sync'])),
        mock.patch.object(AcquisitionSafety, 'project', mk_timer('planner.recovery_project(SLSQP+HOCBF)', orig['rproj'])),
        mock.patch.object(AcquisitionSafety, 'assess', mk_timer('planner.safety.assess', orig['assess'])),
    ]
    extra = faults.get('patches', [])
    with contextlib.ExitStack() as st:
        for p in patches + extra:
            st.enter_context(p)
        yield rec


def run_instrumented(n, seconds, seed=22, task='circle', faults=None, **runkw):
    import swarm_simulation.integrated_flight as IF
    rec = Rec()
    with instrument(rec, faults):
        res = IF.run(n=n, task=task, seconds=seconds, seed=seed, output_dir=None, **runkw)
    return res, rec


def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else float('nan')


def timing_table(rec):
    rows = {}
    for k, v in rec.timers.items():
        a = np.asarray(v)
        rows[k] = dict(calls=len(a), mean=float(a.mean()), p50=pct(a, 50), p95=pct(a, 95), p99=pct(a, 99), max=float(a.max()))
    return rows


def tick_totals(rec):
    """Per control tick: (status, total ms of wrapped pipeline parts). Mirrors the project's `tick_wall`
    (get_state x N + planner.update x N + planner.step + ctl.step) up to un-wrapped glue code."""
    out = []
    for tk in rec.ticks:
        out.append((tk.get('status', 'PRE'), sum(tk['parts'].values()), tk))
    return out
