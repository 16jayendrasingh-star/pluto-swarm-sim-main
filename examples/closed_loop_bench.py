"""Closed-loop bench (python -m examples.closed_loop_bench): RC candidate -> tilt/thrust plant with gravity, lag and mismatch ->
delayed/noisy GCS-style estimate (predicted to actuation time) -> controller.
STAND-IN for the (not provided) reference-state file. Not a Pluto model."""

import math, numpy as np
from collections import deque, Counter
from swarm_v4.controller.core import Config, SwarmController, State, Reference, Heading, G


def run(
    n=4,
    seconds=40.0,
    hold=True,
    thrust_bias_counts=20.0,
    trim_counts=6.0,
    seed=3,
    cfg=None,
    wave=False,
    noise=0.008,
    delay=0.08,
    tilt_lag=0.06,
    thrust_lag=0.08,
    hiccup_at=None,
    extra=None,
):
    rng = np.random.default_rng(seed)
    cfg = cfg or Config()
    ctl = SwarmController(cfg)
    dt = 0.02
    sub = 4
    dtp = dt / sub
    ids = [f'D{i+1}' for i in range(n)]
    ang = np.arange(n) * 2 * math.pi / n
    R = 0.936 if n == 10 else 0.45 + 0.06 * n
    slot = {d: np.array([R * math.cos(a), R * math.sin(a), 0.9]) for d, a in zip(ids, ang)}
    P = {d: slot[d].copy() for d in ids}
    V = {d: np.zeros(3) for d in ids}
    phi = {d: 0.0 for d in ids}
    th = {d: 0.0 for d in ids}
    Tm = {d: G for d in ids}
    # plant mismatch (what a real drone has and the nominal RC map does not know)
    hov = {d: rng.uniform(-1, 1) * thrust_bias_counts for d in ids}  # counts: hover throttle error
    trim = {d: (rng.uniform(-1, 1) * trim_counts, rng.uniform(-1, 1) * trim_counts) for d in ids}
    gain = {d: rng.uniform(0.85, 1.15) for d in ids}  # true rc->tilt scale error
    hist = deque(maxlen=200)
    stat = Counter()
    err = []
    zerr = []
    xyerr = []
    minsep = 9
    t = 0.0
    for k in range(int(seconds / dt)):
        now = 10.0 + k * dt
        t = k * dt
        hist.append((now, {d: P[d].copy() for d in ids}, {d: V[d].copy() for d in ids}))
        env = 1.0
        refs = {}
        states = {}
        heads = {}
        for i, d in enumerate(ids):
            p = slot[d].copy()
            v = np.zeros(3)
            a = np.zeros(3)
            if wave:
                w = 2 * math.pi / 6
                e = min(1.0, max(0.0, (t - 1) / 3))
                arg = w * (t - 1) - ang[i]
                p[2] += 0.12 * e * math.sin(arg)
                v[2] = 0.12 * e * w * math.cos(arg)
                a[2] = -0.12 * e * w * w * math.sin(arg)
            refs[d] = Reference(d, p, v, a, now + cfg.intended_command_delay_s, now)
            old = next(((tt, pp, vv) for tt, pp, vv in reversed(hist) if tt <= now - delay), hist[0])
            pm = old[1][d] + rng.normal(0, noise, 3)
            vm = old[2][d] + rng.normal(0, 0.02, 3)
            states[d] = State(
                d,
                pm + vm * (now + cfg.intended_command_delay_s - old[0]),
                vm,
                now + cfg.intended_command_delay_s,
                now,
                noise,
                True,
                'TRACKING',
                0.03,
            )
            heads[d] = Heading(0.0, now, now)
        if hiccup_at and abs(t - hiccup_at) < 1e-9:
            continue  # one skipped control tick (timer jitter)
        res = ctl.step(now, states, refs, heads, 'WAVE')
        stat[res.status if res.status == 'SAFE_CANDIDATE' else res.reason.split(' ')[0]] += 1
        if res.status == 'SAFE_CANDIDATE':
            cmd = {d: res.commands[d].rc for d in ids}
        # (if BLOCKED: plant keeps the LAST rc — what a bridge without a hold policy does)
        for _ in range(sub):
            for d in ids:
                rc = cmd[d] if 'cmd' in locals() else (1500, 1500, 1500, 1500)
                phi_c = ((rc[0] - 1500) - trim[d][0]) / (cfg.roll_sign * cfg.rc_per_rad_roll * gain[d])
                th_c = ((rc[1] - 1500) - trim[d][1]) / (cfg.pitch_sign * cfg.rc_per_rad_pitch * gain[d])
                T_c = G + ((rc[3] - 1500) - hov[d]) / cfg.rc_per_mps2_thrust
                phi[d] += dtp / tilt_lag * (phi_c - phi[d])
                th[d] += dtp / tilt_lag * (th_c - th[d])
                Tm[d] += dtp / thrust_lag * (T_c - Tm[d])
                T = Tm[d]
                ax = T * math.sin(th[d]) * math.cos(phi[d])
                ay = -T * math.sin(phi[d])
                az = T * math.cos(th[d]) * math.cos(phi[d]) - G
                acc = np.array([ax, ay, az]) - 0.15 * V[d]
                V[d] = V[d] + acc * dtp
                P[d] = P[d] + V[d] * dtp
        tgt = np.stack([refs[d].p for d in ids])
        cur = np.stack([P[d] for d in ids])
        e = cur - tgt
        if t > seconds - 10:
            err.extend(np.linalg.norm(e, axis=1))
            zerr.extend(e[:, 2])
            xyerr.extend(np.linalg.norm(e[:, :2], axis=1))
        for i in range(n):
            for j in range(i):
                minsep = min(minsep, np.linalg.norm(cur[i] - cur[j]))
    return dict(
        n=n,
        statuses=dict(stat),
        rms_err_last10s=round(float(np.sqrt(np.mean(np.square(err)))), 4),
        mean_z_err_last10s=round(float(np.mean(zerr)), 4),
        max_abs_z_err=round(float(np.max(np.abs(zerr))), 4),
        mean_xy_err_last10s=round(float(np.mean(xyerr)), 4),
        min_sep=round(float(minsep), 3),
    )


if __name__ == '__main__':
    import argparse

    a = argparse.ArgumentParser()
    a.add_argument('--drones', type=int, default=4)
    a.add_argument('--seconds', type=float, default=40.0)
    a.add_argument('--wave', action='store_true')
    a.add_argument('--thrust-bias', type=float, default=20.0)
    x = a.parse_args()
    print(run(n=x.drones, seconds=x.seconds, wave=x.wave, thrust_bias_counts=x.thrust_bias))
