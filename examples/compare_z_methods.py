"""Compare height-fusion methods on one synthetic flight (no hardware).

Methods
  M0  sketch, literal   : Z = sum(w z delta)/sum(w delta)  ->  value of the newest sample, held
  M1  sketch + 2 fixes  : delta -> causal exponential kernel (fuse nearby samples)  and
                          every sample shifted to 'now' by z' + v*dt  (v from the output itself)
  V2  Kalman (shipped)  : baro assumed 300 ms late, white sigma 9 cm
  V2.1 Kalman           : lag / noise MEASURED from a calibration flight, vario channel, cam2 bias

Barometer models
  F : onboard altitude as MagisV2 really produces it (reconstruction of flight/altitudehold.cpp:
      3rd-order accel+baro complementary loop tau=2 s with delay-compensating history, then scalar
      Kalman smoothing, vario with 5 cm/s deadband) + MSP transport latency.   <-- what MSP gives
  P : raw barometer, 300 ms late, white 9 cm noise (what the v2 README assumed)
All sensor parameters below are ASSUMPTIONS; replace with measurements from real logs.
"""

import math, json, sys, collections
import numpy as np
from swarm_v4.state_layer.filter_core import DroneEstimator, Packet, Config
from swarm_v4.state_layer.calibration import estimate_lag, fit_noise_model

nan = math.nan

# ------------------------------------------------------------------ truth
# (amp1,f1,amp2,f2): 'fly' = gentle hover-ish vertical wander (peak |a| ~0.9 m/s^2);
#                    'cal' = deliberate up/down excitation for the calibration flight
PROFILES = {'fly': (0.20, 0.20, 0.06, 0.50), 'cal': (0.15, 0.80, 0.10, 0.35)}
PROF = 'fly'


def set_profile(n):
    global PROF
    PROF = n


def truth(t):
    A1, f1, A2, f2 = PROFILES[PROF]
    w1, w2 = 2 * math.pi * f1, 2 * math.pi * f2
    z = 1.25 + A1 * math.sin(w1 * t) + A2 * math.sin(w2 * t + 1.0)
    v = A1 * w1 * math.cos(w1 * t) + A2 * w2 * math.cos(w2 * t + 1.0)
    a = -A1 * w1**2 * math.sin(w1 * t) - A2 * w2**2 * math.sin(w2 * t + 1.0)
    return z, v, a


# ------------------------------------------------------------------ firmware-like onboard altitude
def firmware_estalt(
    rng,
    dur,
    offset=0.08,
    step_t=None,
    step_m=0.0,
    tau=2.0,
    baro_sigma=0.06,
    baro_delay=0.03,
    acc_bias=0.08,
    acc_noise=0.15,
    acc_scale=1.03,
    zfun=None,
    afun=None,
):
    zfun = zfun or (lambda t: truth(t)[0])
    afun = afun or (lambda t: truth(t)[2])
    dt = 0.01
    k1, k2, k3 = 3 / tau, 3 / tau**2, 1 / tau**3

    class K:
        def __init__(s, Q, R, P0=1e-4):
            s.Q, s.R, s.P, s.X = Q, R, P0, None

        def up(s, m):
            if s.X is None:
                s.X = m
            s.P += s.Q
            g = s.P / (s.P + s.R)
            s.X += g * (m - s.X)
            s.P *= 1 - g
            return s.X

    kalt, kvel = K(1e-6, 5e-5), K(1e-5, 1e-4)
    hist = collections.deque(maxlen=max(1, int(round(baro_delay / dt))))
    base = None
    corr = 0.0
    vel = 0.0
    accc = 0.0
    err = 0.0
    next_baro = 0.0
    off = offset
    out = []
    for i in range(int(dur / dt) + 1):
        t = i * dt
        if step_t is not None and abs(t - step_t) < dt / 2:
            off += step_m
            if base is not None:
                base += step_m
        if t >= next_baro:
            next_baro += 0.025
            zb = zfun(max(t - baro_delay, 0)) + off + rng.normal(0, baro_sigma)
            if base is None:
                base = zb
                corr = 0.0
                vel = 0.0
            hb = hist[0] if len(hist) == hist.maxlen else base
            err = zb - (hb + corr)
        if base is None:
            out.append((t, nan, 0.0))
            continue
        a = afun(t) * acc_scale + acc_bias + rng.normal(0, acc_noise)
        accc += err * k3 * dt
        vel += err * k2 * dt
        corr += err * k1 * dt
        vinc = (a - acc_bias * 0 + accc - 0.0) * dt  # accel calibration offset is learned by accc (integral term)
        base += (vel + vinc * 0.5) * dt
        pos = base + corr
        vel += vinc
        hist.append(base)
        fa = kalt.up(pos)
        fv = kvel.up(vel)
        d = 0.05
        vario = 0.0 if abs(fv) < d else fv - math.copysign(d, fv)  # applyDeadband(v, 5 cm/s)
        out.append((t, fa, vario))
    return np.array(out)


# ------------------------------------------------------------------ sensor event streams
def make_events(seed, dur, baro_model='F', outage=None, step_t=None, step_m=0.0):
    rng = np.random.default_rng(seed)
    ev = []  # (arrival, ch, t_capture, value, sigma_nominal)

    def cam(ch, hz, lat, sg, bias):
        t = rng.uniform(0, 1 / hz)
        while t < dur:
            if not (outage and outage[0] <= t < outage[1]):
                ev.append((t + lat + abs(rng.normal(0, 0.002)), ch, t, truth(t)[0] + bias + rng.normal(0, sg), sg))
            t += 1 / hz * (1 + rng.normal(0, 0.02))

    cam('cam1', 15, 0.050, 0.020, 0.0)  # ArUco : slow, accurate
    cam('cam2', 60, 0.015, 0.050, 0.030)  # WhyCon: fast, coarse, +3 cm offset vs ArUco
    if baro_model == 'F':
        fw = firmware_estalt(rng, dur, step_t=step_t, step_m=step_m)
        for k in range(int(0.2 / 0.01), len(fw), 5):  # GCS polls MSP at 20 Hz
            t = fw[k, 0]
            lat = rng.uniform(0.03, 0.07)
            ev.append((t + lat, 'baro', t, fw[k, 1], 0.09))
            ev.append((t + lat, 'vz', t, fw[k, 2], 0.10))
        true_lag = 0.05 + 0.0
    else:
        for tb in np.arange(0, dur, 0.04):
            z = truth(max(tb - 0.0, 0))[0] + 0.08 + (step_m if (step_t and tb >= step_t) else 0) + rng.normal(0, 0.09)
            ev.append((tb + 0.30, 'baro', tb, z, 0.09))
    ev.sort(key=lambda e: e[0])
    return ev


# ------------------------------------------------------------------ methods
def run_kf(ev, dur, cfg, cams=('cam1',), baro_lag=0.30, baro_sigma=0.09, use_vz=False, vz_unshrink=True):
    est = DroneEstimator('D', cfg)
    q = collections.deque(ev)
    rows = []
    seq = 0
    for tick in np.arange(0.5, dur, 0.02):
        while q and q[0][0] <= tick:
            at, ch, tc, val, sg = q.popleft()
            seq += 1
            if ch in ('cam1', 'cam2'):
                if ch not in cams:
                    continue
                p = Packet(ch, tc, at, (nan, nan, val), (0.05, 0.05, sg), seq=seq, marker_type='aruco')
            elif ch == 'baro':
                p = Packet('baro', at - baro_lag, at, (nan, nan, val), (0.05, 0.05, baro_sigma), seq=seq)
            else:
                if not use_vz:
                    continue
                v = val + math.copysign(0.05, val) if (vz_unshrink and val != 0) else val
                p = Packet(
                    'vz', at - baro_lag, at, (nan, nan, v), (0.05, 0.05, max(sg, 0.06) if val == 0 else sg), seq=seq
                )
            est.add(p, float(tick))
        s = est.estimate(float(tick))
        z, v, _ = truth(tick)
        rows.append((tick, s.x[2] - z, s.x[5] - v))
    return np.array(rows)


def run_sketch(ev, dur, kernel_tau=None, shift=False, baro_lag=0.30, sig={'cam1': 0.02, 'cam2': 0.05, 'baro': 0.09}):
    """kernel_tau=None -> literal Dirac-delta formula (newest sample wins, weights cancel)."""
    q = collections.deque(ev)
    samples = []
    rows = []
    hist = collections.deque()
    last = None
    for tick in np.arange(0.5, dur, 0.02):
        while q and q[0][0] <= tick:
            at, ch, tc, val, sg = q.popleft()
            if ch == 'vz':
                continue
            tcap = tc if ch != 'baro' else at - baro_lag
            samples.append((at, tcap, val, 1 / sig[ch] ** 2, ch))
        if kernel_tau is None:
            out = samples[-1][2] if samples else nan
        else:
            vhat = 0.0
            if shift:
                cs = [
                    (tcap, val) for at, tcap, val, w, ch in samples[-120:] if ch != 'baro' and 0 <= tick - tcap <= 0.4
                ]
                if len(cs) >= 4:
                    tt = np.array([c[0] for c in cs])
                    zz = np.array([c[1] for c in cs])
                    vhat = float(np.clip(np.polyfit(tt - tt.mean(), zz, 1)[0], -2, 2))
            num = den = 0.0
            for at, tcap, val, w, ch in samples[-400:]:
                age = tick - tcap
                if age < 0 or age > 6 * kernel_tau:
                    continue
                k = math.exp(-age / kernel_tau)
                zi = val + (vhat * age if shift else 0.0)
                num += w * k * zi
                den += w * k
            out = num / den if den > 0 else (last if last is not None else nan)
        last = out
        hist.append((tick, out))
        while len(hist) > 40:
            hist.popleft()
        z, v, _ = truth(tick)
        d = (out - hist[-6][1]) / (tick - hist[-6][0]) if len(hist) >= 6 else 0.0  # vz by finite difference
        rows.append((tick, out - z, d - v))
    return np.array(rows)


def stats(rows, t0, t1):
    m = (rows[:, 0] >= t0) & (rows[:, 0] < t1) & np.isfinite(rows[:, 1])
    r = rows[m]
    return (100 * math.sqrt(np.mean(r[:, 1] ** 2)), math.sqrt(np.mean(r[:, 2] ** 2)), 100 * np.max(np.abs(r[:, 1])))


# ------------------------------------------------------------------ calibration flight -> parameters
def calibrate(model, seed=100, dur=25):
    """Two short flights: (1) deliberate vertical excitation -> LAG;  (2) representative flight, lag fixed
    -> NOISE (white sigma, drift).  Noise fitted on aggressive motion would be too pessimistic."""
    set_profile('cal')
    ev = make_events(seed, dur, model)
    c = np.array([(e[2], e[3]) for e in ev if e[1] == 'cam1'])
    b = np.array([(e[0], e[3]) for e in ev if e[1] == 'baro'])
    lag = estimate_lag(c[:, 0], c[:, 1], b[:, 0], b[:, 1])
    set_profile('fly')
    ev = make_events(seed + 1, dur, model)
    c = np.array([(e[2], e[3]) for e in ev if e[1] == 'cam1'])
    b = np.array([(e[0], e[3]) for e in ev if e[1] == 'baro'])
    nm = fit_noise_model(c[:, 0], c[:, 1], b[:, 0], b[:, 1], lag['lag_s'], ref_sigma_m=0.02)
    rec = dict(
        lag=lag['lag_s'], sigma=max(1.5 * nm['sigma_white_m'], 0.03), rw=max(1.5 * nm['rw_sd_m_per_sqrt_s'], 0.01)
    )
    return lag, nm, rec


if __name__ == '__main__':
    DUR = 40.0
    CAL = {}
    for mdl in ('F', 'P'):
        lag, nm, rec = calibrate(mdl)
        CAL[mdl] = rec
        print(
            "CALIBRATION FLIGHT model %s (25 s): lag %.0f ms (sharpness %.2f, resid %.1f cm) | white sigma %.1f cm, drift rw %.3f m/sqrt(s), offset %+.3f m  -> use sigma %.1f cm, rw %.3f"
            % (
                mdl,
                lag['lag_s'] * 1000,
                lag['sharpness'],
                lag['rmse_m'] * 100,
                nm['sigma_white_m'] * 100,
                nm['rw_sd_m_per_sqrt_s'],
                nm['offset_m'],
                rec['sigma'] * 100,
                rec['rw'],
            )
        )
    SEEDS = (7, 8, 9)

    def methods(ev, mdl):
        rec = CAL[mdl]
        lag = rec['lag']
        sg = rec['sigma']
        c21 = lambda **kw: Config(baro_bias_rw_sd=rec['rw'], **kw)
        both = {'cam1': 1, 'cam2': 1, 'baro': 1, 'vz': 1}
        return [
            ("M0 sketch, literal (newest sample held)", lambda: run_sketch(ev, DUR, None)),
            ("M1 sketch + kernel fusion + z'+v*dt", lambda: run_sketch(ev, DUR, 0.08, True)),
            (
                "V2   Kalman as shipped (cam1)",
                lambda: run_kf(ev, DUR, Config(process_accel_sd=0.9, baro_reset_count=0), ('cam1',), 0.30, 0.09),
            ),
            (
                "V2   Kalman as shipped (+WhyCon, no cam bias)",
                lambda: run_kf(
                    ev,
                    DUR,
                    Config(
                        process_accel_sd=0.9, baro_reset_count=0, weights={'cam1': 1, 'cam2': 0.7, 'baro': 1, 'vz': 1}
                    ),
                    ('cam1', 'cam2'),
                    0.30,
                    0.09,
                ),
            ),
            ("V2.1 measured lag+noise, cam1", lambda: run_kf(ev, DUR, c21(), ('cam1',), lag, sg)),
            ("V2.1 + vario channel", lambda: run_kf(ev, DUR, c21(), ('cam1',), lag, sg, True)),
            (
                "V2.1 + vario + WhyCon (bias state)",
                lambda: run_kf(ev, DUR, c21(weights=both), ('cam1', 'cam2'), lag, sg, True),
            ),
        ]

    def table(title, mk, windows, mdl='F'):
        print("\n" + title)
        print("%-46s" % "method" + "".join("  %-30s" % w[0] for w in windows))
        acc = None
        for sd in SEEDS:
            ev = mk(sd)
            res = []
            for name, fn in methods(ev, mdl):
                rows = fn()
                res.append([stats(rows, t0, t1) for _, t0, t1 in windows])
            res = np.array(res)
            acc = res if acc is None else acc + res
        acc /= len(SEEDS)
        for (name, _), r in zip(methods(ev, mdl), acc):
            print("%-46s" % name + "".join("  Z %5.2f cm  vz %.3f  max %5.1f" % tuple(c) for c in r))

    table(
        "A) nominal flight, model F (what MSP really gives)  [mean of %d seeds]" % len(SEEDS),
        lambda sd: make_events(sd, DUR, 'F'),
        [("t=5..39 s", 5, 39)],
    )
    table(
        "B) both cameras dark 20-23 s, model F",
        lambda sd: make_events(sd, DUR, 'F', outage=(20, 23)),
        [("inside outage 20.5..23", 20.5, 23), ("after 24..39", 24, 39)],
    )
    table(
        "C) firmware re-zero (+0.35 m jump at 20 s), camera healthy",
        lambda sd: make_events(sd, DUR, 'F', step_t=20, step_m=0.35),
        [("t=22..39 s", 22, 39)],
    )
    table(
        "E) re-zero at 12 s, THEN cameras dark 25-28 s  (does the baro still bridge?)",
        lambda sd: make_events(sd, DUR, 'F', outage=(25, 28), step_t=12, step_m=0.35),
        [("inside outage 25.5..28", 25.5, 28)],
    )
    table(
        "D) raw-barometer model P (300 ms late, 9 cm white) - the v2 README assumption",
        lambda sd: make_events(sd, DUR, 'P'),
        [("t=5..39 s", 5, 39)],
        mdl='P',
    )
