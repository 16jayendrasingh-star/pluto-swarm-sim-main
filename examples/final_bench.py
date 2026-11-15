"""End-to-end bench: RAW MSP frames + camera detections in  ->  position/velocity out.

Everything the estimator sees is what it would see on the wire: marker points in a camera frame
(through a rigid camera->map transform) and literal '$M>' MSP reply bytes (ALTITUDE, ATTITUDE, RAW_IMU).
The onboard altitude/vario follow a reconstruction of MagisV2's altitudehold loop; the IMU frames are built
with the firmware's own rotation convention.  ASSUMED sensor parameters -> validate on real logs.
"""

import math, struct, heapq, sys, os
import numpy as np
from scipy.optimize import fsolve

sys.path.insert(0, os.path.dirname(__file__))
from compare_z_methods import firmware_estalt
from swarm_v4.state_layer import SwarmFusion, Config
from swarm_v4.state_layer import msp as M

G = M.G_MPS2
NDRONE = 4
ATT_OFF = [(0.6, -0.4), (-0.5, 0.5), (0.3, 0.7), (-0.7, -0.3)]  # fixed per-drone roll/pitch errors (deg)
YAW_OFFSET = math.radians(40.0)  # true heading-frame -> map-frame rotation (unknown to the estimator until calibrated)


def traj(i, t):
    ph = 0.9 * i
    x = 0.45 * i + 0.30 * math.sin(2 * math.pi * 0.25 * t + ph)
    vx = 0.30 * 2 * math.pi * 0.25 * math.cos(2 * math.pi * 0.25 * t + ph)
    ax = -0.30 * (2 * math.pi * 0.25) ** 2 * math.sin(2 * math.pi * 0.25 * t + ph)
    y = 0.35 * math.sin(2 * math.pi * 0.17 * t + 2 * ph)
    vy = 0.35 * 2 * math.pi * 0.17 * math.cos(2 * math.pi * 0.17 * t + 2 * ph)
    ay = -0.35 * (2 * math.pi * 0.17) ** 2 * math.sin(2 * math.pi * 0.17 * t + 2 * ph)
    w1, w2 = 2 * math.pi * 0.20, 2 * math.pi * 0.50
    z = 1.25 + 0.20 * math.sin(w1 * t + ph) + 0.06 * math.sin(w2 * t + 1 + ph)
    vz = 0.20 * w1 * math.cos(w1 * t + ph) + 0.06 * w2 * math.cos(w2 * t + 1 + ph)
    az = -0.20 * w1**2 * math.sin(w1 * t + ph) - 0.06 * w2**2 * math.sin(w2 * t + 1 + ph)
    return np.array([x, y, z]), np.array([vx, vy, vz]), np.array([ax, ay, az])


# rigid camera -> map transform (camera sees the arena from above, tilted)
def _rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    return {
        'x': np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
        'y': np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
        'z': np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]),
    }[axis]


T_MAP_CAM = np.eye(4)
T_MAP_CAM[:3, :3] = _rot('z', 0.4) @ _rot('x', math.radians(110)) @ _rot('y', 0.1)
T_MAP_CAM[:3, 3] = [-0.5, -1.8, 2.2]
T_CAM_MAP = np.linalg.inv(T_MAP_CAM)


def attitude_for(f_fw, heading_deg):
    """roll,pitch (firmware definition, deg) such that rotateV(body=(0,0,|f|)) == f_fw (specific force, firmware frame)."""
    T = float(np.linalg.norm(f_fw))
    hd = math.radians(heading_deg)

    def res(u):
        phi, theta = u
        Mx = M._build_rotation(-phi, -theta, hd)
        return (Mx.T @ np.array([0, 0, T]))[:2] - f_fw[:2]

    best = None
    for g in ([0.0, 0.0], [0.15, 0.15], [-0.15, 0.15], [0.15, -0.15], [-0.15, -0.15]):
        sol, info, ier, _ = fsolve(res, g, xtol=1e-12, full_output=True)
        r = float(np.abs(res(sol)).max())
        if best is None or r < best[0]:
            best = (r, sol)
        if r < 1e-9:
            break
    assert best[0] < 1e-6, best[0]
    return math.degrees(best[1][0]), math.degrees(best[1][1]), T


def make_raw_events(seed, dur, outage=None, vario_fault=None, imu_fault=None, baro_step=None):
    rng = np.random.default_rng(seed)
    ev = []
    for i in range(NDRONE):
        d = f'D{i+1}'

        # --- camera detections (camera frame, rigid transform, with per-detection dropout)
        def cam(kind, hz, lat, sig, bias):
            t = rng.uniform(0, 1 / hz)
            while t < dur:
                if not (outage and outage[0] <= t < outage[1]) and rng.random() > 0.03:
                    pm = traj(i, t)[0] + bias
                    pc = (T_CAM_MAP @ np.append(pm, 1))[:3] + rng.normal(0, sig, 3)
                    ev.append((t + lat + abs(rng.normal(0, 0.002)), 'cam', d, dict(kind=kind, tc=t, pc=pc, sig=sig)))
                t += 1 / hz * (1 + rng.normal(0, 0.02))

        cam('aruco', 15, 0.050, 0.02, np.zeros(3))
        cam('whycon', 60, 0.015, 0.04, np.array([0.0, 0.0, 0.03]))
        # --- onboard: firmware-model altitude + vario, attitude, raw imu, polled at 20 Hz
        fw = firmware_estalt(
            rng,
            dur,
            step_t=baro_step[0] if baro_step else None,
            step_m=baro_step[1] if baro_step else 0.0,
            zfun=lambda t: traj(i, t)[0][2],
            afun=lambda t: traj(i, t)[2][2],
        )
        for k in range(20, len(fw), 5):
            t = fw[k, 0]
            lat = rng.uniform(0.03, 0.07)
            arr = t + lat
            vario = fw[k, 2]
            if vario_fault == 'scale_hi':
                vario *= 1.5
            elif vario_fault == 'sign':
                vario = -vario
            elif vario_fault == 'bias':
                vario += 0.08
            alt = struct.pack('<ih', int(round(fw[k, 1] * 100)), int(round(vario * 100)))
            ev.append((arr, 'msp', d, M.encode_response(109, alt)))
            heading = 120 + 10 * math.sin(0.3 * t + i)
            a_map = traj(i, t)[2]
            a_fw = _rot('z', -YAW_OFFSET) @ a_map
            if imu_fault == 'sign':
                a_fw = -a_fw
            f_fw = np.array([a_fw[0], a_fw[1], a_fw[2] + G])
            roll, pitch, Tm = attitude_for(f_fw, heading)
            roll += ATT_OFF[i % 4][0] + rng.normal(0, 0.5)
            pitch += ATT_OFF[i % 4][1] + rng.normal(0, 0.5)  # attitude-estimate error (deg)
            att = struct.pack('<hhh', int(round(roll * 10)), int(round(pitch * 10)), int(round(heading)))
            body = np.array([0.05, 0.05, 0.10]) + rng.normal(0, 0.2, 3) + np.array([0, 0, Tm])
            counts = np.round(body / G * M.ACC_COUNTS_PER_G).astype(int)
            raw = struct.pack('<9h', *counts, 0, 0, 0, 0, 0, 0)
            ev.append((arr, 'msp', d, M.encode_response(108, att)))
            ev.append((arr + 1e-4, 'msp', d, M.encode_response(102, raw)))
    ev.sort(key=lambda e: e[0])
    return ev


def run(ev, dur, fusion_kw=None, cfg=None, no_oosm=False, yaw=None):
    kw = dict(
        baro_lag_s=0.10,
        baro_sigma_m=0.05,
        use_vario=True,
        use_imu_accel=True,
        yaw_offset_rad=YAW_OFFSET,
        imu_lag_s=0.05,
    )
    kw.update(fusion_kw or {})
    if yaw is not None:
        kw['yaw_offset_rad'] = yaw
    fu = SwarmFusion([f'D{i+1}' for i in range(NDRONE)], cfg or Config(), **kw)
    q = list(ev)
    heapq.heapify(q)
    E = []
    n = 0
    for tick in np.arange(0.5, dur, 0.02):
        while q and q[0][0] <= tick:
            arr, kind, d, arg = heapq.heappop(q)
            if kind == 'cam':
                sg = arg['sig']
                fu.add_camera_detection(
                    d,
                    t_capture=(arr if no_oosm else arg['tc']),
                    t_receive=arr,
                    point_cam_m=arg['pc'],
                    T_map_cam=T_MAP_CAM,
                    sigma_m=(sg, sg, sg * 1.2),
                    marker_type=arg['kind'],
                    now=float(tick),
                )
            else:
                fu.add_msp_frame(d, arg, arr, now=float(tick))
        if tick < 4:
            continue
        for i in range(NDRONE):
            s = fu.get_state(f'D{i+1}', float(tick))
            p, v, _ = traj(i, float(tick))
            E.append(np.concatenate([s.position - p, s.velocity - v]))
    E = np.array(E)
    r = np.sqrt(np.mean(E**2, axis=0))
    return dict(pos_xy=100 * math.hypot(r[0], r[1]), pos_z=100 * r[2], vel_xy=math.hypot(r[3], r[4]), vel_z=r[5])


def fmt(d):
    return "pos xy %5.1f z %5.1f cm | vel xy %.3f z %.3f m/s" % (d['pos_xy'], d['pos_z'], d['vel_xy'], d['vel_z'])


if __name__ == '__main__':
    DUR = 24.0
    SEEDS = (1, 2)

    def avg(ev_fn, **kw):
        rs = [run(ev_fn(sd), DUR, **kw) for sd in SEEDS]
        return {k: float(np.mean([r[k] for r in rs])) for k in rs[0]}

    nominal = lambda sd: make_raw_events(sd, DUR)
    print("=== A. what each raw input adds (nominal flight, 4 drones, mean of %d seeds) ===" % len(SEEDS))
    comps = [
        ("camera only (ArUco+WhyCon)", dict(use_altitude=False, use_vario=False, use_imu_accel=False)),
        ("+ onboard altitude", dict(use_vario=False, use_imu_accel=False)),
        ("+ altitude + vario", dict(use_imu_accel=False)),
        ("+ altitude + vario + raw IMU accel (FULL)", dict()),
    ]
    for n, k in comps:
        print("%-44s %s" % (n, fmt(avg(nominal, fusion_kw=k))))
    print("\n=== B. camera outage 12-15 s: error INSIDE outage is what the onboard sensors buy you ===")
    # (window-specific stats are approximated by whole-run stats over a run with outage)
    outage = lambda sd: make_raw_events(sd, DUR, outage=(12, 15))
    for n, k in comps:
        print("%-44s %s" % (n, fmt(avg(outage, fusion_kw=k))))
    print("\n=== C. gross onboard faults (full config): estimate should stay near camera-only ===")
    cases = [
        ("vario sign flipped", lambda sd: make_raw_events(sd, DUR, vario_fault='sign'), {}),
        ("vario scale x1.5", lambda sd: make_raw_events(sd, DUR, vario_fault='scale_hi'), {}),
        ("IMU accel sign flipped", lambda sd: make_raw_events(sd, DUR, imu_fault='sign'), {}),
        ("IMU yaw offset wrong by 60 deg", nominal, dict(yaw=YAW_OFFSET + math.radians(60))),
        ("baro re-zero +0.35 m at 12 s", lambda sd: make_raw_events(sd, DUR, baro_step=(12, 0.35)), {}),
    ]
    for n, mk, kw in cases:
        print("%-44s %s" % (n, fmt(avg(mk, **kw))))
    print("%-44s %s" % ("(reference: camera only)", fmt(avg(nominal, fusion_kw=comps[0][1]))))
    print("\n=== D. ablation: remove one algorithm feature from the FULL config (nominal flight) ===")
    off = dict(vz_bias_initial_sigma_mps=1e-4, vz_bias_rw_sd=0.0)
    abl = [
        ("FULL (final)", dict()),
        ("no measurement-time replay (use arrival time)", dict(no_oosm=True)),
        (
            "fixed process noise (no adaptive q, 2.5/0.9)",
            dict(cfg=Config(adaptive_q=False, process_accel_sd_xy=2.5, process_accel_sd_z=0.9)),
        ),
        ("no adaptive trust / camera-conflict", dict(cfg=Config(adaptive_trust=False, camera_conflict_trust=False))),
        ("no vario bias state", dict(cfg=Config(**off))),
        ("no accel bias state", dict(cfg=Config(accel_bias_initial_sigma=1e-4, accel_bias_rw_sd=0.0))),
        ("no cam2 (WhyCon) bias state", dict(cfg=Config(cam2_bias_initial_sigma_m=1e-4, cam2_bias_rw_sd=0.0))),
        ("no accel supervision (guard off)", dict(cfg=Config(accel_off_nis=1e9))),
        ("baro lag assumed 300 ms (not measured)", dict(fusion_kw=dict(baro_lag_s=0.30))),
        ("no WhyCon", dict(fusion_kw=dict(whycon_weight=0.0, xy_from=('aruco',)))),
        (
            "legacy v2 tuning (fixed q .9, no adapt, no vario/imu)",
            dict(
                cfg=Config(adaptive_q=False, adaptive_trust=False, camera_conflict_trust=False, process_accel_sd=0.9),
                fusion_kw=dict(use_vario=False, use_imu_accel=False, whycon_weight=0.0, xy_from=('aruco',)),
            ),
        ),
    ]
    for n, kw in abl:
        print("%-52s %s" % (n, fmt(avg(nominal, **kw))))

    print(
        "\n=== E. the same gross faults with the protections REMOVED (adaptive trust, camera conflict, accel guard) ==="
    )
    noprot = Config(
        adaptive_trust=False,
        camera_conflict_trust=False,
        accel_off_nis=1e9,
        vz_bias_initial_sigma_mps=1e-4,
        vz_bias_rw_sd=0.0,
    )
    for n, mk, kw in cases[:4] + [
        ("vario bias +0.08 m/s", lambda sd: make_raw_events(sd, DUR, vario_fault='bias'), {})
    ]:
        a = avg(mk, **kw)
        b = avg(mk, cfg=noprot, **kw)
        print("%-34s with protection: %s\n%-34s WITHOUT:         %s" % (n, fmt(a), "", fmt(b)))

    print("\n=== F. timing: 10 drones, every input channel, estimate() called per drone at 50 Hz ===")
    import time

    NDRONE_SAVE = NDRONE
    globals()['NDRONE'] = 10
    ev = make_raw_events(1, 12.0)
    fu = SwarmFusion(
        [f'D{i+1}' for i in range(10)], Config(), baro_lag_s=0.10, use_imu_accel=True, yaw_offset_rad=YAW_OFFSET
    )
    q = list(ev)
    heapq.heapify(q)
    per = []
    for tick in np.arange(0.5, 12.0, 0.02):
        t0 = time.perf_counter()
        while q and q[0][0] <= tick:
            arr, kind, d, arg = heapq.heappop(q)
            if kind == 'cam':
                sg = arg['sig']
                fu.add_camera_detection(
                    d,
                    t_capture=arg['tc'],
                    t_receive=arr,
                    point_cam_m=arg['pc'],
                    T_map_cam=T_MAP_CAM,
                    sigma_m=(sg, sg, sg * 1.2),
                    marker_type=arg['kind'],
                    now=float(tick),
                )
            else:
                fu.add_msp_frame(d, arg, arr, now=float(tick))
        for i in range(10):
            fu.get_state(f'D{i+1}', float(tick))
        per.append((time.perf_counter() - t0) * 1000)
    per = np.array(per[50:])
    print(
        "whole 10-drone tick (ingest + 10 estimates): mean %.1f ms, p95 %.1f ms, p99 %.1f ms, max %.1f ms (budget at 50 Hz: 20 ms)"
        % (per.mean(), np.percentile(per, 95), np.percentile(per, 99), per.max())
    )
