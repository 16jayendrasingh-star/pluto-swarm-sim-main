"""AUDIT DIAGNOSTIC (auditor's addition): metrics computed from instrumented-run records.
Ground truth is used here ONLY as an independent evaluator (same role as the project's own logger)."""
from __future__ import annotations
import math
import numpy as np

START_T = 100.0   # integrated_flight.run start_t


def _truth_index(rec, n):
    """truth[label_index][k_even] -> (p,v,ang,rc)"""
    T = {i: {} for i in range(n)}
    for (k, lab, p, v, ang, rc) in rec.truth:
        T[int(lab[1:]) - 1][k] = (p, v, ang, rc)
    return T


def wave_metrics(res, rec, n, wave_warmup_s=3.0, period=6.0):
    ids = [f'D{i+1}' for i in range(n)]
    T = _truth_index(rec, n)
    out = dict(n=n)
    wave_refs = [(now, st, r) for (now, st, r) in rec.refs if st == 'WAVE']
    if not wave_refs:
        return dict(n=n, wave=False)
    t0 = wave_refs[0][0]
    track = {d: [] for d in ids}; lag = {d: [] for d in ids}; lagt = []
    mind3 = []; mindxy = []; radius_err = []; gap_min = []; gap_dev = []; centre_drift = []
    spd = []; tilt = []; thr = []
    last = None
    for (now, st, refs) in wave_refs:
        k = int(round((now - START_T) / 0.01)) + 2
        if k % 2: k += 1
        try:
            P = np.array([T[i][k][0] for i in range(n)]); V = np.array([T[i][k][1] for i in range(n)])
            A = np.array([T[i][k][2] for i in range(n)]); RC = [T[i][k][3] for i in range(n)]
        except KeyError:
            continue
        tr = now - t0
        # tracking / lag
        row = []
        for i, d in enumerate(ids):
            pr, vr, ar = refs[d]
            e = pr - P[i]
            track[d].append((tr, float(np.linalg.norm(e))))
            vv = float(vr @ vr)
            if vv > 0.05 ** 2:
                row.append(float(vr @ e) / vv)      # >0: drone behind its reference (seconds)
            else:
                row.append(float('nan'))
        for i, d in enumerate(ids): lag[d].append((tr, row[i]))
        lagt.append((tr, row))
        # separations
        dm = 9.; dxy = 9.
        for i in range(n):
            for j in range(i + 1, n):
                dm = min(dm, float(np.linalg.norm(P[i] - P[j]))); dxy = min(dxy, float(np.linalg.norm(P[i, :2] - P[j, :2])))
        mind3.append((tr, dm)); mindxy.append((tr, dxy))
        # circle geometry (xy)
        c = P[:, :2].mean(0)
        rr = np.linalg.norm(P[:, :2] - c, axis=1)
        radius_err.append((tr, float(rr.mean()), float(rr.max() - rr.min())))
        ang = np.sort(np.arctan2(P[:, 1] - c[1], P[:, 0] - c[0]))
        gaps = np.diff(np.concatenate([ang, [ang[0] + 2 * math.pi]]))
        gap_min.append((tr, float(np.degrees(gaps.min())))); gap_dev.append((tr, float(np.degrees(np.abs(gaps - 2 * math.pi / n).max()))))
        centre_drift.append((tr, c.copy()))
        spd.append(float(np.max(np.linalg.norm(V, axis=1)))); tilt.append(float(np.degrees(np.max(np.abs(A[:, :2])))))
        thr.extend(RC)
    arr = lambda x, idx=1: np.array([a[idx] for a in x])
    all_track = np.array([v for d in ids for (_, v) in track[d]])
    lagarr = np.array([r for (_, r) in lagt])             # (T, n)
    out.update(
        wave=True, wave_start_s=t0 - START_T, wave_duration_s=wave_refs[-1][0] - t0,
        track_mean=float(np.mean(all_track)), track_p95=float(np.percentile(all_track, 95)), track_max=float(np.max(all_track)),
        track_rms=float(np.sqrt(np.mean(all_track ** 2))),
    )
    # steady-state (after warmup)
    ss = [(tr, v) for d in ids for (tr, v) in track[d] if tr >= wave_warmup_s + 3.0]
    if ss:
        a = np.array([v for _, v in ss]); out.update(ss_track_mean=float(a.mean()), ss_track_p95=float(np.percentile(a, 95)), ss_track_max=float(a.max()))
    m = np.array([[x for x in r] for (tr, r) in lagt if tr >= wave_warmup_s + 3.0])
    if m.size:
        with np.errstate(all='ignore'):
            rel = m - np.nanmean(m, axis=1, keepdims=True)
        out.update(lag_abs_mean_s=float(np.nanmean(np.abs(m))), lag_abs_p95_s=float(np.nanpercentile(np.abs(m), 95)), lag_abs_max_s=float(np.nanmax(np.abs(m))),
                   rel_lag_p95_s=float(np.nanpercentile(np.abs(rel), 95)), rel_lag_max_s=float(np.nanmax(np.abs(rel))),
                   lag_mean_signed_s=float(np.nanmean(m)),
                   phase_err_p95_deg=float(np.nanpercentile(np.abs(m), 95) * 360.0 / period),
                   phase_err_max_deg=float(np.nanmax(np.abs(m)) * 360.0 / period))
    out.update(min_sep3d_wave=float(arr(mind3).min()), min_sepxy_wave=float(arr(mindxy).min()),
               radius_mean=float(np.mean([r[1] for r in radius_err])), radius_spread_max=float(np.max([r[2] for r in radius_err])),
               min_adjacent_gap_deg=float(arr(gap_min).min()), max_gap_dev_deg=float(arr(gap_dev).max()),
               max_speed=float(np.max(spd)), max_tilt_deg=float(np.max(tilt)),
               rc_thr_min=float(np.min(thr)), rc_thr_max=float(np.max(thr)))
    return out


def estimation_metrics(rec, n, only_after_s=0.0):
    T = _truth_index(rec, n)
    ids = [f'D{i+1}' for i in range(n)]
    ep = []; ev = []; sig = []; stat = {}
    for (now, d, p, v, s, st) in rec.est:
        i = int(d[1:]) - 1
        k = int(round((now - START_T) / 0.01)) + 2
        if k % 2: k += 1
        if (now - START_T) < only_after_s: continue
        if k in T[i]:
            ep.append(float(np.linalg.norm(p - T[i][k][0]))); ev.append(float(np.linalg.norm(v - T[i][k][1])))
            sig.append(float(np.max(s)))
        stat[st] = stat.get(st, 0) + 1
    ep = np.array(ep); ev = np.array(ev); sig = np.array(sig)
    return dict(pos_err_mean=float(ep.mean()), pos_err_p95=float(np.percentile(ep, 95)), pos_err_max=float(ep.max()),
                vel_err_mean=float(ev.mean()), vel_err_p95=float(np.percentile(ev, 95)), vel_err_max=float(ev.max()),
                sigma_max_mean=float(sig.mean()), sigma_max_max=float(sig.max()), status_counts=stat)


def visibility_margin(rec, n, cam_w=1280, cam_h=960, fx=None, cam_z=5.0, hfov=100.0):
    if fx is None:
        fx = (cam_w / 2) / math.tan(math.radians(hfov) / 2)
    T = _truth_index(rec, n)
    worst = 1e9; worst_info = None
    for i in range(n):
        for k, (p, v, ang, rc) in T[i].items():
            depth = cam_z - p[2]
            if depth <= 0.1: continue
            u = cam_w / 2 + p[0] * fx / depth; vpix = cam_h / 2 - p[1] * fx / depth
            side = 0.16 * fx / depth
            m = min(u - side / 2, cam_w - (u + side / 2), vpix - side / 2, cam_h - (vpix + side / 2))
            if m < worst: worst = m; worst_info = (i, k * 0.01, p.tolist())
    return dict(min_pixel_margin_to_image_edge=worst, where=worst_info,
                req_margin_px=8)


def timing_summary(rec, res):
    from inst import timing_table, tick_totals, pct
    tt = tick_totals(rec)
    out = dict(components=timing_table(rec))
    by = {}
    for st, t, tk in tt:
        by.setdefault(st, []).append(t)
    out['tick_by_status'] = {st: dict(n=len(v), mean=float(np.mean(v)), p95=pct(v, 95), p99=pct(v, 99), max=float(np.max(v)),
                                       over20=int(sum(1 for x in v if x > 20.0)), over50=int(sum(1 for x in v if x > 50.0))) for st, v in by.items()}
    allv = np.array([t for _, t, _ in tt])
    out['tick_all'] = dict(n=len(allv), mean=float(allv.mean()), p95=pct(allv, 95), p99=pct(allv, 99), max=float(allv.max()),
                           over20=int((allv > 20).sum()), over50=int((allv > 50).sum()))
    # camera chain per frame (render = simulator-side cost, detect+update = real pipeline cost)
    n = len(rec.body_list)
    r = rec.timers.get('camera.render', []); d = rec.timers.get('camera.detect(aruco)', []); a = rec.timers.get('fusion.add_camera_detection', [])
    if d:
        add_per_frame = float(np.mean(a)) * n if a else 0.0
        out['camera_chain_per_frame_ms'] = dict(frames=len(d), render_mean=float(np.mean(r)), render_p99=pct(r, 99),
                                                detect_mean=float(np.mean(d)), detect_p99=pct(d, 99), detect_max=float(np.max(d)),
                                                fusion_add_per_det_mean=float(np.mean(a)) if a else None, fusion_add_per_det_p99=pct(a, 99) if a else None,
                                                est_detect_plus_update_mean=float(np.mean(d)) + add_per_frame)
    return out
