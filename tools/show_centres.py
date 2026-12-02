#!/usr/bin/env python3
"""Live D455 view with the tape-square centre, the point under the lens, the image centre and the flight origin.

Run it with the tracker STOPPED (the D455 can only be opened by one program), using the tracker venv's Python:

    d455f_aruco/d455f_aruco_ros2/.venv_jazzy/bin/python tools/show_centres.py      (from the repo root)

Marks on the picture:
    RED cross        centre of the white tape square (its diagonals)
    GREEN X          point on the floor directly below the camera lens (from the depth floor fit)
    BLUE square      centre of the image (640, 360)
    MAGENTA circle   flight system origin (0, 0) = under-lens point - (mount_x_m, mount_y_m) from hardware.yaml
Keys: q / Esc quit, s save a PNG next to this script's working folder, p pause.
--once grabs ~2 s, prints the numbers, saves show_centres.png and exits (no window).
Floor coordinates: +x = image right, +y = image up (mount_yaw_deg 0), in metres.
"""
import argparse, os, time
import numpy as np, cv2, yaml
import pyrealsense2 as rs

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CFG = os.path.join(HERE, '..', 'src', 'swarm_v4', 'config', 'hardware.yaml')


def floor_plane(dep, K, step=8):
    fx, fy, cx, cy = K
    H, W = dep.shape
    z = dep[::step, ::step]
    vv, uu = np.mgrid[0:H:step, 0:W:step]
    m = (z > 0.5) & (z < 6)
    if m.sum() < 500:
        return None
    P = np.stack([(uu[m] - cx) / fx * z[m], (vv[m] - cy) / fy * z[m], z[m]], 1)
    keep = np.ones(len(P), bool)
    for _ in range(6):
        Q = P[keep]
        c0 = Q.mean(0)
        n = np.linalg.svd(Q - c0, full_matrices=False)[2][2]
        n = n if n[2] > 0 else -n
        keep = np.abs((P - c0) @ n) < 0.03
    return n, float(c0 @ n)


def tape_lines(img):
    """Fit the 4 sides of the white tape square. Returns corners tl, tr, br, bl in pixels, or None."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    s = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)[..., 1]
    bg = cv2.medianBlur(g, 31).astype(np.int16)
    white = (((g.astype(np.int16) - bg) > 18) & (s < 70)).astype(np.uint8) * 255
    segs = cv2.HoughLinesP(white, 1, np.pi / 360, 80, minLineLength=150, maxLineGap=40)
    if segs is None:
        return None
    H, W = g.shape
    hor, ver = [], []
    for x1, y1, x2, y2 in segs[:, 0]:
        ang = abs(np.degrees(np.arctan2(y2 - y1, x2 - x1))) % 180
        (hor if ang < 20 or ang > 160 else ver if 70 < ang < 110 else []).append((x1, y1, x2, y2))
    if len(hor) < 2 or len(ver) < 2:
        return None
    wd = cv2.dilate(white, np.ones((7, 7), np.uint8)) > 0
    ys, xs = np.nonzero(white)

    def coverage(p, horizontal, lo, hi):
        a = np.arange(int(max(lo, 0)), int(min(hi, W if horizontal else H)))
        if len(a) < 20:
            return 0.0
        b = np.round(np.polyval(p, a)).astype(int)
        ok = (b >= 0) & (b < (H if horizontal else W))
        if ok.sum() < 20:
            return 0.0
        return float((wd[b[ok], a[ok]] if horizontal else wd[a[ok], b[ok]]).mean())

    def candidates(segs_, horizontal):
        """One robust line fit per cluster of Hough segments (clusters 25 px apart), sorted by position."""
        out = []
        for x1, y1, x2, y2 in sorted(segs_, key=lambda s_: -np.hypot(s_[2] - s_[0], s_[3] - s_[1])):
            pos = (y1 + y2) / 2 if horizontal else (x1 + x2) / 2
            if any(abs(pos - q) < 25 for q, _ in out):
                continue
            a, b = ((xs, ys) if horizontal else (ys, xs))
            a0, b0, a1, b1 = ((x1, y1, x2, y2) if horizontal else (y1, x1, y2, x2))
            slope = (b1 - b0) / (a1 - a0 + 1e-9)
            keep = np.abs(b - (b0 + slope * (a - a0))) < 10
            a, b = a[keep].astype(float), b[keep].astype(float)
            if len(a) < 50:
                continue
            for _ in range(4):
                p = np.polyfit(a, b, 1)
                r = b - np.polyval(p, a)
                k = np.abs(r) < max(3, 2.5 * np.std(r))
                a, b = a[k], b[k]
            out.append((pos, p))  # b = p[0]*a + p[1]
        return sorted(out, key=lambda q: q[0])

    hc, vc = candidates(hor, True), candidates(ver, False)

    def pick(cands, horizontal, lo, hi, thr, first):
        order = cands if first else cands[::-1]
        for _, p in order:
            if coverage(p, horizontal, lo, hi) >= thr:
                return p
        return None

    # pass 1: span = middle 80 % of the image; pass 2: span = between the sides found in pass 1
    top, bot = pick(hc, True, .1 * W, .9 * W, .35, True), pick(hc, True, .1 * W, .9 * W, .35, False)
    left, right = pick(vc, False, .1 * H, .9 * H, .35, True), pick(vc, False, .1 * H, .9 * H, .35, False)
    if any(l is None for l in (top, bot, left, right)):
        return None
    for _ in range(2):
        xl, xr = left[1] + left[0] * H / 2, right[1] + right[0] * H / 2
        yt, yb = top[1] + top[0] * W / 2, bot[1] + bot[0] * W / 2
        top = pick(hc, True, xl + 20, xr - 20, .6, True)
        bot = pick(hc, True, xl + 20, xr - 20, .6, False)
        left = pick(vc, False, yt + 20, yb - 20, .6, True)
        right = pick(vc, False, yt + 20, yb - 20, .6, False)
        if any(l is None for l in (top, bot, left, right)):
            return None

    def inter(h, v):  # y = h0*x + h1 ; x = v0*y + v1
        y = (h[1] + h[0] * v[1]) / (1 - h[0] * v[0])
        return np.array([v[0] * y + v[1], y])
    C = np.array([inter(top, left), inter(top, right), inter(bot, right), inter(bot, left)])
    w = np.linalg.norm(C[1] - C[0])
    return C if w > 0.2 * W else None


def diag_centre(C):
    tl, tr, br, bl = C
    A = np.array([br - tl, -(bl - tr)]).T
    t = np.linalg.solve(A, tr - tl)
    return tl + t[0] * (br - tl)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=DEFAULT_CFG, help='hardware.yaml with camera mount_x_m / mount_y_m')
    ap.add_argument('--once', action='store_true', help='measure, print, save show_centres.png and exit')
    args = ap.parse_args()
    cam = (yaml.safe_load(open(args.config)) or {}).get('camera', {})
    mx, my = float(cam.get('mount_x_m', 0.0)), float(cam.get('mount_y_m', 0.0))

    pipe, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 15)
    cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 15)
    try:
        prof = pipe.start(cfg)
    except RuntimeError as ex:
        raise SystemExit(f'Cannot open the D455 ({ex}). Is the tracker still running? Stop it first.')
    align = rs.align(rs.stream.color)
    scale = prof.get_device().first_depth_sensor().get_depth_scale()
    intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    K = (intr.fx, intr.fy, intr.ppx, intr.ppy)
    fx, fy, cx, cy = K
    plane, corners, tc_s, depths = None, None, None, []
    t_plane, paused, frames, t0 = 0.0, False, 0, time.time()
    if not args.once:
        cv2.namedWindow('centres', cv2.WINDOW_NORMAL)
    try:
        while True:
            fs = align.process(pipe.wait_for_frames())
            img = np.asanyarray(fs.get_color_frame().get_data()).copy()
            dep = np.asanyarray(fs.get_depth_frame().get_data()).astype(np.float32) * scale
            frames += 1
            if frames < 15:
                continue
            depths.append(dep)
            depths = depths[-8:]
            if time.time() - t_plane > 1.0 and len(depths) >= 4:
                plane = floor_plane(np.median(np.stack(depths), 0), K) or plane
                t_plane = time.time()
            C = tape_lines(img)
            if C is not None:
                corners = C if corners is None else 0.7 * corners + 0.3 * C
            vis = img.copy()
            H, W = img.shape[:2]
            lines = []
            cv2.drawMarker(vis, (W // 2, H // 2), (255, 0, 0), cv2.MARKER_SQUARE, 26, 2)
            if plane is not None:
                n, D = plane
                nad = n * D
                ex = np.array([1., 0, 0]) - n * n[0]; ex /= np.linalg.norm(ex)
                ey = np.cross(n, ex); ey = ey if ey @ np.array([0, -1, 0]) > 0 else -ey
                to3 = lambda u, v: (lambda r: r * D / (r @ n))(np.array([(u - cx) / fx, (v - cy) / fy, 1.0]))
                to2 = lambda P: np.array([(P - nad) @ ex, (P - nad) @ ey])
                topx = lambda P: (int(round(fx * P[0] / P[2] + cx)), int(round(fy * P[1] / P[2] + cy)))
                cv2.drawMarker(vis, topx(nad), (0, 200, 0), cv2.MARKER_TILTED_CROSS, 50, 3)
                org = nad - ex * mx - ey * my
                cv2.circle(vis, topx(org), 14, (255, 0, 255), 3)
                lines.append(f'camera {D:.3f} m above floor, tilt {np.degrees(np.arccos(n[2])):.2f} deg')
                img_c = to2(to3(W / 2, H / 2))
                lines.append(f'image centre    vs under-lens: x {img_c[0]*100:+5.1f} cm  y {img_c[1]*100:+5.1f} cm')
                lines.append(f'flight (0,0)    vs under-lens: x {-mx*100:+5.1f} cm  y {-my*100:+5.1f} cm  (yaml mount {mx:+.2f},{my:+.2f})')
                if corners is not None:
                    for i in range(4):
                        cv2.line(vis, tuple(corners[i].astype(int)), tuple(corners[(i + 1) % 4].astype(int)), (0, 0, 255), 2)
                    cv2.line(vis, tuple(corners[0].astype(int)), tuple(corners[2].astype(int)), (0, 0, 255), 1)
                    cv2.line(vis, tuple(corners[1].astype(int)), tuple(corners[3].astype(int)), (0, 0, 255), 1)
                    dg = diag_centre(corners)
                    cv2.drawMarker(vis, tuple(dg.astype(int)), (0, 0, 255), cv2.MARKER_CROSS, 60, 3)
                    tc = to2(to3(*dg))
                    C3 = [to3(*c) for c in corners]
                    sides = [np.linalg.norm(C3[i] - C3[(i + 1) % 4]) for i in range(4)]
                    lines.append(f'TAPE CENTRE     vs under-lens: x {tc[0]*100:+5.1f} cm  y {tc[1]*100:+5.1f} cm  = {np.linalg.norm(tc)*100:.1f} cm')
                    o = np.array([-mx, -my]) - tc
                    lines.append(f'flight (0,0)    vs TAPE CENTRE: x {o[0]*100:+5.1f} cm  y {o[1]*100:+5.1f} cm  = {np.linalg.norm(o)*100:.1f} cm')
                    lines.append(f'  -> to centre flights on the tape: mount_x_m {-tc[0]:+.2f}  mount_y_m {-tc[1]:+.2f}')
                    lines.append(f'tape sides {", ".join(f"{s_:.2f}" for s_ in sides)} m')
                else:
                    lines.append('tape square not found')
            else:
                lines.append('waiting for the depth floor fit ...')
            legend = 'RED+ tape centre   GREEN x under lens   BLUE square image centre   MAGENTA o flight (0,0)'
            for i, t in enumerate([legend] + lines):
                cv2.putText(vis, t, (12, 26 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
                cv2.putText(vis, t, (12, 26 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            if args.once:
                if time.time() - t0 > 3 and plane is not None:
                    cv2.imwrite('show_centres.png', vis)
                    print('\n'.join(lines))
                    print('saved', os.path.abspath('show_centres.png'))
                    return
                continue
            if not paused:
                cv2.imshow('centres', vis)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord('q'), 27):
                break
            if k == ord('p'):
                paused = not paused
            if k == ord('s'):
                fn = time.strftime('centres_%H%M%S.png')
                cv2.imwrite(fn, vis)
                print('saved', os.path.abspath(fn))
    finally:
        pipe.stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
