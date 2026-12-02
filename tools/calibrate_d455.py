#!/usr/bin/env python3
"""Calibrate the overhead RealSense D455/D455f for the hardware mission (no checkerboard needed).

Measures, with the camera in its flight mount:
  1. LENS     the factory calibration of the RGB camera at the browser's mode (default 1280x720), converted to the
              OpenCV model the swarm reads (fx, fy, cx, cy, k1, k2, p1, p2, k3)  -> a calibration YAML file
  2. HEIGHT   distance from the RGB lens to the floor plane, fitted to thousands of depth points
              -> camera.mount_height_m
  3. TILT     how far the optical axis leans from straight down -> camera.mount_tilt_deg [about image x, about image y]

Runs where the camera is plugged in (Windows: needs `pip install pyrealsense2 numpy`). Close every program using
the camera first (the swarm browser tab, Windows Camera, RealSense Viewer). Keep the floor in view mostly clear;
the plane fit ignores small objects such as a drone.

  python calibrate_d455.py --out d455_rgb_1280x720.yaml
  python calibrate_d455.py --width 1280 --height 720 --seconds 4 --out <file>

Prints the hardware.yaml values; it never edits hardware.yaml itself.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

try:
    import pyrealsense2 as rs
except ImportError:
    sys.exit('pyrealsense2 is not installed here:  python -m pip install pyrealsense2 numpy')


def opencv_distortion(intr, width, height):
    """Least-squares OpenCV (k1, k2, p1, p2, k3) that reproduces the SDK's own projection of this stream.

    The SDK may use a model OpenCV does not have (e.g. inverse Brown-Conrady); instead of copying coefficients we
    sample the SDK's projection over the whole image and fit the forward OpenCV model, which is linear in its
    coefficients once fx, fy, cx, cy are fixed. Returns (coefficients, max residual px, rms residual px).
    """
    xs, ys, A, b = [], [], [], []
    for v in np.linspace(0, height - 1, 25):
        for u in np.linspace(0, width - 1, 40):
            p = rs.rs2_deproject_pixel_to_point(intr, [float(u), float(v)], 1.0)   # SDK inverse model
            x, y = p[0] / p[2], p[1] / p[2]
            pu, pv = rs.rs2_project_point_to_pixel(intr, [x, y, 1.0])               # SDK forward model
            xd, yd = (pu - intr.ppx) / intr.fx, (pv - intr.ppy) / intr.fy
            r2 = x * x + y * y
            A.append([x * r2, x * r2 * r2, 2 * x * y, r2 + 2 * x * x, x * r2 ** 3]); b.append(xd - x)
            A.append([y * r2, y * r2 * r2, r2 + 2 * y * y, 2 * x * y, y * r2 ** 3]); b.append(yd - y)
            xs.append((x, y)); ys.append((pu, pv))
    A, b = np.asarray(A), np.asarray(b)
    coef, *_ = np.linalg.lstsq(A, b, rcond=None)
    k1, k2, p1, p2, k3 = coef
    res = []
    for (x, y), (pu, pv) in zip(xs, ys):
        r2 = x * x + y * y
        rad = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
        xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        res.append(math.hypot(xd * intr.fx + intr.ppx - pu, yd * intr.fy + intr.ppy - pv))
    res = np.asarray(res)
    return [float(k1), float(k2), float(p1), float(p2), float(k3)], float(res.max()), float(np.sqrt((res ** 2).mean()))


def fit_floor(points, iters=400, tol=0.015, rng=np.random.default_rng(0)):
    """RANSAC plane, then a least-squares refit on its inliers. Returns (unit normal towards the camera, d, inliers)."""
    best = None
    n_pts = len(points)
    for _ in range(iters):
        a, b_, c = points[rng.choice(n_pts, 3, replace=False)]
        n = np.cross(b_ - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        d = -n @ a
        inl = np.abs(points @ n + d) < tol
        if best is None or inl.sum() > best[2].sum():
            best = (n, d, inl)
    n, d, inl = best
    for _ in range(3):                                   # refine on inliers, re-select
        P = points[inl]
        centroid = P.mean(axis=0)
        _, _, vt = np.linalg.svd(P - centroid)
        n = vt[2]
        d = -n @ centroid
        inl = np.abs(points @ n + d) < tol
    if d < 0:                                            # orient: camera origin on the positive side
        n, d = -n, -d
    return n, d, inl


def tilt_from_normal(n_up):
    """mount_tilt_deg [tx, ty] such that camera_model.mount_pose's rot_vec([tx, ty, 0]) @ NADIR maps world up onto n_up.

    World up seen from a camera pointing straight down is (0, 0, -1) in camera coordinates. The rotation taking
    a = (0, 0, -1) onto b = n_up about an axis with no z part is exactly rotation vector angle * (by, -bx, 0) / |...|.
    """
    bx, by, bz = n_up
    s = math.hypot(bx, by)
    if s < 1e-12:
        return 0.0, 0.0
    angle = math.acos(max(-1.0, min(1.0, -bz)))
    return math.degrees(angle * by / s), math.degrees(-angle * bx / s)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--width', type=int, default=1280, help='RGB width the browser uses (camera.request_width)')
    ap.add_argument('--height', type=int, default=720, help='RGB height the browser uses (camera.request_height)')
    ap.add_argument('--seconds', type=float, default=4.0, help='depth averaging time')
    ap.add_argument('--out', required=True, help='calibration YAML to write')
    ap.add_argument('--json', help='also write all results here as JSON')
    a = ap.parse_args()

    ctx = rs.context()
    devs = ctx.query_devices()
    if len(devs) == 0:
        sys.exit('No RealSense camera found. Is it plugged in, and closed in every other program (browser tab too)?')
    dev = devs[0]
    name, serial = dev.get_info(rs.camera_info.name), dev.get_info(rs.camera_info.serial_number)
    print(f'camera: {name}  serial {serial}  firmware {dev.get_info(rs.camera_info.firmware_version)}')

    try:
        usb = dev.get_info(rs.camera_info.usb_type_descriptor)
    except RuntimeError:
        usb = '?'
    print(f'USB link: {usb}' + ('   <-- USB 2: use a USB 3 (SuperSpeed) cable/port for full frame rates'
                               if usb.startswith('2') else ''))
    # colour must be exactly the browser's mode (the lens values belong to it); depth only feeds the floor fit,
    # so try combinations from best to the ones a USB 2 link can carry
    pipe, prof, last_err = rs.pipeline(), None, None
    for c_fps, (dw, dh, d_fps) in ((15, (848, 480, 15)), (15, (640, 480, 15)), (10, (848, 480, 10)),
                                   (5, (848, 480, 5)), (5, (640, 480, 5))):
        cfg = rs.config()
        cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, a.width, a.height, rs.format.bgr8, c_fps)
        cfg.enable_stream(rs.stream.depth, dw, dh, rs.format.z16, d_fps)
        try:
            prof = pipe.start(cfg)
            print(f'streams: colour {a.width}x{a.height}@{c_fps}  depth {dw}x{dh}@{d_fps}')
            break
        except RuntimeError as exc:
            last_err = exc
    if prof is None:
        sys.exit(f'Could not start the camera at {a.width}x{a.height}: {last_err}\n'
                 'Close the browser tab / other camera programs and try again.')
    try:
        depth_sensor = prof.get_device().first_depth_sensor()
        scale = depth_sensor.get_depth_scale()
        if depth_sensor.supports(rs.option.emitter_enabled):
            depth_sensor.set_option(rs.option.emitter_enabled, 1)
        color_prof = prof.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color_prof.get_intrinsics()
        align = rs.align(rs.stream.color)
        for _ in range(30):                                # let auto-exposure settle
            pipe.wait_for_frames()
        stack = []
        t_end = time.time() + a.seconds
        while time.time() < t_end:
            fr = align.process(pipe.wait_for_frames())
            d = fr.get_depth_frame()
            if d:
                stack.append(np.asanyarray(d.get_data()).astype(np.float32) * scale)
    finally:
        pipe.stop()

    # --- 1. lens
    dist, res_max, res_rms = opencv_distortion(intr, a.width, a.height)
    hfov = math.degrees(2 * math.atan(a.width / (2 * intr.fx)))
    print(f'\nLENS  {a.width}x{a.height}  fx {intr.fx:.2f}  fy {intr.fy:.2f}  cx {intr.ppx:.2f}  cy {intr.ppy:.2f}  '
          f'hfov {hfov:.1f} deg')
    print(f'      SDK model {intr.model}  coeffs {[round(c, 5) for c in intr.coeffs]}')
    print(f'      OpenCV k1,k2,p1,p2,k3 = {[round(c, 6) for c in dist]}  (fit residual max {res_max:.3f} px, '
          f'rms {res_rms:.3f} px)')
    with open(a.out, 'w', encoding='utf-8') as f:
        f.write(f'# RealSense {name} serial {serial}: factory RGB intrinsics at {a.width}x{a.height}\n'
                f'# written by tools/calibrate_d455.py {time.strftime("%Y-%m-%d %H:%M")}; OpenCV distortion fitted to the '
                f'SDK model (residual max {res_max:.3f} px)\n'
                f'image_width: {a.width}\nimage_height: {a.height}\n'
                f'camera_matrix:\n  rows: 3\n  cols: 3\n'
                f'  data: [{intr.fx:.6f}, 0.0, {intr.ppx:.6f}, 0.0, {intr.fy:.6f}, {intr.ppy:.6f}, 0.0, 0.0, 1.0]\n'
                f'distortion_coefficients:\n  rows: 1\n  cols: 5\n'
                f'  data: [{", ".join(f"{c:.8f}" for c in dist)}]\n')
    print(f'      written: {a.out}')

    # --- 2/3. floor plane in the RGB optical frame (depth aligned to colour)
    if len(stack) < 5:
        sys.exit('too few depth frames')
    depth = np.median(np.stack(stack), axis=0)
    valid_frac = float((depth > 0.2).mean())
    pts = []
    step = max(4, a.width // 160)
    for v in range(0, a.height, step):
        for u in range(0, a.width, step):
            z = float(depth[v, u])
            if 0.3 < z < 8.0:
                pts.append(rs.rs2_deproject_pixel_to_point(intr, [float(u), float(v)], z))
    pts = np.asarray(pts)
    if len(pts) < 300:
        sys.exit(f'only {len(pts)} valid depth points ({100 * valid_frac:.0f}% of the image): is the floor in view? '
                 'Very dark or shiny floors return little depth.')
    n, d, inl = fit_floor(pts)
    resid = np.abs(pts[inl] @ n + d)
    tx, ty = tilt_from_normal(n)
    off_axis = math.degrees(math.acos(max(-1.0, min(1.0, -n[2]))))
    centre_ray = np.array([0.0, 0.0, 1.0])
    along_axis = d / max(1e-6, -(n @ centre_ray))       # distance from the lens to the floor along the optical axis
    print(f'\nFLOOR {len(pts)} depth points ({100 * valid_frac:.0f}% of the image has depth), '
          f'{100 * inl.mean():.0f}% on the floor plane, plane noise {1000 * resid.std():.1f} mm')
    print(f'      lens height above the floor (perpendicular): {d:.3f} m')
    print(f'      optical axis is {off_axis:.2f} deg from straight down  (distance along the axis {along_axis:.3f} m)')
    if inl.mean() < 0.5:
        print('      WARNING: less than half the points lie on one plane; clear the floor and run again')

    print('\n=== put these in hardware.yaml (camera:) ===')
    print(f"  calibration_file: {os.path.basename(a.out)}      # file name only: resolved next to the hardware yaml "
          f"(put the file in src/swarm_v4/config/; an absolute path also works but is not portable)")
    print(f'  mount_height_m: {d:.3f}')
    print(f'  mount_tilt_deg: [{tx:.2f}, {ty:.2f}]')
    print('  (mount_x_m / mount_y_m / mount_yaw_deg are NOT measured here: they place the camera relative to the '
          'arena centre)')
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump({'camera': name, 'serial': serial, 'width': a.width, 'height': a.height,
                       'fx': intr.fx, 'fy': intr.fy, 'cx': intr.ppx, 'cy': intr.ppy, 'sdk_model': str(intr.model),
                       'sdk_coeffs': list(intr.coeffs), 'opencv_dist': dist, 'dist_fit_max_px': res_max,
                       'hfov_deg': hfov, 'floor_normal_cam': n.tolist(), 'mount_height_m': d,
                       'mount_tilt_deg': [tx, ty], 'off_axis_deg': off_axis, 'floor_points': len(pts),
                       'floor_inlier_frac': float(inl.mean()), 'plane_noise_m': float(resid.std()),
                       'depth_valid_frac': valid_frac}, f, indent=2)


if __name__ == '__main__':
    main()
