"""Hardware bench without hardware: fake Pluto drones + a fake "browser" that uploads synthetic camera frames.

It lets the complete hardware launch run on one PC, closed loop:

    hw_bench (this) ── MSP/TCP ──> pluto_bridge_node          (mock drones answer like MagisV2)
    hw_bench (this) ── HTTP JPEG ─> hw_vision_node            (frames rendered from the mock drones' positions)

  terminal 1:  ros2 run swarm_v4 hw_bench --write-config /tmp/bench_hardware.yaml
  terminal 2:  ros2 launch swarm_v4 hardware_mission.launch.py hardware_config:=/tmp/bench_hardware.yaml dry_run:=false

What it proves: the ROS wiring, the protocol, timing paths and failsafe plumbing. What it does NOT prove: anything
about real flight dynamics, the real lens, Wi-Fi, or the RC sign conventions of a real Pluto (the mock simply
follows the simulator's conventions).
"""
from __future__ import annotations

import argparse
import http.client
import math
import sys
import time

import cv2
import numpy as np

from . import camera_model as CM
from .config import build_config
from .mock_pluto import MockPluto
from .mono_perception import render_scene

DEFAULT_STARTS = [(-0.75, -0.45, 0.4), (0.75, -0.45, 2.0), (-0.75, 0.45, -1.2), (0.75, 0.45, 3.0),
                  (0.0, 0.0, 0.0), (0.0, -0.6, 1.0), (0.0, 0.6, -2.0), (-0.4, 0.0, 0.5), (0.4, 0.0, 2.5),
                  (-1.0, 0.0, 1.5)]


def bench_config(count: int, base_port: int, http_port: int, width: int, height: int) -> dict:
    return {
        'drones': {f'D{k + 1}': {'ip': '127.0.0.1', 'port': base_port + k, 'marker_id': k} for k in range(count)},
        'camera': {'http_host': '127.0.0.1', 'http_port': http_port, 'allow_nominal_intrinsics': True,
                   'request_width': width, 'request_height': height},
        # the bench renders with exactly the camera model the perception uses: no calibration error to budget for
        'perception': {'calib_sigma_xy_m': 0.005, 'calib_sigma_z_m': 0.005},
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description='Mock drones + synthetic camera frames for the hardware launch')
    ap.add_argument('--count', type=int, default=4)
    ap.add_argument('--base-port', type=int, default=2301)
    ap.add_argument('--http-port', type=int, default=8080, help='port of hw_vision_node')
    ap.add_argument('--width', type=int, default=1920)
    ap.add_argument('--height', type=int, default=1080)
    ap.add_argument('--fps', type=float, default=20.0)
    ap.add_argument('--latency', type=float, default=0.08, help='simulated capture -> upload delay [s]')
    ap.add_argument('--noise', type=float, default=3.0, help='image noise, grey levels (1 sigma)')
    ap.add_argument('--write-config', default='', help='write the matching hardware.yaml here')
    ap.add_argument('--seconds', type=float, default=0.0, help='stop after this long (0 = until Ctrl+C)')
    args = ap.parse_args(argv)
    if not 1 <= args.count <= len(DEFAULT_STARTS):
        ap.error(f'--count must be 1..{len(DEFAULT_STARTS)}')

    data = bench_config(args.count, args.base_port, args.http_port, args.width, args.height)
    cfg = build_config(data, require_complete=True)
    if args.write_config:
        import yaml
        with open(args.write_config, 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False)
        print(f'bench hardware config written to {args.write_config}', flush=True)

    intr = CM.nominal_intrinsics(args.width, args.height, float(cfg['camera']['nominal_hfov_deg']))
    cam = CM.build_camera(cfg, intr, nominal=True)
    starts = DEFAULT_STARTS[:args.count]
    drones = []
    for k, (x, y, yaw) in enumerate(starts):
        d = MockPluto('127.0.0.1', args.base_port + k, heading_deg=37.0 * k + 15.0).start()
        d.yaw_map_rad = yaw
        drones.append(d)
    print('mock drones: ' + ', '.join(f'D{k + 1}:{d.port}' for k, d in enumerate(drones)), flush=True)

    period = 1.0 / args.fps
    rng = np.random.default_rng(0)
    conn, sent, failed, seq = None, 0, 0, 0
    t_end = time.monotonic() + args.seconds if args.seconds > 0 else None
    next_print = time.monotonic() + 2.0
    try:
        while t_end is None or time.monotonic() < t_end:
            t0 = time.monotonic()
            t_capture = time.time()
            scene = {k: (starts[k][0] + d.x, starts[k][1] + d.y, d.z, d.yaw_map_rad) for k, d in enumerate(drones)}
            img = render_scene(cam, cfg, scene)
            # sensor noise: a real camera never delivers two identical frames (the supervisor treats bit-identical
            # fixes as a frozen camera)
            cv2.add(img, rng.normal(0.0, args.noise, img.shape).astype(np.int16), img, dtype=cv2.CV_8U)
            ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 85])
            time.sleep(max(0.0, args.latency - (time.monotonic() - t0)))
            try:
                if conn is None:
                    conn = http.client.HTTPConnection('127.0.0.1', args.http_port, timeout=2)
                conn.request('POST', f'/frame?seq={seq}&t={t_capture:.4f}&err=0.001&w={args.width}&h={args.height}',
                             body=jpg.tobytes(), headers={'Content-Type': 'image/jpeg'})
                r = conn.getresponse()
                r.read()
                sent += r.status == 204
                failed += r.status != 204
            except (OSError, http.client.HTTPException):
                failed += 1
                if conn is not None:
                    conn.close()
                conn = None
            seq += 1
            if time.monotonic() >= next_print:
                next_print += 2.0
                print(f'frames sent {sent} failed {failed} | ' + ' | '.join(
                    f'D{k + 1} {"ARM" if d.armed else "off"} ({starts[k][0] + d.x:+.2f},{starts[k][1] + d.y:+.2f},'
                    f'{d.z:.2f}) thr={d.rc[2]}' for k, d in enumerate(drones)), flush=True)
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        for d in drones:
            d.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
