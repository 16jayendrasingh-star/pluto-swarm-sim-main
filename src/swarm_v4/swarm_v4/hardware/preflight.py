"""Stand-alone hardware check (no ROS, never arms): config, camera calibration, and every drone's link.

  ros2 run swarm_v4 hw_preflight                          # packaged hardware.yaml (or SWARM_HARDWARE_CONFIG)
  ros2 run swarm_v4 hw_preflight --config my.yaml --seconds 3
  ros2 run swarm_v4 hw_preflight --watch                  # keep printing attitude / heading / altitude

Use --watch with the propellers OFF to check the sign conventions by hand: tilt a drone right (roll should go
positive), nose up (pitch), and turn it counter-clockwise seen from above (the firmware heading should DEcrease if
heading.imu_sign is -1). Exit code 0 = everything reachable, 1 = a check failed, 2 = the config itself is invalid.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

from . import camera_model as CM
from .config import DRONES_ENV, SKIP_CALIBRATION_ENV, HardwareConfigError, load_hardware_config, selected_drones
from .pluto_link import PlutoLink


def check(cfg: dict, seconds: float = 2.5, watch: bool = False, out=print) -> bool:
    ok = True
    cam = cfg['camera']
    if cam['calibration_file']:
        try:
            intr = CM.load_intrinsics(cam['calibration_file'])
            out(f'[ ok ] camera calibration {intr.width}x{intr.height}, fx={intr.fx:.1f}, '
                f'hfov={CM.hfov_deg(intr):.1f} deg')
            want = (cam['request_width'], cam['request_height'])
            try:
                CM.scale_intrinsics(intr, *want)
            except CM.CalibrationError as exc:
                ok = False
                out(f'[FAIL] {exc}')
        except CM.CalibrationError as exc:
            ok = False
            out(f'[FAIL] {exc}')
    elif cam['allow_nominal_intrinsics']:
        out(f'[warn] no camera calibration: nominal {cam["nominal_hfov_deg"]} deg lens model')
    else:
        ok = False
        out('[FAIL] camera.calibration_file is not set')

    links = {}
    for d, entry in cfg['drones'].items():
        if not entry['ip']:
            ok = False
            out(f'[FAIL] {d}: no ip configured')
            continue
        links[d] = PlutoLink(d, entry['ip'], entry['port'], cfg)
        links[d].start()
    try:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            time.sleep(0.1)
        for d, link in links.items():
            s = link.snapshot()
            where = f'{cfg["drones"][d]["ip"]}:{cfg["drones"][d]["port"]}'
            if not s.connected:
                ok = False
                out(f'[FAIL] {d} {where}: cannot connect ({s.last_error})')
            elif not s.link_ok:
                ok = False
                out(f'[FAIL] {d} {where}: connected but no telemetry replies')
            else:
                batt = '-' if s.voltage_v is None else f'{s.voltage_v:.2f} V'
                low = s.voltage_v is not None and s.voltage_v / cfg['telemetry']['cells'] < 3.6
                out(f'[{"warn" if low else " ok "}] {d} {where}: rtt {1e3 * (s.rtt_s or 0):.0f} ms, battery {batt}'
                    f'{" (LOW)" if low else ""}, firmware armed={s.fw_armed}, '
                    f'heading {s.heading_deg}, altitude {s.altitude_m}')
                if s.fw_armed:
                    ok = False
                    out(f'[FAIL] {d}: the firmware reports ARMED before the mission started')
        while watch:
            time.sleep(0.5)
            parts = []
            for d, link in links.items():
                s = link.snapshot()
                if s.roll_rad is None:
                    parts.append(f'{d} --')
                else:
                    parts.append(f'{d} roll {math.degrees(s.roll_rad):+6.1f} pitch {math.degrees(s.pitch_rad):+6.1f} '
                                 f'head {s.heading_deg:5.0f} alt {s.altitude_m if s.altitude_m is not None else 0:+.2f}')
            out(' | '.join(parts))
    except KeyboardInterrupt:
        pass
    finally:
        for link in links.values():
            link.stop(action='disarm')
    return ok


def main(argv=None):
    ap = argparse.ArgumentParser(description='Check the hardware config, camera calibration and drone links')
    ap.add_argument('--config', default='', help='hardware.yaml (default: SWARM_HARDWARE_CONFIG or the packaged one)')
    ap.add_argument('--seconds', type=float, default=2.5, help='how long to listen to each drone')
    ap.add_argument('--watch', action='store_true', help='keep printing attitude / heading (Ctrl+C to stop)')
    ap.add_argument('--skip-calibration', action='store_true',
                    help='accept a missing camera calibration file (nominal lens model; TEST USE)')
    ap.add_argument('--drones', default=None,
                    help='check only these drones of the config, comma list (e.g. D1); default: env SWARM_HARDWARE_DRONES')
    args = ap.parse_args(argv)
    if args.drones is not None:
        os.environ[DRONES_ENV] = ','.join(selected_drones(args.drones))
    if args.skip_calibration:
        os.environ[SKIP_CALIBRATION_ENV] = '1'
    try:
        cfg = load_hardware_config(args.config, require_complete=True)
    except HardwareConfigError as exc:
        print(exc)
        return 2
    print(f'hardware config: {cfg["_path"]}')
    ok = check(cfg, args.seconds, args.watch)
    print('PREFLIGHT ' + ('OK' if ok else 'FAILED'))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
