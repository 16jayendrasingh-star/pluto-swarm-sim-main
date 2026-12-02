#!/usr/bin/env python3
"""Run the D455f ArUco tracker on WINDOWS (camera plugged in there) and stream its results to the Ubuntu swarm stack.

    Windows                                                 Ubuntu (WSL)
    d455f_aruco_localization.py (unchanged)  --TCP JSON-->  d455_bridge_node (vision:=d455)  -> v4 estimator ...
       colour + stereo depth, floor frame                     127.0.0.1:8091 (WSL localhost forwarding)

The tracker is imported from its own folder and run exactly as written; this file only adds a telemetry callback
that forwards each frame's fresh measurements. One JSON object per line:
  {"send_unix", "capture_unix", "world_valid", "calibration", "timestamp_source",
   "markers": [{"id", "status", "observed", "predicted", "position_m", "depth_confirmed", "pose_quality",
                "quaternion_xyzw" | null, "pose_covariance" (6x6) | null, "sigma_m"}]}
Sending never blocks the tracker: a background thread sends the newest frames and reconnects on its own.

  python d455_windows_sender.py [--tracker-dir DIR] [--host 127.0.0.1] [--port 8091] -- <tracker flags>
Tracker flags used for the swarm (run_d455_windows.ps1 passes them): --output-mode raw --long-range
  --floor-height-hint 2.77 --marker-sizes S S S S --mount-default 0 0 0 0 0 -0.02
"""
import argparse
import json
import math
import os
import queue
import socket
import sys
import threading
import time

# <repo>/d455f_aruco/d455f_aruco_ros2, found from this file's location (2026-12-03, portable; was a fixed WSL user path).
# Override with --tracker-dir or D455_TRACKER_DIR (e.g. \\wsl.localhost\Ubuntu-24.04\home\<user>\...\d455f_aruco_ros2).
DEFAULT_TRACKER = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'd455f_aruco', 'd455f_aruco_ros2')


def clean(v):
    """JSON-safe: numpy -> python, NaN/inf -> None."""
    if v is None:
        return None
    if hasattr(v, 'tolist'):
        v = v.tolist()
    if isinstance(v, (list, tuple)):
        return [clean(x) for x in v]
    if isinstance(v, float):
        return v if math.isfinite(v) else None
    if isinstance(v, (bool, int, str)):
        return v
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return str(v)


def frame_message(event):
    world = bool(event.get('world_valid'))
    markers = []
    for r in event.get('drones') or ():
        pos = r.get('position_m') if world else None
        observed = bool(pos is not None and r.get('verified') and not r.get('predicted'))
        fresh_attitude = bool(observed and r.get('mount_configured') and r.get('orientation_valid'))
        markers.append({
            'id': int(r['id']), 'status': r.get('status'), 'observed': observed,
            'predicted': bool(r.get('predicted')), 'position_m': clean(pos),
            'depth_confirmed': bool(r.get('depth_confirmed')), 'pose_quality': r.get('pose_quality'),
            'quaternion_xyzw': clean(r.get('quaternion_xyzw')) if fresh_attitude else None,
            'pose_covariance': clean(r.get('pose_covariance')) if observed else None,
            # 3x3, present even when the attitude is ambiguous (pose_covariance then is not): without it the
            # converter fell back to a cautious 3 cm and the estimate sat at the controller's 6 cm limit
            'position_covariance': clean(r.get('position_covariance_m2')) if observed else None,
            'sigma_m': clean(r.get('sigma_m')),
        })
    return {'send_unix': time.time(),
            'capture_unix': clean(event.get('capture_timestamp_unix_s', event.get('timestamp_unix_s'))),
            'world_valid': world, 'calibration': str(event.get('calibration')),
            'timestamp_source': event.get('timestamp_source'), 'markers': markers}


class Sender:
    def __init__(self, host, port):
        self.addr = (host, port)
        self.q = queue.Queue(maxsize=30)
        self.sent = self.dropped = 0
        self.connected = False
        threading.Thread(target=self._run, name='swarm-sender', daemon=True).start()

    def offer(self, msg):
        line = (json.dumps(msg, allow_nan=False) + '\n').encode()
        try:
            self.q.put_nowait(line)
        except queue.Full:                 # receiver slow / away: drop the oldest, keep the newest
            try:
                self.q.get_nowait()
                self.dropped += 1
            except queue.Empty:
                pass
            self.q.put_nowait(line)

    def _run(self):
        while True:
            try:
                with socket.create_connection(self.addr, timeout=2.0) as s:
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    self.connected = True
                    print(f'[sender] connected to Ubuntu {self.addr[0]}:{self.addr[1]}', flush=True)
                    while True:
                        s.sendall(self.q.get())
                        self.sent += 1
            except OSError as exc:
                if self.connected:
                    print(f'[sender] connection lost ({exc}); retrying', flush=True)
                self.connected = False
                time.sleep(1.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--tracker-dir', default=os.environ.get('D455_TRACKER_DIR', DEFAULT_TRACKER))
    ap.add_argument('--host', default='127.0.0.1', help='where d455_bridge_node listens (WSL: 127.0.0.1)')
    ap.add_argument('--port', type=int, default=8091)
    args, tracker_argv = ap.parse_known_args()
    if tracker_argv and tracker_argv[0] == '--':
        tracker_argv = tracker_argv[1:]
    if not os.path.isfile(os.path.join(args.tracker_dir, 'd455f_aruco_localization.py')):
        sys.exit(f'tracker not found in {args.tracker_dir} (use --tracker-dir)')
    sys.path.insert(0, args.tracker_dir)
    # The tracker checks DISPLAY (a Linux variable) before opening its window; Windows always has a desktop.
    if '--headless' not in tracker_argv:
        os.environ.setdefault('DISPLAY', 'windows-desktop')
    if not any(a == '--log-dir' for a in tracker_argv):
        tracker_argv += ['--log-dir', os.path.join(os.environ.get('LOCALAPPDATA', '.'), 'pluto-swarm', 'tracker-logs')]
    import d455f_aruco_localization as loc

    sender = Sender(args.host, args.port)
    last_report = [time.time()]
    delays = []                       # capture -> handed to this callback [s]: tracker processing + its UI loop

    def on_telemetry(event):
        msg = frame_message(event)
        sender.offer(msg)
        if msg['capture_unix'] is not None:
            delays.append(msg['send_unix'] - msg['capture_unix'])
        now = time.time()
        if now - last_report[0] >= 5.0:
            last_report[0] = now
            d = sorted(delays)
            delays.clear()
            lag = (f' | capture->sender median {1000 * d[len(d) // 2]:.0f} ms, worst {1000 * d[-1]:.0f} ms'
                   + ('  <-- SLOW (estimator drops > 350 ms; try -Headless)' if d and d[len(d) // 2] > 0.12 else '')
                   if d else '')
            print(f'[sender] {"connected" if sender.connected else "NOT connected (is the Ubuntu launch running?)"}'
                  f' | sent {sender.sent} | dropped {sender.dropped}{lag}', flush=True)

    print(f'[sender] tracker {args.tracker_dir}\n[sender] tracker flags: {" ".join(tracker_argv)}', flush=True)
    return loc.main(tracker_argv, on_telemetry=on_telemetry)


if __name__ == '__main__':
    raise SystemExit(main())
