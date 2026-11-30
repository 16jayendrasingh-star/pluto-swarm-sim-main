#!/usr/bin/env python3
"""EMERGENCY DISARM: motors off on every Pluto NOW, without depending on the running ROS stack.

    ./kill.sh                         # all drones in hardware.yaml (fastest way: keep this ready in a terminal)
    python3 tools/emergency_disarm.py --ip 10.224.31.124 --ip 10.224.31.181
    python3 tools/emergency_disarm.py --hold      # keep sending disarm until Ctrl+C

Two independent paths run at the same time:
  1. DIRECT: its own TCP connection to each drone (port 23) streaming MSP_SET_RAW_RC with throttle 1000 and the
     ARM switch (AUX4) at the disarm value, 50 Hz, until the firmware reports DISARMED (MSP_STATUS) for 1 s.
     Works when the ROS nodes are frozen, crashed or on another ROS_DOMAIN_ID.
  2. ROS: publishes the operator kill on /swarm/arm_cmd (same message as the web page's KILL button) so the bridge
     latches the drones disarmed and stops streaming armed sticks. Sent on ROS_DOMAIN_ID and every --domain given.

The drone FALLS when disarmed. Use ./operator.sh land for a controlled landing when there is time.
"""
import argparse
import json
import os
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'swarm_v4'))
from swarm_v4.hardware import pluto_msp as msp  # noqa: E402

DEFAULT_CONFIG = os.path.join(HERE, '..', 'src', 'swarm_v4', 'config', 'hardware.yaml')


def drones_from_config(path):
    import yaml
    with open(path) as f:
        cfg = yaml.safe_load(f)
    rc = cfg.get('rc', {}) or {}
    out = []
    for did, d in (cfg.get('drones') or {}).items():
        if d and d.get('ip'):
            out.append((did, str(d['ip']), int(d.get('port', 23))))
    return out, rc


def disarm_frame(rc):
    return msp.set_raw_rc(1500, 1500, int(rc.get('idle_throttle', 1000)), 1500,
                          int(rc.get('aux1', 1500)), int(rc.get('aux2', 1000)), int(rc.get('aux3', 1200)),
                          int(rc.get('disarm_value', 1200)))


def direct_disarm(did, ip, port, frame, result, stop_evt, hold, max_s):
    t0 = time.time()
    confirmed_since = None
    sent = 0
    last_armed = None
    sock = None
    parser = msp.FrameParser()
    while not stop_evt.is_set() and (hold or time.time() - t0 < max_s):
        if sock is None:
            try:
                sock = socket.create_connection((ip, port), timeout=0.5)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.settimeout(0.005)
            except OSError:
                sock = None
                time.sleep(0.05)
                continue
        try:
            sock.sendall(frame)
            sent += 1
            if sent % 5 == 0:
                sock.sendall(msp.request(msp.MSP_STATUS))
            try:
                data = sock.recv(4096)
                for _, cmd, payload in parser.feed(data):
                    if cmd == msp.MSP_STATUS:
                        last_armed = msp.decode_status(payload).armed
            except socket.timeout:
                pass
        except OSError:
            try:
                sock.close()
            except OSError:
                pass
            sock = None
            continue
        now = time.time()
        if last_armed is False:
            confirmed_since = confirmed_since or now
            if not hold and now - confirmed_since >= 1.0 and now - t0 >= 2.0:
                break
        else:
            confirmed_since = None
        time.sleep(0.02)
    if sock is not None:
        sock.close()
    result[did] = {'ip': ip, 'frames_sent': sent, 'firmware_armed': last_armed,
                   'confirmed_disarmed': confirmed_since is not None}
    print(f'  {did} {ip}: ' + ('DISARMED (confirmed)' if confirmed_since is not None else
                               'NO REPLY - check it!' if last_armed is None else 'STILL ARMED - PULL THE BATTERY')
          + f'  after {time.time() - t0:.1f}s', flush=True)


def ros_kill(drone_ids, domains):
    """Publish the operator kill on each domain (in a child process per domain: rclpy binds one domain per process)."""
    msg = json.dumps({'drones': {d: False for d in drone_ids}, 'source': 'emergency_disarm',
                      'reason': 'OPERATOR_KILL'})
    code = (
        'import rclpy,sys,time\nfrom std_msgs.msg import String\nrclpy.init()\n'
        'n=rclpy.create_node("emergency_disarm")\np=n.create_publisher(String,"/swarm/arm_cmd",10)\n'
        'm=String();m.data=sys.argv[1]\nt=time.time()\n'
        'while time.time()-t<2.0:\n p.publish(m);rclpy.spin_once(n,timeout_sec=0.05)\n'
        'n.destroy_node();rclpy.shutdown()\n')
    import subprocess
    procs = []
    for dom in domains:
        env = dict(os.environ, ROS_DOMAIN_ID=str(dom))
        try:
            procs.append(subprocess.Popen([sys.executable, '-c', code, msg], env=env,
                                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        except OSError:
            pass
    return procs


def main():
    ap = argparse.ArgumentParser(description='Disarm every Pluto immediately (direct TCP + ROS kill).')
    ap.add_argument('--config', default=os.environ.get('SWARM_HARDWARE_CONFIG', DEFAULT_CONFIG))
    ap.add_argument('--ip', action='append', default=[], help='drone IP (repeatable); overrides the config list')
    ap.add_argument('--domain', action='append', type=int, default=[],
                    help='extra ROS_DOMAIN_ID to send the ROS kill on (repeatable)')
    ap.add_argument('--no-ros', action='store_true', help='direct TCP only')
    ap.add_argument('--hold', action='store_true', help='keep sending disarm until Ctrl+C')
    ap.add_argument('--max-seconds', type=float, default=10.0)
    a = ap.parse_args()

    rc = {}
    drones = []
    try:
        drones, rc = drones_from_config(a.config)
    except Exception as e:  # never let a config problem stop a kill
        print(f'(config not read: {e})')
    if a.ip:
        drones = [(f'IP{i + 1}', ip.rsplit(':', 1)[0], int(ip.rsplit(':', 1)[1]) if ':' in ip else 23)
                  for i, ip in enumerate(a.ip)]
    if not drones:
        print('no drone IPs: pass --ip'); return 2
    frame = disarm_frame(rc)

    print('*** EMERGENCY DISARM ***  ' + '  '.join(f'{d}={ip}' for d, ip, _ in drones), flush=True)
    stop_evt = threading.Event()
    result = {}
    threads = [threading.Thread(target=direct_disarm, args=(d, ip, p, frame, result, stop_evt, a.hold, a.max_seconds),
                                daemon=True) for d, ip, p in drones]
    for t in threads:
        t.start()
    procs = []
    if not a.no_ros:
        domains = sorted({int(os.environ.get('ROS_DOMAIN_ID', '0') or 0), *a.domain})
        procs = ros_kill([d for d, _, _ in drones if d.startswith('D')], domains)
    try:
        for t in threads:
            t.join()
    except KeyboardInterrupt:
        stop_evt.set()
        for t in threads:
            t.join(1.0)
    for p in procs:
        try:
            p.wait(timeout=3)
        except Exception:
            p.kill()
    ok = all(result.get(d, {}).get('confirmed_disarmed') for d, _, _ in drones)
    print('ALL DISARMED' if ok else '!!! NOT ALL CONFIRMED: check the drones above / pull the battery')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
