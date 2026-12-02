#!/usr/bin/env python3
"""Battery voltage of every Pluto on the Wi-Fi (READ-ONLY: asks for status/battery, never sends RC or arm).

    ./battery.sh                  # the drones in hardware.yaml, all at once (~1 s)
    ./battery.sh --scan           # ALSO scan the PC's Wi-Fi subnet for other Plutos (TCP port 23; slow, ~20 s)
    ./battery.sh --ip 10.224.31.170 --ip 10.224.31.124     # only these
    ./battery.sh --watch          # repeat every 5 s (Ctrl+C to stop)

Run it only with NO mission launch running (project rule). A Pluto does answer a second connection (2026-12-02 06:31,
during a launch), so 'busy' is not a safe indicator. Verdict per drone (resting): >= 3.75 V/cell OK to fly, 3.60-3.75 LOW (one short hover at most), < 3.60 CHARGE.
"""
import argparse
import ipaddress
import os
import socket
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'swarm_v4'))
from swarm_v4.hardware import pluto_msp as msp  # noqa: E402

DEFAULT_CONFIG = os.path.join(HERE, '..', 'src', 'swarm_v4', 'config', 'hardware.yaml')


def config_drones(path):
    """{ip: 'D1 (marker 2)'} from hardware.yaml (never fails the check)."""
    try:
        import yaml
        with open(path) as f:
            cfg = yaml.safe_load(f)
        cells = int((cfg.get('telemetry') or {}).get('cells', 1) or 1)
        names = {str(d['ip']): f"{k} (marker {d.get('marker_id')})" for k, d in (cfg.get('drones') or {}).items()
                 if d and d.get('ip')}
        return names, cells
    except Exception:  # noqa: BLE001
        return {}, 1


def local_subnet():
    """The Wi-Fi subnet of this PC, e.g. 10.224.31.0/24 (None if not found)."""
    try:
        out = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True, text=True).stdout
    except OSError:
        return None
    for line in out.splitlines():
        parts = line.split()
        if len(parts) > 3 and not parts[1].startswith(('lo', 'docker', 'br-', 'veth')):
            return ipaddress.ip_interface(parts[3]).network
    return None


def port_open(ip, timeout=1.0):
    # 2 tries x 2.5 s: on a busy hotspot the first connect to a Pluto often times out (2026-11-29)
    for _ in range(2):
        try:
            with socket.create_connection((ip, 23), timeout=2.5):
                return True
        except OSError:
            continue
    return False


def read_drone(ip, tries=2):
    """(volts per cell or None, armed or None, note). ip may be 'host' or 'host:port'.
    2026-12-02 (tag battfast): connect timeout 4 s x 3 -> 1.5 s x 2, stop after 3 readings (was 8, up to 4 s)."""
    host, _, port = ip.partition(':')
    sock, err = None, None
    for _ in range(tries):
        try:
            sock = socket.create_connection((host, int(port or 23)), timeout=1.5)
            break
        except OSError as e:
            err = e
    if sock is None:
        return None, None, f'not reachable ({err})'
    sock.settimeout(0.2)
    parser, volts, armed, t0 = msp.FrameParser(), [], None, time.time()
    try:
        while time.time() - t0 < 2.0 and len(volts) < 3:
            sock.sendall(msp.request(msp.MSP_ANALOG))
            sock.sendall(msp.request(msp.MSP_STATUS))
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            for direction, cmd, payload in parser.feed(data):
                if direction != '>':
                    continue
                if cmd == msp.MSP_ANALOG:
                    volts.append(msp.decode_analog(payload).voltage_v)
                elif cmd == msp.MSP_STATUS:
                    armed = msp.decode_status(payload).armed
    finally:
        sock.close()
    if not volts:
        return None, armed, 'connected but no battery reply (busy: is the mission launch running?)'
    return sum(volts) / len(volts), armed, f'{len(volts)} readings'


def main():
    ap = argparse.ArgumentParser(description='Battery of every Pluto on the Wi-Fi (read-only).')
    ap.add_argument('--ip', action='append', default=[], help='drone IP or IP:port (repeatable); skips the scan')
    ap.add_argument('--config', default=os.environ.get('SWARM_HARDWARE_CONFIG', DEFAULT_CONFIG))
    ap.add_argument('--watch', action='store_true', help='repeat every 5 s')
    ap.add_argument('--scan', action='store_true', help='also scan the Wi-Fi subnet for Plutos not in hardware.yaml (slow)')
    a = ap.parse_args()
    names, cells = config_drones(a.config)
    while True:
        if a.ip:
            ips = list(dict.fromkeys(a.ip))
        elif not a.scan and names:                       # default (2026-12-02): only the configured drones, no scan
            ips = list(names)
        else:
            net = local_subnet()
            ssid = subprocess.run(['iwgetid', '-r'], capture_output=True, text=True).stdout.strip() or '?'
            if net is None or net.num_addresses > 1024:
                found = []
                print(f'PC is on Wi-Fi "{ssid}" ({net}): too big to scan, only checking the IPs in hardware.yaml. '
                      f'(The drones use the DRONA hotspot: connect the PC to it.)')
            else:
                hosts = [str(h) for h in net.hosts()]
                with ThreadPoolExecutor(64) as pool:
                    found = [ip for ip, ok in zip(hosts, pool.map(port_open, hosts)) if ok]
                print(f'PC on Wi-Fi "{ssid}", scanned {net}: Plutos answering on port 23: {", ".join(found) or "none"}')
            ips = list(dict.fromkeys(found + list(names)))
        if not ips:
            print('no drones found: are they switched on and on the same Wi-Fi (2.4 GHz)?')
        with ThreadPoolExecutor(max(1, len(ips))) as pool:       # all drones at once (was one after another)
            results = list(pool.map(read_drone, ips))
        for ip, (v, armed, note) in zip(ips, results):
            name = names.get(ip, 'not in hardware.yaml')
            if v is None:
                print(f'  {ip:15s} {name:22s}  -- {note}')
                continue
            v /= cells
            verdict = 'OK to fly' if v >= 3.75 else ('LOW: one short hover at most' if v >= 3.60 else 'CHARGE')   # in-flight land limit 3.40 (resting reads ~0.1-0.2 V higher)
            print(f'  {ip:15s} {name:22s}  {v:.2f} V/cell  armed={armed}  -> {verdict}  ({note})')
        if not a.watch:
            return 0
        time.sleep(5)
        print()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
