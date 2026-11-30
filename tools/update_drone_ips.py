#!/usr/bin/env python3
"""Find each Pluto on the current Wi-Fi by its MAC address and write its new IP into the hardware configs.

    ./update_ips.sh            # scan, show what changes, write it (backups *.bak_ips)
    ./update_ips.sh --dry-run  # only show

The phone hotspot hands out a new subnet now and then (10.224.31.x -> 10.247.94.x -> 10.171.201.x on 2026-11-29),
which gives 'no link: D1 (connect: timed out)'. Stop the mission launch first (a Pluto takes only one connection).
"""
import argparse
import os
import re
import shutil
import socket
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', 'src', 'swarm_v4', 'config')
# MAC -> (config file, drone key in that file)
DRONES = {
    '2c:f4:32:11:f7:50': 'D1 (.170, marker 2)',
    '2c:f4:32:51:af:29': 'D2 (.124/.123, marker 1)',
    '2c:f4:32:51:af:b7': 'D3 (new drone, marker 3)',
    '2c:f4:32:51:a9:69': 'D4 (old D1 .181, marker 0)',
}
TARGETS = {  # file -> {MAC: drone key}
    'hardware.yaml': {'2c:f4:32:11:f7:50': 'D1', '2c:f4:32:51:af:29': 'D2', '2c:f4:32:51:af:b7': 'D3', '2c:f4:32:51:a9:69': 'D4'},
    'hardware_d2_alone.yaml': {'2c:f4:32:51:af:29': 'D1'},
    'hardware_m0_alone.yaml': {'2c:f4:32:51:a9:69': 'D1'},
    'hardware_d3_alone.yaml': {'2c:f4:32:51:af:b7': 'D1'},
    'hardware_3drone_m0.yaml': {'2c:f4:32:11:f7:50': 'D1', '2c:f4:32:51:af:29': 'D2', '2c:f4:32:51:a9:69': 'D3'},
}


def subnet_hosts():
    out = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True, text=True).stdout
    import ipaddress
    for line in out.splitlines():
        p = line.split()
        if len(p) > 3 and not p[1].startswith(('lo', 'docker', 'br-', 'veth')):
            net = ipaddress.ip_interface(p[3]).network
            if net.num_addresses <= 1024:
                return net, [str(h) for h in net.hosts()]
            return net, []
    return None, []


def port_open(ip):
    # 2 tries x 2.5 s: on a busy hotspot the first connect to a Pluto often times out (2026-11-29)
    for _ in range(2):
        try:
            with socket.create_connection((ip, 23), timeout=2.5):
                return True
        except OSError:
            continue
    return False


def mac_of(ip):
    subprocess.run(['ping', '-c', '1', '-W', '1', ip], capture_output=True)
    out = subprocess.run(['ip', 'neigh', 'show', ip], capture_output=True, text=True).stdout
    m = re.search(r'lladdr ([0-9a-f:]{17})', out)
    return m.group(1) if m else None


def yaml_ip(path, key):
    import yaml
    with open(path) as f:
        d = (yaml.safe_load(f).get('drones') or {}).get(key) or {}
    return d.get('ip')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    net, hosts = subnet_hosts()
    ssid = subprocess.run(['iwgetid', '-r'], capture_output=True, text=True).stdout.strip() or '?'
    with ThreadPoolExecutor(64) as pool:
        found = [ip for ip, ok in zip(hosts, pool.map(port_open, hosts)) if ok]
    print(f'Wi-Fi "{ssid}" {net}: Plutos on port 23: {", ".join(found) or "none"}')
    ip_by_mac = {}
    for ip in found:
        mac = mac_of(ip)
        print(f'  {ip:15s} MAC {mac}  -> {DRONES.get(mac, "unknown drone")}')
        if mac in DRONES:
            ip_by_mac[mac] = ip
    missing = [n for m, n in DRONES.items() if m not in ip_by_mac]
    if missing:
        print('NOT FOUND (switched on? on this Wi-Fi?):', ', '.join(missing))
    changed = 0
    for fname, keys in TARGETS.items():
        path = os.path.join(CFG, fname)
        text = open(path).read()
        new = text
        for mac, key in keys.items():
            if mac not in ip_by_mac:
                continue
            old = yaml_ip(path, key)
            if old == ip_by_mac[mac]:
                print(f'  {fname} {key}: {old} (unchanged)')
                continue
            if not old or new.count(f'ip: {old}') != 1:
                print(f'  {fname} {key}: cannot find a unique "ip: {old}" line, edit by hand -> {ip_by_mac[mac]}')
                continue
            new = new.replace(f'ip: {old}', f'ip: {ip_by_mac[mac]}')
            print(f'  {fname} {key}: {old} -> {ip_by_mac[mac]}')
        if new != text:
            changed += 1
            if not a.dry_run:
                shutil.copy(path, path + '.bak_ips')
                open(path, 'w').write(new)
                for mac, key in keys.items():   # verify
                    if mac in ip_by_mac:
                        assert yaml_ip(path, key) == ip_by_mac[mac], (fname, key)
    print(('(dry run: nothing written)' if a.dry_run else 'configs updated') if changed else 'nothing to change')
    return 0 if not missing else 1


if __name__ == '__main__':
    sys.exit(main())
