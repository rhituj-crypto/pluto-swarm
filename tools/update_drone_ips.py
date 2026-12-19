#!/usr/bin/env python3
"""Find each Pluto on the current Wi-Fi by its MAC address and write its new IP into hardware.yaml.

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
# MAC -> marker id on that drone (its entry in hardware.yaml is found by marker_id)
MARKER_OF_MAC = {
    '2c:f4:32:11:f7:50': 2,
    '2c:f4:32:51:af:29': 1,
    '2c:f4:32:51:af:b7': 3,
    '2c:f4:32:51:a9:69': 4,
}
DRONES = {mac: f'marker {m}' for mac, m in MARKER_OF_MAC.items()}
CONFIG_NAME = 'hardware.yaml'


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


def entry_of(path, marker):
    """(drone key, ip) of the hardware.yaml entry with this marker id; (None, None) when there is none."""
    import yaml
    with open(path) as f:
        for key, d in (yaml.safe_load(f).get('drones') or {}).items():
            if (d or {}).get('marker_id') == marker:
                return key, d.get('ip')
    return None, None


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
    path = os.path.join(CFG, CONFIG_NAME)
    text = open(path).read()
    new = text
    for mac, ip in ip_by_mac.items():
        key, old = entry_of(path, MARKER_OF_MAC[mac])
        if key is None:
            print(f'  {CONFIG_NAME}: no drone with marker {MARKER_OF_MAC[mac]}')
        elif old == ip:
            print(f'  {CONFIG_NAME} {key}: {old} (unchanged)')
        elif not old or text.count(f'ip: {old}') != 1:
            print(f'  {CONFIG_NAME} {key}: cannot find a unique "ip: {old}" line, edit by hand -> {ip}')
        else:
            # placeholder first: two drones may have swapped addresses
            new = new.replace(f'ip: {old}', f'ip: @{mac}@')
            print(f'  {CONFIG_NAME} {key}: {old} -> {ip}')
    for mac, ip in ip_by_mac.items():
        new = new.replace(f'ip: @{mac}@', f'ip: {ip}')
    if new != text and not a.dry_run:
        shutil.copy(path, path + '.bak_ips')
        open(path, 'w').write(new)
    print('nothing to change' if new == text else '(dry run: nothing written)' if a.dry_run else 'hardware.yaml updated')
    return 0 if not missing else 1


if __name__ == '__main__':
    sys.exit(main())
