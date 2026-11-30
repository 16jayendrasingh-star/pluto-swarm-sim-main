#!/usr/bin/env bash
# Find the Plutos on the current Wi-Fi by MAC and write their IPs into the configs. See tools/update_drone_ips.py
cd "$(dirname "$0")" && exec python3 tools/update_drone_ips.py "$@"
