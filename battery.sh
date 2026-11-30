#!/usr/bin/env bash
# Battery of every Pluto on the Wi-Fi (read-only). See tools/battery_check.py
cd "$(dirname "$0")" && exec python3 tools/battery_check.py "$@"
