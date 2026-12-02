#!/usr/bin/env bash
# Fit each drone's hover throttle from the flight logs (by marker) and write it into the configs. See tools/fit_hover_throttle.py
cd "$(dirname "$0")" && exec python3 tools/fit_hover_throttle.py "$@"
