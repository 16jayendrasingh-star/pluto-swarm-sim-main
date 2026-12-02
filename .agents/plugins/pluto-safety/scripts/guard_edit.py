#!/usr/bin/env python3
"""PreToolUse hook: block file edits while hardware_mission or tracker_node is running."""

import json
import subprocess
import sys


def main() -> None:
    try:
        payload = json.load(sys.stdin)
    except Exception:
        payload = {}

    # Allow edits to .agents/ plugin files even if checking, or check active processes.
    try:
        res = subprocess.run(
            ["pgrep", "-af", "hardware_mission|tracker_node"],
            capture_output=True,
            text=True,
            timeout=2,
        )
        lines = [
            ln for ln in res.stdout.splitlines()
            if ln.strip() and "pgrep -af" not in ln
        ]
    except Exception:
        lines = []

    if lines:
        print(json.dumps({
            "decision": "deny",
            "reason": (
                "Blocked by pluto-safety: hardware_mission or tracker_node is running "
                "(only passive reads are allowed during a live launch)."
            ),
        }))
        return

    print(json.dumps({"decision": "allow"}))


if __name__ == "__main__":
    main()
