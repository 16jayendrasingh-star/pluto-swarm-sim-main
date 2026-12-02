---
name: swarm-testing
description: >-
  Procedure for running pytest suites in pluto-swarm-sim safely using
  ROS_DOMAIN_ID=77. Use when verifying code or config changes via tests.
---

# Swarm Testing Runbook

## Rules
- Always use `ROS_DOMAIN_ID=77` for tests (live flights use `ROS_DOMAIN_ID=42`).
- Check `pgrep -af "hardware_mission|tracker_node"` first if testing hardware/camera code.

## Commands
- **Fast suite (~35 s)** — controller and hardware tests:
  ```bash
  ROS_DOMAIN_ID=77 python3 -m pytest -q -p no:cacheprovider tests/hardware tests/controller
  ```
- **Dashboard viz tests**:
  ```bash
  ROS_DOMAIN_ID=77 python3 -m pytest -q -p no:cacheprovider tests/viz/test_dashboard.py
  ```
- **Full suite (~13 min)** — includes mission, supervisor, and planner:
  ```bash
  ROS_DOMAIN_ID=77 python3 -m pytest -q -p no:cacheprovider tests/hardware tests/mission tests/controller tests/supervisor tests/planner
  ```

## Known Pre-Existing Failure
- `tests/hardware/test_bridge_core_and_web_camera.py::test_page_config_time_and_status` is a known pre-existing failure noted in `CLAUDE.md`.
