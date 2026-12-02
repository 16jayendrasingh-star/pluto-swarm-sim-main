---
name: flight-log-review
description: >-
  Workflow for analyzing flight or simulation logs (~/swarm_hw_logs/ or sim_logs/)
  and recording findings in CLAUDE.md and docs/claude/HISTORY.md. Use when the
  user asks to inspect flight logs, tune parameters, or summarize a run.
---

# Flight Log Review & Documentation Workflow

## 1. Read Before Analyzing
- Check `docs/claude/HISTORY.md` before proposing tuning changes or investigating something that may have been tried before.
- While a launch is running (`pgrep -af "hardware_mission|tracker_node"`), perform passive reads only.

## 2. Backup & Edit Discipline (If Changes Are Requested)
- Change code/config **only** when the user explicitly asks.
- Back up every edited file first as `<file>.bak_<tag>_<HHMMSS>` and state how to undo (or use `./tools/revert_backup.sh <tag>`).
- Note that `build/swarm_v4/swarm_v4` is a symlink to `src/`, so code/config edits apply on the next launch without rebuilding.

## 3. Mandatory Documentation Sync
After any code/config/tuning change or flight-log analysis that finds something new:
1. Update the affected section in `CLAUDE.md` (replace stale facts; keep under ~200 lines).
2. Append one dated line to `docs/claude/HISTORY.md` (what changed, why, evidence log id, how to undo).
3. Tell the user in your reply that `CLAUDE.md` / `HISTORY.md` were updated.
