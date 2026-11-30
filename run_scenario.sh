#!/usr/bin/env bash
# Run a named fault / disturbance scenario from scenarios/*.json through the v4 mission.
#
#   ./run_scenario.sh list                          all scenarios, grouped by category
#   ./run_scenario.sh <name>                        run one (3-D window on)
#   GUI=false ./run_scenario.sh <name>              headless
#   VIEWER=pybullet ./run_scenario.sh <name>        watch it in PyBullet instead of Gazebo (Gazebo is the default)
#   ./run_scenario.sh --dry-run <name>              only print the command it would run
#   ./run_scenario.sh <name> rviz:=true seed:=5     extra launch args are appended (later ones win)
#   ./run_scenario.sh all-headless                  run EVERY scenario one after another, headless (long!)
#
# The scenario is validated first (fault kinds, fields, drone ids), because a typo in a fault "kind" is otherwise
# silently ignored by the nodes. The run folder is sim_logs/scenario_<name>_<timestamp>/ (mission report + logs).
set -e
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SC="$D/tools/scenario.py"

case "${1:-}" in
  ""|-h|--help|list) python3 "$SC" list; exit 0;;
  validate) python3 "$SC" validate "${2:-all}"; exit 0;;
  all-headless)
    python3 "$SC" validate all
    for n in $(python3 -c "import sys; sys.path.insert(0,'$D/tools'); import scenario; print(' '.join(scenario.names()))"); do
      echo; echo "################ scenario: $n"
      GUI=false "${BASH_SOURCE[0]}" "$n" || echo "scenario $n exited non-zero"
    done
    exit 0;;
esac

DRY=0
if [ "$1" = "--dry-run" ]; then DRY=1; shift; fi
NAME="$1"; shift || true
python3 "$SC" validate "$NAME"
mapfile -t A < <(python3 "$SC" cmd "$NAME")
DRONES="${A[0]}"; TASK="${A[1]}"; WAVE="${A[2]}"; SEED="${A[3]}"; FAULTS="${A[4]}"
LAUNCH_EXTRA=("${A[@]:5}")
GUI="${GUI:-true}"
export LOG_DIR="${LOG_DIR:-$D/sim_logs/scenario_${NAME}_$(date +%Y%m%d_%H%M%S)}"

CMD=("$D/run_v4_mission.sh" "$DRONES" "$TASK" "$WAVE" "$SEED" "$GUI")
[ -n "$FAULTS" ] && CMD+=("faults_json:=$FAULTS")
[ -n "${VIEWER:-}" ] && CMD+=("viewer:=$VIEWER")
CMD+=("${LAUNCH_EXTRA[@]}" "$@")

echo "scenario: $NAME"
printf 'command : '; printf '%q ' "${CMD[@]}"; echo
if [ "$DRY" = 1 ]; then exit 0; fi

# The launch keeps running after the mission ends. With the 3-D window (GUI=true) it is left running so you can look
# at the result (Ctrl-C to quit). Headless runs (GUI=false, or AUTO_STOP=1) stop themselves once the mission report
# has been written, or after MAX_WAIT_S seconds (default 400) if it never appears.
AUTO_STOP="${AUTO_STOP:-$([ "$GUI" = false ] && echo 1 || echo 0)}"
if [ "$AUTO_STOP" != 1 ]; then exec "${CMD[@]}"; fi

mkdir -p "$LOG_DIR"
# own session/process group, so the whole pipeline (ros2 launch | tee) can be signalled at once. A TERM sent only to
# run_v4_mission.sh would be deferred by bash until its foreground pipeline ends, i.e. never.
setsid "${CMD[@]}" &
PID=$!
WAITED=0
until compgen -G "$LOG_DIR/mission_v4_n*_report.json" >/dev/null; do
  kill -0 "$PID" 2>/dev/null || { echo "launch exited before a report was written"; wait "$PID" || true; exit 1; }
  [ "$WAITED" -ge "${MAX_WAIT_S:-400}" ] && { echo "no mission report after ${MAX_WAIT_S:-400}s, stopping"; break; }
  sleep 2; WAITED=$((WAITED + 2))
done
sleep 3                                  # let the final status messages flush
kill -TERM -- "-$PID" 2>/dev/null || true     # whole process group: ros2 launch shuts its nodes down
for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$PID" 2>/dev/null || break; sleep 1; done
kill -KILL -- "-$PID" 2>/dev/null || true
pkill -9 -f "$D/install" 2>/dev/null || true  # safety net: only processes of THIS workspace
wait "$PID" 2>/dev/null || true
python3 - "$LOG_DIR" <<'PY'
import glob, json, sys
for p in glob.glob(sys.argv[1] + '/mission_v4_n*_report.json'):
    r = json.load(open(p))
    print('RESULT  outcome=%s  stop_reason=%s  mission_s=%s' % (r.get('outcome'), r.get('stop_reason'), r.get('mission_seconds')))
    for f in (r.get('faults_logged') or [])[:12]:
        print('  fault:', f)
    print('  injected on plant:', r.get('plant', {}).get('faults_injected'))
    print('  report:', p)
PY
