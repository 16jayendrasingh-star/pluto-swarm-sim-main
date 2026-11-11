#!/usr/bin/env bash
# Watch the 90-degree wave phase offset in the 3-D window.
#
#   ./watch_phase_offset_90deg.sh                  # PyBullet window, default speed (real time, paced by vision)
#   RTF=0.3 ./watch_phase_offset_90deg.sh          # slower, easier to follow
#   ./watch_phase_offset_90deg.sh rviz:=true       # extra launch args are passed through (e.g. RViz)
#
# Scenario: scenarios/phase_offset_90deg_watch.json (4 drones, circle, D3 runs +90 degrees ahead of the wave from t+28 s).
# The window stays open after the mission ends so you can look at the final state; press Ctrl-C to quit.
# Needs a display: in WSL2 that is WSLg (DISPLAY=:0), which this machine has.
set -e
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -n "$RTF" ] && set -- "real_time_factor:=$RTF" "$@"

cat <<'EOF'
==========================================================================================
 90-DEGREE WAVE PHASE OFFSET  -  4 drones, circle formation, drone D3 goes out of phase
==========================================================================================
 What you will see, in order (times are simulated seconds since MISSION_START):
   ~0-6 s    drones take off one after another (staggered)
   ~6-21 s   they settle and fly to their circle slots
   ~21 s     travelling wave starts: the four drones bob up and down one after another
   28 s      >>> FAULT: console prints  PHASE_FAULT_ON D3 +90 deg = +1.500 s of a 6 s wave
             D3 jumps a quarter cycle ahead: wrong height for its place in the wave, and its
             position on the circle moves ahead by 30 degrees; then it keeps bobbing 90 degrees
             out of step with the other three
   ~66 s     wave ramps down, drones land, mission ends (window stays open)
 The simulation asks for real time (1x) and slows down when the camera pipeline cannot keep up,
 so the fault arrives roughly 30-45 s after the mission starts. The first start-up also calibrates
 the camera (cached afterwards).
 Afterwards: sim_logs/scenario_phase_offset_90deg_watch_*/summary.txt + timeseries.csv
==========================================================================================
EOF

GUI=true exec "$D/run_scenario.sh" phase_offset_90deg_watch "$@"
