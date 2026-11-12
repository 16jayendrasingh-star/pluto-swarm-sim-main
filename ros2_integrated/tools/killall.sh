#!/usr/bin/env bash
# bracket trick: the patterns do not match this script's own command line
pkill -f "[s]df_plant_node|[e]stimator_node|[p]lanner_node|[c]ontroller_node|[m]etrics_node|[r]os2 launch|[g]z sim" 2>/dev/null
sleep 1
# stale Fast-DDS shared-memory segments from killed runs make the next launch hang silently
if ! pgrep -f "[r]os2|[f]astdds" >/dev/null; then rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null; fi
exit 0
