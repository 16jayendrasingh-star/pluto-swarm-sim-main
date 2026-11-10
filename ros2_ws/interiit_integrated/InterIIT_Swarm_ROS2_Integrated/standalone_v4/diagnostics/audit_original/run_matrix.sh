#!/bin/bash
# AUDIT DIAGNOSTIC: runs the user's requested commands unmodified, sequentially, one at a time.
export PYTHONDONTWRITEBYTECODE=1
P=/home/claude/audit_src/InterIIT_Swarm_Integrated/run.py
for spec in "7 28" "8 28" "10 42"; do
  set -- $spec
  d=/home/claude/audit_out/runs/n$1_s22; mkdir -p $d; cd $d
  s=$(date +%s.%N)
  python3 $P --mode full-flight --drones $1 --task circle --seconds $2 > result.json 2> stderr.txt
  e=$(date +%s.%N)
  echo "N=$1 sim=$2s exit=$? wall=$(echo "$e - $s" | bc)" >> /home/claude/audit_out/runs/matrix_log.txt
done
echo DONE >> /home/claude/audit_out/runs/matrix_log.txt
