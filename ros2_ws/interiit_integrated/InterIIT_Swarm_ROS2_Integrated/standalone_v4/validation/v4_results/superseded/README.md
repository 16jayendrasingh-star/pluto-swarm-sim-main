rc_blackout_*: INVALID injection. The blackout window was built on the simulator clock (start 100 s) but the plant link compares the
plant clock (start 0 s), so the blackout never occurred and the 3 runs are identical to the unfaulted run. Harness bug, fixed in
swarm_mission/executive.py; scenarios rerun.
tilt_kick_0p5rad: ended with all drones still in LAND at the 120 s simulation limit (outcome ENDED). Rerun with a 220 s limit.
rc_blackout_all_1s (120 s limit): swarm survived the blackout with no contact but was still re-acquiring (ACQUIRE/RECOVERY) at the limit; rerun with 220 s to distinguish slow from stuck.
nom_n10_s1 (first campaign run): FAULT_LANDING after 119 tier-2 controller-emergency ticks in the line wave. An identical-configuration re-run (instrumented with a read-only diagnostic hook) COMPLETED with zero emergencies. The two runs differ, i.e. the mission is NOT bit-reproducible under different machine load; the cause was not identified. Treat n=10 circle->line reliability as unproven (1 failure in 2 runs).
