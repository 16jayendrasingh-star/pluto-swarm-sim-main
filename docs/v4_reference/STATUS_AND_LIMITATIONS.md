# Status, unverified items and known limitations (v4)

Nothing here has flown. Everything below is simulation in pure Python on a 2-vCPU container; a pass is evidence about the
algorithms against the simulator's models, not about Pluto hardware.

## Unverified inputs (provisional, must be measured before any flight claim)

| Item | Value used | Where |
|---|---|---|
| Pluto mass, arm length, inertia, thrust and drag coefficients, motor time constant | 0.050 kg, 0.069 m, …, τ = 0.075 s | `QuadParameters` (`PROVISIONAL_PARAMETER_NOTE`) |
| RC mapping | 350 counts/rad, 75 counts/(m/s²), hover RC 1500 | `swarm_cascaded_controller.core.Config` |
| Firmware RC-loss failsafe | level + gentle descent after 0.6 s (**assumption**) | `RigidBodyQuad.failsafe_timeout_s` |
| Camera model | 1280×960, HFOV 100°, 5 m height, mild distortion | `MissionConfig` (not any real lens) |
| Depth sensor noise and latency | sd 0.005 + 0.002 z² m, 55 ± 8 ms | `DepthNoiseModel`, `SensorTiming` (`PROVISIONAL_NOTE`) |
| Marker size and height of the marker above the airframe | 0.16 m, 0.015 m | `rgbd_perception` |
| Arena size / geofence | ±2.78 m | taken from the project, **not** an official competition value |

No competition rules, arena dimensions or hardware specifications were invented; the numbers above are the project's own
placeholders and are named as such.

## Renderer limitation

The RGB-D renderer is an analytic ray-caster: textured planar markers on a flat floor and a disc for each airframe. It
has distortion, z-buffer occlusion, a depth-noise model and timing, but no lighting, motion blur, rolling shutter, lens
flare, propeller wash or reflective surfaces. A real depth sensor will have failure modes this one does not model.
Depth **scale** error is unobservable from floor-plane calibration and is not corrected.

## Known functional gaps

* Yaw is not estimated from vision (the controller receives a constant heading).
* Phase continuity of the travelling wave is **not** preserved across a HOLD/resume; the wave restarts.
* The circle→line transition needs repeated local recovery re-plans for some swarm sizes (see the campaign table);
  it completes, but it is not smooth.
* Head-on closing speeds well above those in the grid (rel. 1.1 m/s with 150 ms RC delay and 12 cm/s velocity noise were
  tested) are not guaranteed to be resolved; tier 2 then flags an emergency and the supervisor holds.
* Hover altitude shows a ±4 cm oscillation of about 3 s period near the end of a wave. Its cause is not established.
* A long perception loss on one drone leads to a controlled landing of that drone and, at the executive level,
  of the swarm (below 4 flying drones is not a legal swarm). It is controlled, not a motor kill, but it ends the mission.
* The wave lags its offset-free global reference by roughly 0.25–0.3 s on average (RC delay + motor lag); the spread
  between drones (the actual synchronisation error) is far smaller. See `wave_sync` in each report.
* The legacy v3 path (`swarm_simulation/integrated_flight.py`, `run.py --mode full-flight`) is retained only to reproduce
  the original audit failures. It still has the barometer-as-camera-z double count and the all-motor ABORT.

## Safety-gate honesty

`CoupledSafety` is a sampled, linearised prospective-clearance gate, **not** a control barrier function and not a proof of
collision avoidance. The planner's `AcquisitionSafety` uses a CBF-form heuristic with a frozen required distance.
Neither is a certified emergency controller.

## Open failures from the v4 campaign (details in README and `validation/v4_results/SUMMARY.md`)

* n = 10 circle→line (`nom_n10_s1`) and the 9-drone line failed before the `slot_margin_m` repair (formation slots on the geofence). They now complete; n = 5…10 have only 1–2 seeds per assignment, so reliability at those sizes is not established. n = 4 has 20 layouts per assignment.
* In-flight marker identity swap is not detected in time (flyaway → single-drone disarm at altitude, hard landings).
* One degraded motor (70 % / 40 %) → hard landing of that drone.
* Hover-trim authority of the velocity integrator (0.30 m/s²) is too small for an 8 % thrust loss or a 40-count hover offset: the takeoff is aborted on the ground.
* A swarm-wide RC blackout of 1 s forces a HOLD and a long re-acquisition (mission completed only with a 220 s limit); phase continuity is not preserved.
* Blocking planner calls of up to 6.5 s wall time inside the control loop (held last command during the stall).
* Results are sensitive to the noise realisation (observed for n = 10 before the slot repair).
