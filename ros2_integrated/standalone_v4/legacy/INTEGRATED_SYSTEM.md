# End-to-end swarm simulator — implementation and limits

## What has been fixed in this package

The command `python -m swarm_simulation.integrated_flight --drones 4 --seconds 28` runs **one simulation**, not an image-only validation. It begins with non-collinear, randomly scattered drone positions at Z=0, identifies them from **rendered ArUco pixels**, validates start and formation geometry, simulates takeoff, stabilizes, calls the existing Hungarian-based planner, tracks the acquisition trajectories with the original cascaded controller, uses its coupled QP filter, and runs the wave using the same 6-DoF motor/attitude plant. The camera continues supplying measured pixels at every stage.

```
RigidBodyQuad position/orientation [simulation truth / renderer ONLY]
    -> raster overhead camera [corner projection + perspective warp + FOV]
    -> cv2.aruco.ArucoDetector [corners + ID]
    -> marker-to-radio-ID mapping [preflight configuration]
    -> camera intrinsics + independent synthetic barometer height
    -> SwarmFusion [position, velocity, sigma, timestamps]
    -> ground mission states / SwarmPlanner Hungarian / moving wave
    -> SwarmController position 10Hz + velocity & coupled-safety 50Hz
    -> RC roll/pitch/yaw/throttle candidates
    -> SafetySupervisor gate
    -> RigidBodyQuad angle/rate surrogate + motor-lag + motor-mixer + rigid-body 6-DoF
    -> next camera image
```

The camera renderer needs physics truth to render the scene, just as a Gazebo camera does. The **detector and estimator must not** receive that truth. In `integrated_flight.py`, the only call to `fusion.add_camera_detection` constructs `point_map_m` from `cv2.detectMarkers()` pixel corners and an independently sampled barometric altitude (see `PhysicalMarkerCamera.detect`). The barometric stream itself is a simulated sensor reading from the physics plant and includes noise/time offset. The call does not get `RigidBodyQuad.p`.

The older `swarm_simulation/offline_bench.py` remains as a clearly marked fast **legacy point-mass oracle-mode regression**. DO NOT use `--mode nominal` to claim validated vision or flight. New integrated mode is `--mode full-flight`.

## Six degree-of-freedom plant (not calibrated)

`swarm_simulation/rigid_body.py` models four motor angular velocities, thrust proportional to omega squared, drag/yaw torque proportional to omega squared, a motor first-order response, a 4x4 thrust/roll/pitch/yaw mixer, a surrogate onboard angle+rate feedback loop, and rigid-body translational + rotational equations. Roll, pitch, yaw and rates are internal, not bypassed. This is **not** a compiled replica of Pluto MagisV2/firmware and is not Gazebo physics. All default parameters are illustrative assumptions. The STEP/CAD and measured motor thrust, inertias, hover throttle and lag were not attached; no official Pluto values can be inferred. `--plant-params path` accepts an explicit, reviewed measured-parameter JSON to replace the demo values; see `calibrations/required_measured_parameters.json`.

The camera renderer is a projected planar marker raster with perspective/tilt; no physical drone mesh, lens distortion or real-world motion blur/occlusion. The marker dimensions and FOV are assumed until your camera intrinsics/height are measured. ArUco IDs are configured one-to-one with radio IDs; indistinguishable WhyCon-only tags cannot establish identity from arbitrary starts without an additional identification protocol.

## Mission and safety behavior

- `DISCOVER`: do not arm without 5 consecutive complete marker frames. Timed preflight failure after 3 s.
- `TAKEOFF`: use a **separate provisional vertical takeoff controller**; the original airborne planner cannot accept Z=0. The same RC+motor plant responds to it. Start locations must already be safely separated.
- `SETTLE`: hover near measured ground XY locations and verify estimated velocity and height.
- `ACQUIRE`: planner uses measured hover positions and Hungarian slot selection. This version uses conservative 0.68 m slot separation and reduced acquisition speed. Those are test settings, not Pluto-verified safe numbers.
- `RECOVERY`: the original planner's recovery-ready flag was not consumed, and its nominal acquisition clock used to keep advancing during recovery. The simulator now stops acquisition time while overriding its path, then replans to **the same slot assignments** after a settled state; a separate mission-manager worker should own this in ROS.
- `WAVE`: original planner's travelling-wave synchronization, circle rotation, PID and coupled safety remain in control. The special acquisition pause does **not** stop the shared wave clock.
- `ABORT`: stop the offline test on stale markers, estimator failure, out-of-bounds state or unavailable QP constraints. Disarming in this simulator is only a test terminal state; **never apply this as a midair kill policy to real hardware**. A real safe land/failsafe controller must be developed and flight-validated.

## Collision control notes

Layer 1 contains runtime margin and relative closing-speed assessment, a high-order barrier/finite-step QP controller, and fail-closed exceptions. The code **does not mathematically guarantee** safety for the actual time-varying braking distance, delayed/noisy sensors or a real Pluto actuator. We changed the acquisition trigger to include the HOCBF derivative viability margin and inserted an LP feasibility check so SLSQP failures are not automatically mislabeled as infeasibility. If no feasible acceleration exists, the simulator terminates instead of silently violating constraints.

### Why N=7–10 may be difficult

More drones create more potential close pairs, tighter camera coverage and more frequent QP activation. The runtime benchmark also measures controller wall time; any p99 greater than 20 ms is **a failed real-time budget**, not an acceptable ROS handoff. Read JSON and CSV output; test 4/7/8/10 with identical random seeds and then intentionally crop FOV/lose images. Nominal deterministic tests cannot prove worst-case reliability.

## Current evidence and remaining work

See `VERIFIED_RUNS.md` for actually executed outcomes. Critical remaining items: calibrated physical mass/CoM/inertia/motor thrust and torque curve/lag, mapped MSP RC-versus-angle/thrust behavior, full ROS camera and driver interface, independent in-flight landing/hold supervisor, actuator-aware robust CBF including dynamic distance derivatives, worst-case 50Hz timing, multiple seeds with image/marker loss, and a validated 7–10-drone wave benchmark. A passing simulation must never be described as flight-ready.
