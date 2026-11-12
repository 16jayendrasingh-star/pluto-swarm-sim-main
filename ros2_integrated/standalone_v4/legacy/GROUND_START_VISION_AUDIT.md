# Ground-start and image-level vision audit: additive prototype

This patch **does not** implement autonomous takeoff or a ROS camera and does
**not** make the drones flight-ready. It addresses two evidence gaps in the
existing standalone harness without modifying the planner/controller core:

1. `--mode vision-ground` samples **non-prearranged 4–10 drone ground poses**,
   performs actual OpenCV ArUco detection on a synthetic raster frame, derives
   XY from detected marker pixel centers, and estimates the formation solely
   from detected XY. It saves raw/annotated images and a JSON report.
2. The synthetic camera has finite calibrated FOV. The report checks both
   initial visibility and whether a full circle wave stays inside the image
   at the maximum wave altitude. It rejects plans that require unavailable
   or unassociated markers. An optional `PlannerConfig.camera_wave_bounds_xy`
   is now enforced by `choose_formation` when supplied; default behavior is unchanged.

**Reproduce:**

```powershell
python -m pip install -r requirements-dev.txt
python -m pip install -r requirements-vision.txt
python run.py --mode vision-ground --drones 7 --task circle
python run.py --mode vision-ground --drones 10 --task circle
python run.py --mode vision-ground --drones 10 --camera-height 3 --camera-hfov 45
python -m pytest -q tests/simulation/test_ground_vision.py
```

Outputs: `vision_audit_outputs/ground_vision_N_raw.png`,
`ground_vision_N_detections.png`, `ground_vision_N_report.json`.

The synthetic marker sprites are top-down raster overlays, **not** PyBullet
textures, real WhyCon targets, physical image distortions, motion blur,
occlusion, drone tilt, or camera pipeline timing. Marker length 0.16 m and
camera 5 m high at 100 degree horizontal FOV are merely test values. Real
marker mounting size and calibrated camera must replace these assumptions.
`heights_by_marker_id` is ground `z=0` in this preflight test. In flight,
height must come from independently measured/barometer-fused altitude; never
from `plant.p`. Pixel-centre == drone-centre also assumes a zero marker-to-body
offset and no tilt: calibrate that transform before ROS flight tests.

## Correct ROS system separation

1. Plant ground truth -> PyBullet image render **only**, never estimator.
2. Camera frame -> pixel marker detections (IDs and corners) -> time-stamped
   tracking -> map-frame drone measurements -> GCS fusion.
3. Marker ID -> radio drone ID mapping is a **preflight configuration**;
   identical unindexed WhyCon targets cannot establish which arbitrary
   placement belongs to which radio from Hungarian matching alone.
4. Calibration/visibility/identity/safe-landing-space preflight must pass.
5. Mission manager must execute **staged takeoff/hover** with independent
   safety and altitude monitoring; only then call existing `planner.plan_now`.
   The existing planner intentionally rejects ground `z=0` as outside flight
   geofence. Do not defeat that gate by pretending ground poses are hovering.
6. Planner assigns actual measured hover positions to formation slots and
   executes the collision-checked transition, followed by settling and wave.
7. Every control candidate must pass the separate safety supervisor and
   hardware-level link failsafe.

## Why a 7+ circle can disappear

The circle radius grows with N, but the vertically available image footprint
shrinks at higher altitude. For camera height H, horizontal FOV theta and
image width W/height P:

    visible_width(z)  = 2*(H-z)*tan(theta/2)
    visible_height(z) = visible_width(z)*P/W

Require, for every point of the moving circle, center offsets + radius +
marker footprint + margin to fit **both** half-widths. Also test sufficient
pixels per marker and detection confidence, time-stamped drop rates, and
frame-to-control latency. This check is performed here for a synthetic
calibrated camera, **not** for the teammate's camera until his parameters
are supplied.
