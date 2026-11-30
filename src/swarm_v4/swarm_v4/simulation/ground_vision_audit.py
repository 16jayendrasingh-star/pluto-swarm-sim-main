"""Deterministic scattered GROUND-start / camera-marker / formation geometry audit.

Deliberately stops at preflight geometry and image localization. Takeoff is not
fabricated: an independent mission manager and real flight/simulation takeoff
must establish safe hover before calling SwarmPlanner.plan_now().

WHAT THIS FILE DOES:
  Preflight geometry check: scatters drones on the ground at random but well-separated positions,
  checks that the overhead camera can see every marker and every planned formation slot, and writes a report.
"""

from __future__ import annotations
import argparse, json, math
from pathlib import Path
import numpy as np
from swarm_v4.planner.models import PlannerConfig
from swarm_v4.planner.geometry import choose_formation
from swarm_v4.swarm_size import check_drone_count
from .marker_vision import ArucoImageCamera, CameraConfig


# Random non-grid ground start positions that respect a minimum spacing.
def scattered_starts(n, seed=22, min_separation_m=0.75, xy_bounds=(-2.5, 2.5, -2.5, 2.5)):
    """Arbitrary non-grid ground coordinates, collision-spaced, no pre-arranged formation."""
    check_drone_count(n, 'scattered_starts')
    xlo, xhi, ylo, yhi = xy_bounds
    rng = np.random.default_rng(seed)
    starts = {}
    for i in range(n):
        for _ in range(10000):
            xyz = np.array([rng.uniform(xlo, xhi), rng.uniform(ylo, yhi), 0.0])
            if all(np.linalg.norm(xyz[:2] - q[:2]) >= min_separation_m for q in starts.values()):
                starts[f'D{i+1}'] = xyz
                break
        else:
            raise ValueError('Cannot place all drones with required ground spacing')
    return starts


# Check camera coverage of starts and formation slots; returns a report dict.
def audit(n=7, task='circle', seed=22, output_dir=None, camera=None):
    cam = ArucoImageCamera(camera or CameraConfig())
    cfg = PlannerConfig()
    cfg.camera_wave_bounds_xy = cam.cfg.visible_bounds(
        cfg.hover_z + cfg.wave_amplitude, buffer_m=cam.cfg.marker_side_m / 2
    )
    cfg.check()
    starts = scattered_starts(n, seed)
    radio_to_marker = {f'D{i+1}': i for i in range(n)}
    marker_to_radio = {v: k for k, v in radio_to_marker.items()}
    data = {radio_to_marker[d]: p for d, p in starts.items()}
    frame, projection = cam.render(data, seed=seed)
    # Starting drone altitude is known to be z=0 at preflight; no ground-truth XY
    # is fed to detector. At flight altitude use independent barometer/pose height.
    z_est = {k: 0.0 for k in data}
    detections, unknown = cam.detect(frame, z_est, marker_to_radio)
    observed = set(detections)
    expected = set(starts)
    missed = sorted(expected - observed)
    xy_err = {d: round(float(np.linalg.norm(starts[d][:2] - det['xy_m'])), 5) for d, det in detections.items()}
    # Propose circle geometry from observed real image detections, not hidden truth.
    # Check hover-height FOV under all orbital phases, not just initial slots.
    formation = None
    plan_error = None
    if not missed and not unknown:
        try:
            starts_hover = np.array([np.array([*detections[f'D{i+1}']['xy_m'], cfg.hover_z]) for i in range(n)])
            formation, assignment = choose_formation(starts_hover, task, cfg)
        except ValueError as ex:
            plan_error = str(ex)
    radius = None if formation is None else round(float(formation.radius), 4)
    camera_contains_wave = (
        (
            None
            if formation is None
            else cam.cfg.covers_circle(
                formation.center_xy,
                formation.radius,
                cfg.hover_z + cfg.wave_amplitude,
                buffer_m=cam.cfg.marker_side_m / 2,
            )
        )
        if task == 'circle'
        else None
    )
    result = dict(
        drones=n,
        seed=seed,
        task=task,
        initial_ground_positions_m={d: p.tolist() for d, p in starts.items()},
        image_size_px=[cam.cfg.width, cam.cfg.height],
        camera_height_m=cam.cfg.camera_z_m,
        camera_hfov_deg=cam.cfg.horizontal_fov_deg,
        marker_side_m=cam.cfg.marker_side_m,
        ground_fov_m=[round(x, 3) for x in cam.cfg.footprint(0.0)],
        wave_top_fov_m=[round(x, 3) for x in cam.cfg.footprint(cfg.hover_z + cfg.wave_amplitude)],
        detected=len(detections),
        missing_ids=missed,
        unknown_marker_ids=unknown,
        image_ground_xy_error_m=xy_err,
        planned_radius_m=radius,
        plan_error=plan_error,
        circle_entire_orbit_in_fov=(None if camera_contains_wave is None else bool(camera_contains_wave)),
        acquisition_allowed=bool(
            len(detections) == n and not unknown and plan_error is None and (camera_contains_wave is not False)
        ),
        note=(
            'Real OpenCV detection of rendered marker pixels; not PyBullet, not real camera, '
            'not takeoff, not ROS, not flight safety. Mapping and camera calibration are assumed.'
        ),
    )
    if output_dir:
        out = Path(output_dir)
        out.mkdir(parents=True, exist_ok=True)
        cam.cv2.imwrite(str(out / f'ground_vision_{n}_raw.png'), frame)
        cam.cv2.imwrite(str(out / f'ground_vision_{n}_detections.png'), cam.annotate(frame, detections))
        (out / f'ground_vision_{n}_report.json').write_text(json.dumps(result, indent=2))
    return result


# Command-line entry point.
def main():
    p = argparse.ArgumentParser(description='Preflight ArUco image + scattered-ground-start + FOV audit')
    p.add_argument('--drones', type=int, default=7)
    p.add_argument('--task', choices=['circle', 'line'], default='circle')
    p.add_argument('--seed', type=int, default=22)
    p.add_argument('--out', default='vision_audit_outputs')
    p.add_argument('--height', type=float, default=5.0)
    p.add_argument('--hfov', type=float, default=100.0)
    p.add_argument('--marker-side', type=float, default=0.16)
    p.add_argument('--width', type=int, default=1280)
    p.add_argument('--image-height', type=int, default=960)
    p.add_argument('--noise', type=float, default=0.0)
    p.add_argument('--blur', type=int, default=0)
    args = p.parse_args()
    camera = CameraConfig(
        width=args.width,
        height=args.image_height,
        camera_z_m=args.height,
        horizontal_fov_deg=args.hfov,
        marker_side_m=args.marker_side,
        image_noise_sd=args.noise,
        blur_kernel=args.blur,
    )
    print(json.dumps(audit(args.drones, args.task, args.seed, args.out, camera), indent=2))


if __name__ == '__main__':
    main()
