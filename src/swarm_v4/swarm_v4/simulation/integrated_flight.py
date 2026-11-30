"""LEGACY (v3) closed-loop path, kept ONLY as a regression baseline for the original audit findings
(baro-as-camera-z double count, all-motor ABORT on any ordinary fault, 0.8-gain teleport follower).
The v4 system is swarm_v4.mission.executive.Mission. Do not use this for new work.

ONE continuous ground->image->estimator->mission->PID/CBF->RC->6DoF->image test.

No ground-truth injection into estimation, planner or controller. The plant is
engineering-demo physics, NOT calibrated Pluto firmware or Gazebo. All true
states are confined to rendering, synthetic sensor generation and evaluation.

WHAT THIS FILE DOES:
  LEGACY (v3) all-in-one closed-loop run kept only as a regression baseline. New work should use
  swarm_v4.mission.executive instead.

HOW IT WORKS:
  run() steps one physics loop: ground drones -> rendered camera image -> ArUco detection -> estimator
  (SwarmFusion) -> planner -> cascaded controller + safety QP -> RC -> RigidBodyQuad. SafetySupervisor is an
  independent abort check (stale marker, bad estimate, geofence, separation); make_takeoff_rc() builds a
  simple vertical-ascent command. Truth is only used to draw images and score results.
"""

from __future__ import annotations
import argparse, json, math, time
from collections import Counter, deque
from pathlib import Path
import numpy as np
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import DroneState, PlannerConfig
from swarm_v4.controller.core import SwarmController, Config, State, Reference, Heading
from swarm_v4.state_layer.fusion import SwarmFusion
from swarm_v4.state_layer.filter_core import Packet
from .ground_vision_audit import scattered_starts
from .marker_vision import CameraConfig
from .image_pipeline import PhysicalMarkerCamera
from .rigid_body import RigidBodyQuad, QuadParameters


class SafetySupervisor:
    """Independent gate, not a certified emergency controller. Invalid input -> disarm in sim.

    A real multicopter must use a validated failsafe/controlled landing rather
    than remote disarm at altitude. This simulator abort action intentionally
    does not claim to demonstrate a safe emergency landing.
    """

    def __init__(self, ids, clearance_m=0.36, stale_s=0.22, area=(-2.78, 2.78, -2.78, 2.78)):
        self.ids = ids
        self.clearance_m = clearance_m
        self.stale_s = stale_s
        self.area = area
        self.last_seen = {d: None for d in ids}

    # Mark which drones were detected at time t.
    def sightings(self, ids, t):
        for d in ids:
            self.last_seen[d] = t

    # Return an abort reason (lost marker, bad estimate, geofence, separation) or None.
    def check(self, states, t, phase):
        if phase not in ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE'):
            return None
        for d in self.ids:
            if self.last_seen[d] is None or t - self.last_seen[d] > self.stale_s:
                return f'MARKER_LOST_OR_STALE {d}'
            s = states[d]
            if s.status not in ('TRACKING', 'PREDICTED') or max(s.pos_sigma) > 0.075:
                return f'ESTIMATOR_NOT_READY {d} {s.status}'
            x, y, z = s.position
            xmin, xmax, ymin, ymax = self.area
            if not xmin <= x <= xmax or not ymin <= y <= ymax or z < -0.1 or z > 2.2:
                return f'GEOFENCE_VIOLATION {d}'
        for i, d in enumerate(self.ids):
            for e in self.ids[i + 1 :]:
                if np.linalg.norm(states[d].position - states[e].position) < self.clearance_m:
                    return f'ESTIMATED_SEPARATION_BREACH {d}/{e}'
        return None


# RC command for a gentle vertical climb to z_target with XY hold.
def make_takeoff_rc(ctrl, est, home, z_target=0.90):
    """Demonstration-only preflight-gated vertical ascent with local XY hold.
    Actuation goes through the *same* RC -> firmware surrogate -> motors as wave.
    """
    ep = home[:2] - est.position[:2]
    av = np.clip(1.4 * ep - 1.6 * est.velocity[:2], -0.35, 0.35)
    v_des = np.clip(0.65 * (z_target - est.position[2]), -0.35, 0.35)
    az = float(np.clip(2.0 * (v_des - est.velocity[2]), -0.48, 0.48))
    a = np.array([av[0], av[1], az])
    return ctrl._command(est.drone_id, a, 0.0, 0.0).rc


# Run the full legacy closed-loop simulation and return a result summary (writes plots/logs if asked).
def run(
    n=4,
    task='circle',
    seconds=22,
    seed=22,
    output_dir=None,
    camera_hfov=100.0,
    camera_height=5.0,
    camera_drop_after=None,
    image_noise=0.0,
    physics_dt=0.01,
    control_dt=0.02,
    visualize=True,
    plant_parameters_path=None,
):
    from swarm_v4.swarm_size import check_drone_count

    check_drone_count(n, 'integrated_flight')
    if seconds <= 0 or physics_dt <= 0 or control_dt <= 0:
        raise ValueError('Positive time required')
    ids = [f'D{i+1}' for i in range(n)]
    rng = np.random.default_rng(seed)
    starts = scattered_starts(n, seed, min_separation_m=0.84, xy_bounds=(-2.15, 2.15, -2.15, 2.15))
    q = QuadParameters().validate()
    calibrated = False
    if plant_parameters_path is not None:
        data = json.loads(Path(plant_parameters_path).read_text())
        if data.get('calibration_status') != 'measured_and_reviewed':
            raise ValueError('Calibration file must explicitly say measured_and_reviewed')
        field_names = (
            'mass_kg',
            'arm_radius_m',
            'inertia_kg_m2',
            'k_thrust',
            'k_drag',
            'motor_time_constant_s',
            'max_motor_rad_s',
            'assumed_hover_rc',
            'rc_per_rad',
            'rc_per_mps2',
        )
        if any(data.get(f) is None for f in field_names):
            raise ValueError('Required physical/calibration parameter missing')
        kwargs = {f: data[f] for f in field_names}
        q = QuadParameters(**kwargs).validate()
        calibrated = True
    bodies = {d: RigidBodyQuad(starts[d], q=q) for d in ids}
    c = CameraConfig(
        camera_z_m=camera_height, horizontal_fov_deg=camera_hfov, marker_side_m=0.16, image_noise_sd=image_noise
    )
    cam = PhysicalMarkerCamera(c)
    d2m = {d: i for i, d in enumerate(ids)}
    m2d = {v: k for k, v in d2m.items()}
    cfg = PlannerConfig(
        acquisition_schedule='parallel',
        nominal_spacing=0.68,
        safety_early_margin_m=0.12,
        acquisition_velocity_max=0.22,
        acquisition_accel_max=0.40,
    )
    cfg.camera_wave_bounds_xy = c.visible_bounds(cfg.hover_z + cfg.wave_amplitude, buffer_m=c.marker_side_m * 0.7)
    planner = SwarmPlanner(cfg)
    ctl = SwarmController(
        Config(
            hover_rc=q.assumed_hover_rc,
            rc_per_rad_roll=q.rc_per_rad,
            rc_per_rad_pitch=q.rc_per_rad,
            rc_per_mps2_thrust=q.rc_per_mps2,
        )
    )
    fusion = SwarmFusion(ids, whycon_weight=0.0, use_imu_accel=False, use_vario=False)
    safety = SafetySupervisor(ids)
    phase = 'DISCOVER'
    phase_counts = Counter()
    controller_counts = Counter()
    event = []
    start_t = 100.0
    camera_due = start_t
    baro_due = start_t
    frames = deque()
    # Independent simulated barometer observations with timestamps. No XY from plant.
    barometer_history = {d: deque(maxlen=100) for d in ids}
    ground_estimates = {}
    latest_image = None
    last_detected = {}
    first_image = None
    wave_image = None
    preflight_seen = 0
    preflight_time = None
    takeoff_time = None
    planned_at = None
    wave_at = None
    settle_begin = None
    last_target = None
    stop_reason = None
    last_control_result = None
    abort_diagnostics = None
    plan_duration = None
    last_estimates = None
    initialization_time = None
    minimum_true_sep = float('inf')
    max_true_error = 0.0
    max_tilt = 0.0
    total_detections = 0
    missed_detections = 0
    camera_frames = 0
    truth_xy_injected = 0
    tick_wall = []
    evaluator_errors = []
    tracking_errors = []
    telemetry = []
    steps = int(round(seconds / physics_dt))
    control_every = max(1, int(round(control_dt / physics_dt)))
    if abs(control_every * physics_dt - control_dt) > 1e-9:
        raise ValueError('control_dt must be integer multiple of physics_dt')
    for k in range(steps):
        now = start_t + k * physics_dt
        # Simulated barometric height source. Its only connection to the physics
        # truth is the expected *sensor generation*, not camera coordinate bypass.
        if now + 1e-8 >= baro_due:
            baro_due += 0.05
            for d, body in bodies.items():
                h = max(0.0, float(body.p[2] - 0.03 * body.v[2] + rng.normal(0, 0.006)))
                barometer_history[d].append((now, h))
                fusion.swarm.add(
                    d, Packet('baro', now, now, (math.nan, math.nan, h), (0.06, 0.06, 0.025), seq=fusion._next()), now
                )
        if now + 1e-8 >= camera_due:
            camera_due += 1 / 30
            if camera_drop_after is None or now - start_t < camera_drop_after:
                image, _ = cam.render_bodies(bodies, d2m, seed + k)
                frames.append((now + 0.055, now, image))
                camera_frames += 1
                if first_image is None:
                    first_image = image.copy()
        # Queue emulates imaging and transport latency; frames contain pixels only.
        while frames and frames[0][0] <= now + 1e-8:
            recv, cap, img = frames.popleft()
            heights = {}
            for d, marker in d2m.items():
                samples = [(ts, h) for ts, h in barometer_history[d] if ts <= cap + 1e-8]
                if samples:
                    heights[marker] = samples[-1][1] + q.marker_height_above_com_m
            dets, unknown = cam.detect(img, heights, m2d)
            if unknown:
                stop_reason = f'UNKNOWN_MARKER {unknown}'
                phase = 'ABORT'
            safety.sightings(dets, now)
            total_detections += len(dets)
            missed_detections += n - len(dets)
            latest_image = img
            last_detected = dets
            if phase == 'WAVE' and wave_image is None:
                wave_image = cam.annotate(img, dets)
            for d, obs in dets.items():
                measured_height = heights[obs['marker_id']] - q.marker_height_above_com_m
                # This is the ONLY entry for camera observations. XY derives from
                # cv2.detectMarkers() corners and calibrated camera projection.
                # Height derives from barometric samples, NEVER renderer's XYZ.
                xyz = np.array([*obs['xy_m'], measured_height])
                fusion.add_camera_detection(
                    d,
                    t_capture=cap,
                    t_receive=now,
                    point_map_m=xyz,
                    sigma_m=(0.012, 0.012, 0.06),
                    marker_type='aruco',
                    now=now,
                )
                if phase == 'DISCOVER':
                    ground_estimates[d] = obs['xy_m'].copy()
            if phase == 'DISCOVER':
                if len(dets) == n and len(ground_estimates) == n:
                    preflight_seen += 1
                else:
                    preflight_seen = 0
        if k % control_every == 0:
            tick_start = time.perf_counter()
            fused = {d: fusion.get_state(d, now, command_delay_s=0.03) for d in ids}
            last_estimates = fused
            if phase == 'DISCOVER' and now - start_t >= 3.0 and preflight_seen < 5:
                stop_reason = 'PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_3S'
                phase = 'ABORT'
            if phase == 'DISCOVER' and preflight_seen >= 5:
                # Preflight: inspect observations, NOT plant starts.
                obs = np.array([[*ground_estimates[d], 0.0] for d in ids])
                mind = min(np.linalg.norm(obs[i, :2] - obs[j, :2]) for i in range(n) for j in range(i + 1, n))
                ready = all(fused[d].status in ('TRACKING', 'PREDICTED') for d in ids)
                within = all(
                    cfg.x_min + 0.30 < p[0] < cfg.x_max - 0.30 and cfg.y_min + 0.30 < p[1] < cfg.y_max - 0.30
                    for p in obs
                )
                if mind < 0.84 - 0.04:
                    stop_reason = f'PREFLIGHT_START_SPACING {mind:.3f}'
                    phase = 'ABORT'
                elif not within:
                    stop_reason = 'PREFLIGHT_GROUND_GEOFENCE'
                    phase = 'ABORT'
                elif not ready:
                    pass
                else:
                    from swarm_v4.planner.geometry import choose_formation

                    try:
                        choose_formation(np.array([[*ground_estimates[d], cfg.hover_z] for d in ids]), task, cfg)
                    except ValueError as ex:
                        stop_reason = 'PREFLIGHT_FORMATION_FOV ' + str(ex)
                        phase = 'ABORT'
                    else:
                        preflight_time = now - start_t
                        phase = 'TAKEOFF'
                        takeoff_time = now - start_t
                        event.append([round(now - start_t, 3), 'ARM_AFTER_IMAGE_PREFLIGHT'])
                        for body in bodies.values():
                            body.armed = True
            elif phase in ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE'):
                reason = safety.check(fused, now, phase)
                if reason:
                    stop_reason = 'SAFETY ' + reason
                    phase = 'ABORT'
            if phase in ('TAKEOFF', 'SETTLE'):
                for d, body in bodies.items():
                    try:
                        body.set_rc(make_takeoff_rc(ctl, fused[d], np.array([*ground_estimates[d], 0.0])))
                    except ValueError as ex:
                        stop_reason = 'TAKEOFF_RC ' + str(ex)
                        phase = 'ABORT'
                        break
                if phase == 'TAKEOFF' and all(abs(fused[d].position[2] - cfg.hover_z) < 0.10 for d in ids):
                    phase = 'SETTLE'
                    settle_begin = now
                    event.append([round(now - start_t, 3), 'ALTITUDE_REACHED'])
                if phase == 'SETTLE':
                    stable = all(
                        np.linalg.norm(fused[d].velocity) < 0.14
                        and np.linalg.norm(fused[d].position - np.array([*ground_estimates[d], cfg.hover_z])) < 0.13
                        for d in ids
                    )
                    if stable:
                        if settle_begin is None:
                            settle_begin = now
                        if now - settle_begin > 0.50:
                            phase = 'PLAN'
                    else:
                        settle_begin = None
            if phase == 'PLAN':
                for d in ids:
                    s = fused[d]
                    planner.update(
                        DroneState(d, s.position, s.velocity, s.raw.control_time, float(max(s.pos_sigma)), s.status)
                    )
                planner.request(task, ids=ids)
                result = planner.plan_now(now)
                if result.status != 'ACQUIRE':
                    stop_reason = 'PLANNER ' + str(result.info)
                    phase = 'ABORT'
                else:
                    planned_at = now - start_t
                    plan_duration = max(p.finish for p in planner.paths.values())
                    phase = 'ACQUIRE'
                    event.append([round(now - start_t, 3), 'HUNGARIAN_PLAN_ACCEPTED'])
            if phase in ('ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE'):
                for d in ids:
                    s = fused[d]
                    planner.update(
                        DroneState(d, s.position, s.velocity, s.raw.control_time, float(max(s.pos_sigma)), s.status)
                    )
                out = planner.step(now)
                if out.status == 'RECOVERY' and out.info.get('replan_ready'):
                    # Planning is a mission-manager action, not a PID callback;
                    # this standalone deterministic simulator has no concurrent
                    # scheduler, so we execute it between control calculations.
                    refreshed = planner.replan_after_recovery(now)
                    if refreshed.status == 'ACQUIRE':
                        event.append([round(now - start_t, 3), 'LOCAL_RECOVERY_REPLAN_SAME_SLOTS'])
                        planned_at = now - start_t
                        plan_duration = max(p.finish for p in planner.paths.values())
                        out = planner.step(now)
                    else:
                        out = refreshed
                if out.status in ('BLOCKED', 'REPLAN_REQUIRED'):
                    stop_reason = 'PLANNER ' + out.status + ' ' + str(out.info)
                    phase = 'ABORT'
                    abort_diagnostics = [
                        dict(
                            pair=(r.a, r.b),
                            d=round(r.distance_m, 3),
                            closing=round(r.closing_m_s, 3),
                            dreq=round(r.required_m, 3),
                            warning=r.warning,
                        )
                        for r in planner.safety.assess(planner.states, ids)
                        if r.warning
                    ]
                elif out.setpoints:
                    refs = {
                        d: Reference(d, r.position, r.velocity, r.acceleration, r.stamp, now)
                        for d, r in out.setpoints.items()
                    }
                    state = {
                        d: State(
                            d,
                            s.position,
                            s.velocity,
                            s.raw.control_time,
                            now,
                            float(max(s.pos_sigma)),
                            True,
                            s.status,
                            float(max(s.vel_sigma)),
                        )
                        for d, s in fused.items()
                    }
                    headings = {d: Heading(0.0, now, now) for d in ids}
                    ctrl_out = ctl.step(now, state, refs, headings, out.status)
                    controller_counts[ctrl_out.status] += 1
                    last_control_result = ctrl_out
                    if ctrl_out.status != 'SAFE_CANDIDATE' or ctrl_out.excluded:
                        # strict offline evaluator: a drone the controller had to leave out (F1) is a failure here
                        stop_reason = 'PID_CBF ' + (ctrl_out.reason or f'EXCLUDED {ctrl_out.excluded}')
                        phase = 'ABORT'
                    else:
                        for d in ids:
                            bodies[d].set_rc(ctrl_out.commands[d].rc)
                        last_target = out.setpoints
                        if out.status == 'WAVE' and wave_at is None:
                            wave_at = now - start_t
                            event.append([round(now - start_t, 3), 'WAVE_STARTED'])
                        phase = out.status
            phase_counts[phase] += 1
            tick_wall.append((time.perf_counter() - tick_start) * 1e3)
        if phase == 'ABORT':
            # This is a simulator stop only. NOT a valid in-flight kill policy.
            for body in bodies.values():
                body.armed = False
            event.append([round(now - start_t, 3), 'ABORT ' + str(stop_reason)])
            break
        for body in bodies.values():
            body.step(physics_dt)
        if last_target:
            tracking_errors.extend(float(np.linalg.norm(bodies[d].p - last_target[d].position)) for d in ids)
        if k % max(1, int(0.2 / physics_dt)) == 0 and last_estimates is not None:
            for d in ids:
                measured = last_estimates[d]
                reference = last_target.get(d) if last_target else None
                telemetry.append(
                    [
                        round(now - start_t, 3),
                        phase,
                        d,
                        *[round(float(x), 4) for x in bodies[d].p],
                        *[round(float(x), 4) for x in measured.position],
                        *([round(float(x), 4) for x in reference.position] if reference is not None else ['', '', '']),
                        (
                            round(float(np.linalg.norm(bodies[d].p - reference.position)), 4)
                            if reference is not None
                            else ''
                        ),
                        round(float(np.linalg.norm(bodies[d].v)), 4),
                        bodies[d].rc[3],
                    ]
                )
        for d in ids:
            if last_estimates is not None:
                evaluator_errors.append(float(np.linalg.norm(bodies[d].p - last_estimates[d].position)))
            max_tilt = max(max_tilt, float(np.max(np.abs(bodies[d].angles[:2]))))
        for i, d in enumerate(ids):
            for e in ids[i + 1 :]:
                minimum_true_sep = min(minimum_true_sep, float(np.linalg.norm(bodies[d].p - bodies[e].p)))
    duration = (k + 1) * physics_dt
    out = dict(
        drones=n,
        task=task,
        seed=seed,
        duration_s=round(duration, 2),
        phase=phase,
        preflight_s=preflight_time,
        takeoff_start_s=takeoff_time,
        acquisition_planned_s=planned_at,
        wave_started_s=wave_at,
        phase_cycles=dict(phase_counts),
        controller_cycles=dict(controller_counts),
        abort_reason=stop_reason,
        abort_diagnostics=abort_diagnostics,
        planned_transition_end_s=plan_duration,
        events=event,
        min_true_center_separation_m=round(minimum_true_sep, 4),
        max_true_tilt_deg=round(math.degrees(max_tilt), 3),
        mean_estimation_error_m=round(float(np.mean(evaluator_errors)), 4) if evaluator_errors else None,
        mean_tracking_error_m=round(float(np.mean(tracking_errors)), 4) if tracking_errors else None,
        frames_rendered=camera_frames,
        marker_detections=total_detections,
        missed_marker_detections=missed_detections,
        camera_detections_from_rendered_pixels=True,
        aircraft_parameters_measured_and_reviewed=calibrated,
        position_truth_forwarded_to_estimator=False,
        inner_control_compute_p99_ms=round(float(np.percentile(tick_wall, 99)), 2) if tick_wall else None,
        end_state=(
            {
                d: {
                    'position': [round(float(x), 3) for x in last_estimates[d].position],
                    'velocity': [round(float(x), 3) for x in last_estimates[d].velocity],
                    'home_xy': [round(float(x), 3) for x in ground_estimates.get(d, [0.0, 0.0])],
                    'status': last_estimates[d].status,
                    'true_z': round(float(bodies[d].p[2]), 3),
                    'rc_throttle': round(float(bodies[d].rc[3]), 2),
                }
                for d in ids
            }
            if last_estimates
            else {}
        ),
        caveat='UNCALIBRATED 6DoF motor+angle mode surrogate, raster camera, synthetic barometer, no Gazebo/Pluto firmware; NOT flight validation',
    )
    if output_dir:
        root = Path(output_dir)
        root.mkdir(parents=True, exist_ok=True)
        (root / f'full_{task}_{n}_report.json').write_text(json.dumps(out, indent=2))
        import csv

        with (root / f'full_{n}_telemetry.csv').open('w', newline='') as fh:
            writer = csv.writer(fh)
            writer.writerow(
                [
                    'time_s',
                    'phase',
                    'drone',
                    'true_x',
                    'true_y',
                    'true_z',
                    'estimated_x',
                    'estimated_y',
                    'estimated_z',
                    'ref_x',
                    'ref_y',
                    'ref_z',
                    'true_tracking_error_m',
                    'true_speed_m_s',
                    'rc_throttle',
                ]
            )
            writer.writerows(telemetry)
        if first_image is not None:
            cam.cv2.imwrite(str(root / f'full_{n}_preflight_raw.png'), first_image)
        if latest_image is not None:
            cam.cv2.imwrite(str(root / f'full_{n}_last_camera.png'), cam.annotate(latest_image, last_detected))
        if wave_image is not None:
            cam.cv2.imwrite(str(root / f'full_{n}_wave_camera.png'), wave_image)
    return out


# Command-line entry point.
def main():
    p = argparse.ArgumentParser()
    p.add_argument('--drones', type=int, default=4)
    p.add_argument('--task', choices=['line', 'circle'], default='circle')
    p.add_argument('--seconds', type=float, default=25)
    p.add_argument('--seed', type=int, default=22)
    p.add_argument('--out', default='full_flight_outputs')
    p.add_argument('--camera-hfov', type=float, default=100.0)
    p.add_argument('--camera-height', type=float, default=5.0)
    p.add_argument('--camera-drop-after', type=float, default=None)
    p.add_argument('--image-noise', type=float, default=0.0)
    p.add_argument('--plant-params', default=None, help='Reviewed measured parameter JSON')
    a = p.parse_args()
    result = run(
        a.drones,
        a.task,
        a.seconds,
        a.seed,
        a.out,
        a.camera_hfov,
        a.camera_height,
        a.camera_drop_after,
        a.image_noise,
        plant_parameters_path=a.plant_params,
    )
    print(json.dumps(result, indent=2))
    if result['phase'] == 'ABORT':
        raise SystemExit(2)


if __name__ == '__main__':
    main()
