#!/usr/bin/env python3
"""v4 end-to-end mission executive as a ROS 2 node (port of swarm_mission/executive.py:Mission.run).

  WAIT_SENSORS -> DISCOVER (preflight: all markers seen in 5 consecutive frames within 3 s, sigma, ground spacing,
  geofence, on-ground, formation fits the camera FOV) -> TAKEOFF (staggered arming + IdentityMonitor marker<->radio
  check) -> SETTLE -> PLAN (Hungarian + A*/quintic, on a worker thread) -> ACQUIRE / RECOVERY -> WAVE -> COMPLETE
  -> next task ... -> LAND -> DONE, with HOLD / LAND / resume handled through the independent supervisor node.

Differences from the pure-Python executive, forced by real-time ROS:
  * planning calls (plan_now, replan_after_recovery, resume_after_hold) run on a worker thread; meanwhile the
    executive publishes position-hold references (the v4 simulator instead paused its clock)
  * the FaultSupervisor runs in its own node (v4_supervisor_node); this node asks it for hold/land/release
  * truth-based evaluation (min separation, tracking error, wave sync) is done by metrics_node / logger_node,
    which are allowed to read ground truth; this node is GCS-side and never subscribes to truth.
"""
import json
import math
import os
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from swarm_planner.mission import SwarmPlanner
from swarm_planner.models import DroneState, PlannerConfig
from swarm_planner.geometry import choose_formation
from swarm_state_layer import rgbd_perception as P
from swarm_simulation.marker_vision import CameraConfig
from .v4_common import EstimateCache, make_traj_msg, json_msg

FLYING_PHASES = ('TAKEOFF', 'SETTLE', 'PLAN', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'TRANSITION')


def takeoff_profile(tau, zf, vmax, amax=0.4):
    """executive.Mission._takeoff_profile: trapezoidal climb, (z, vz, az) after tau s, ends at zf at rest."""
    ta = vmax / amax
    da = 0.5 * amax * ta * ta
    if 2 * da >= zf:
        ta = math.sqrt(zf / amax)
        vmax = amax * ta
        da = 0.5 * amax * ta * ta
    tc = (zf - 2 * da) / vmax
    T = 2 * ta + tc
    if tau <= 0:
        return 0.0, 0.0, amax
    if tau < ta:
        return 0.5 * amax * tau * tau, amax * tau, amax
    if tau < ta + tc:
        return da + vmax * (tau - ta), vmax, 0.0
    if tau < T:
        r = T - tau
        return zf - 0.5 * amax * r * r, amax * r, -amax
    return zf, 0.0, 0.0


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from geometry_msgs.msg import Point
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init(args=args)

    class V4ExecutiveNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_executive')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('tasks', ['circle']), ('wave_seconds', 10.0), ('wave_period_s', 6.0), ('circle_radius_m', 0.0),
                         ('wave_amplitude_m', 0.12), ('orbit_period_s', 18.0), ('transition_planner', 'existing'),
                         ('max_seconds', 180.0), ('rate_hz', 50.0), ('command_delay_s', 0.03),
                         ('takeoff_stagger_s', 0.60), ('takeoff_speed_mps', 0.30), ('min_start_sep_m', 0.84),
                         ('preflight_timeout_s', 3.0), ('preflight_frames', 5),
                         ('camera_height_m', 5.01), ('hfov_deg', 100.0), ('report_dir', ''),
                         ('autostart', True), ('startup_settle_s', 2.0), ('cbs_debug_hold_s', 8.0)]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            self.n = len(self.ids)
            self.tasks = [str(t) for t in g('tasks')]
            if not self.tasks or any(t not in ('circle', 'line') for t in self.tasks):
                raise ValueError('tasks must be a list of circle/line')
            self.wave_s = float(g('wave_seconds'))
            self.max_s = float(g('max_seconds'))
            self.lead = float(g('command_delay_s'))
            self.stagger = float(g('takeoff_stagger_s'))
            self.climb = float(g('takeoff_speed_mps'))
            self.min_sep = float(g('min_start_sep_m'))
            self.pf_timeout = float(g('preflight_timeout_s'))
            self.pf_frames = int(g('preflight_frames'))
            self.report_dir = str(g('report_dir'))
            self.autostart = bool(g('autostart'))
            self.cbs_debug_hold_s = max(0.0, float(g('cbs_debug_hold_s')))
            self.cbs_debug = None
            self.cbs_debug_until = None
            # planner configuration exactly as in executive.Mission.run
            pc = PlannerConfig(transition_planner=str(g('transition_planner')), acquisition_schedule='parallel', nominal_spacing=0.68, safety_early_margin_m=0.12,
                               acquisition_velocity_max=0.22, acquisition_accel_max=0.40, slot_margin_m=0.25,
                               control_lead_s=self.lead)
            cam = CameraConfig(camera_z_m=float(g('camera_height_m')), horizontal_fov_deg=float(g('hfov_deg')),
                               marker_side_m=P.MARKER_SIDE_M)
            pc.camera_wave_bounds_xy = cam.visible_bounds(pc.hover_z + pc.wave_amplitude, buffer_m=P.MARKER_SIDE_M * .7)
            self.circle_radius = float(g('circle_radius_m'))
            pc.wave_period_s = float(g('wave_period_s'))
            pc.wave_amplitude = float(g('wave_amplitude_m'))
            pc.rotation_period_s = float(g('orbit_period_s'))
            if pc.wave_period_s < 6.0:
                # Explicit high-dynamics mission envelope, still checked by planner
                # feasibility and the controller's thrust/tilt and separation gates.
                pc.velocity_max = 1.0
                pc.accel_max = 3.0
            self.pcfg = pc
            self.planner = SwarmPlanner(pc)
            self.ident = P.IdentityMonitor(self.ids)
            self.pool = ThreadPoolExecutor(max_workers=1)
            self.future = None
            self.future_kind = None
            self.est = EstimateCache(self.ids)
            self.sup = {}
            self.perc_ready = False
            self.perception_status = {}
            self.camera_status = {}
            self.plant_status = {}
            self.ctl_counts = Counter()
            self.tier_counts = Counter()
            self.emergency_ticks = 0
            self.planner_counts = Counter()

            self.phase = 'WAIT_SENSORS'
            self.ctl_phase = None
            self.mission_t0 = None
            self.events = []
            self.phase_time = Counter()
            self.last_tick = None
            self.preflight_ok = 0
            self.home = {}
            self.t_start = {}
            self.armed_sent = set()
            self.takeoff_t0 = None
            self.settle_since = None
            self.task_i = 0
            self.wave_t0 = None
            self.resume_count = 0
            self.last_release_t = -1e9
            self.ctl_seen_t = -1e9
            self.ready_since = None
            self.last_wait_log = -1e9
            self.warmup_s = float(g('startup_settle_s'))
            self.hold_refs = None
            self.last_setpoints = None
            self.outcome = 'RUNNING'
            self.stop_reason = None
            self.report_written = False
            self.finished_wall_time = None
            self.wall0 = time.perf_counter()

            for d in self.ids:
                self.create_subscription(Odometry, f'/swarm/{d}/estimated_state',
                                         lambda m, d=d: self.est.on_odom(d, m, self.now()), 10)
                self.create_subscription(String, f'/swarm/{d}/estimator_health', lambda m, d=d: self.est.on_health(d, m), 10)
            self.create_subscription(String, '/swarm/perception/detections', self.on_det, 20)
            self.create_subscription(String, '/swarm/perception/status', self.on_perc_status, 10)
            self.create_subscription(String, '/camera/rgbd/status', lambda m: self._store(m, 'camera_status'), 10)
            self.create_subscription(String, '/swarm/plant_status', lambda m: self._store(m, 'plant_status'), 10)
            self.create_subscription(String, '/swarm/supervisor_status', lambda m: self._store(m, 'sup'), 10)
            self.create_subscription(String, '/swarm/control_status', self.on_ctl, 10)
            self.traj_pub = self.create_publisher(MultiDOFJointTrajectory, '/swarm/mission_trajectory', 10)
            self.status_pub = self.create_publisher(String, '/swarm/mission_status', 10)
            self.req_pub = self.create_publisher(String, '/swarm/supervisor_request', 10)
            self.arm_pub = self.create_publisher(String, '/swarm/arm_cmd', 10)
            self.cbs_debug_pub = self.create_publisher(MarkerArray, '/swarm/viz/cbs_rejected', 5)
            self.create_timer(1.0 / float(g('rate_hz')), self.tick)
            self.get_logger().info(f'v4 mission executive: {self.n} drones, tasks={self.tasks}, wave {self.wave_s:.0f} s; '
                                   f'waiting for calibrated perception')

        # ------------------------------------------------------------------ plumbing
        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rel(self, t=None):
            return 0.0 if self.mission_t0 is None else (self.now() if t is None else t) - self.mission_t0

        def _store(self, m, attr):
            try:
                setattr(self, attr, json.loads(m.data))
            except ValueError:
                pass

        def event(self, kind, detail=''):
            self.events.append((round(self.rel(), 3), kind, str(detail)))
            self.get_logger().info(f'[t+{self.rel():6.2f}s] {kind} {detail}')

        def on_perc_status(self, m):
            self._store(m, 'perception_status')
            self.perc_ready = bool(self.perception_status.get('ready'))

        def on_det(self, m):
            if self.phase != 'DISCOVER':
                return
            try:
                ok = json.loads(m.data).get('n_markers', 0) == self.n
            except ValueError:
                return
            self.preflight_ok = self.preflight_ok + 1 if ok else 0

        def on_ctl(self, m):
            try:
                x = json.loads(m.data)
            except ValueError:
                return
            self.ctl_seen_t = self.now()
            if x.get('mission') not in ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND'):
                return
            self.ctl_counts[x.get('status')] += 1
            dg = x.get('diagnostics') or {}
            if x.get('status') == 'SAFE_CANDIDATE':
                self.tier_counts[f"{x.get('mission')}:tier{dg.get('tier', 0)}"] += 1
                if dg.get('emergency'):
                    self.emergency_ticks += 1

        def request(self, cmd, reason, drones=None):
            self.req_pub.publish(json_msg({'cmd': cmd, 'reason': reason, 'drones': drones}))
            if cmd == 'release':
                self.last_release_t = self.now()
                self.sup['swarm_mode'] = 'CONTINUE'     # optimistic until the supervisor's next status
                self.sup['resume_ok'] = False

        def land(self, reason):
            self.request('land', reason)
            self.set_phase('LAND')

        def arm(self, d):
            self.arm_pub.publish(json_msg({'drones': {d: True}, 'source': 'executive'}))
            self.armed_sent.add(d)

        def set_phase(self, p):
            if p != self.phase:
                self.phase = p

        def publish_cbs_debug(self, candidate):
            """Draw rejected references only. They are never published as control trajectories."""
            if not candidate:
                return
            conflict_drones = {drone for pair in candidate.get('conflicts', []) for drone in pair}
            markers = MarkerArray()
            for index, drone in enumerate(sorted(candidate.get('paths', {}))):
                marker = Marker()
                marker.header.frame_id = 'map'
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.ns, marker.id = 'cbs_rejected', index
                marker.type, marker.action = Marker.LINE_LIST, Marker.ADD
                marker.pose.orientation.w = 1.0
                marker.scale.x = 0.035 if drone in conflict_drones else 0.018
                if drone in conflict_drones:
                    marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.05, 0.05, 1.0
                else:
                    marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.55, 0.05, 0.9
                for move in candidate['paths'][drone]:
                    marker.points.append(Point(x=move['from'][0], y=move['from'][1], z=move['from'][2]))
                    marker.points.append(Point(x=move['to'][0], y=move['to'][1], z=move['to'][2]))
                markers.markers.append(marker)
            self.cbs_debug_pub.publish(markers)

        def enter_cbs_debug(self, now, candidate, reason):
            self.cbs_debug = candidate
            self.cbs_debug_until = now + self.cbs_debug_hold_s
            self.publish_cbs_debug(candidate)
            if self.report_dir:
                os.makedirs(self.report_dir, exist_ok=True)
                with open(os.path.join(self.report_dir, 'cbs_rejected_candidate.json'), 'w') as stream:
                    json.dump(candidate, stream, indent=2)
            self.set_phase('CBS_DEBUG')
            self.event('CBS_CANDIDATE_REJECTED',
                       f'{reason}; conflicts={candidate.get("conflicts", [])}; '
                       f'display_hold={self.cbs_debug_hold_s:.1f}s')

        @property
        def swarm_mode(self):
            return self.sup.get('swarm_mode', 'CONTINUE')

        def feed_planner(self, fused):
            for d in self.ids:
                s = fused[d]
                self.planner.update(DroneState(d, s.position, s.velocity, s.raw.control_time,
                                               float(max(s.pos_sigma)), s.status))

        def submit(self, kind, fn, *a):
            self.future = self.pool.submit(fn, *a)
            self.future_kind = kind

        def publish_refs(self, refs, stamp, ctl_phase):
            self.traj_pub.publish(make_traj_msg(self.ids, refs, stamp))
            self.ctl_phase = ctl_phase

        def hold_at(self, positions):
            z = np.zeros(3)
            return {d: (np.asarray(positions[d], float), z, z) for d in self.ids}

        # ------------------------------------------------------------------ worker jobs (planner owned by worker)
        def _job_plan(self, task, now, ids):
            self.planner.request(task, ids=ids, radius=self.circle_radius if task == "circle" and self.circle_radius > 0 else None)
            return self.planner.plan_now(now)

        # ------------------------------------------------------------------ tick
        def tick(self):
            now = self.now()
            if self.last_tick is not None and self.mission_t0 is not None:
                self.phase_time[self.phase] += now - self.last_tick
            self.last_tick = now
            self.ctl_phase = None
            if self.phase == 'DONE':
                self.status(now)
                return
            if self.phase == 'WAIT_SENSORS':
                # The standalone executive owns every component; here they are separate processes, so the
                # discovery window (3 s, as in v4) only opens once the WHOLE loop is live and has settled.
                cs = self.camera_status
                cam_frames = cs.get('frames') or 0
                captured = cam_frames + sum(cs.get(k) or 0 for k in ('hidden', 'blackout', 'dropped'))
                ready = {
                    'camera_capturing': captured > 20,      # hide_camera (anti-leak) captures but publishes nothing
                    'perception': self.perc_ready and ((self.perception_status.get('frames') or 0) > 20 or cam_frames == 0),
                    'supervisor': now - float(self.sup.get('stamp', -1e9)) < 0.3,
                    'controller': now - self.ctl_seen_t < 0.3}
                if all(ready.values()):
                    self.ready_since = self.ready_since if self.ready_since is not None else now
                else:
                    self.ready_since = None
                    if now - self.last_wait_log > 5.0:
                        self.last_wait_log = now
                        self.get_logger().info('waiting for: ' + ', '.join(k for k, v in ready.items() if not v))
                if self.autostart and self.ready_since is not None and now - self.ready_since >= self.warmup_s:
                    self.mission_t0 = now
                    self.set_phase('DISCOVER')
                    self.event('MISSION_START', 'camera, perception, GCS, supervisor and controller live; '
                                                'preflight discovery window opened')
                self.status(now)
                return
            fused = self.est.all()
            rel = self.rel(now)
            if fused is None:
                if self.phase == 'DISCOVER' and rel > self.pf_timeout:
                    self.finish('PREFLIGHT_REJECTED', f'PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_{self.pf_timeout:.0f}S')
                self.status(now)
                return
            if self.phase != 'DISCOVER':
                for d in self.ids:
                    self.ident.observe(d, now, float(fused[d].position[2]))
            if rel > self.max_s and self.phase not in ('LAND', 'DONE'):
                self.stop_reason = 'MAX_SECONDS_REACHED'
                self.event('MISSION_TIME_LIMIT', f'{self.max_s:.0f} s')
                self.land('MISSION_TIME_LIMIT')
            sm = self.swarm_mode
            if sm == 'LAND' and self.phase not in ('LAND',):
                self.set_phase('LAND')
            t_exec = now + self.lead

            # Resume planning can take seconds for a large swarm. Keep servicing
            # ROS callbacks and let the supervisor command HOLD while it runs.
            if self.future_kind == 'resume' and self.future is not None and sm == 'HOLD':
                self.publish_refs(self.hold_at({d: fused[d].position for d in self.ids}), t_exec, 'ACQUIRE')
            if self.future_kind == 'resume' and self.future is not None and self.future.done():
                fut, self.future, self.future_kind = self.future, None, None
                try:
                    res = fut.result()
                except Exception as ex:  # noqa: BLE001
                    self.land(f'RESUME_EXCEPTION {ex}')
                else:
                    if sm == 'HOLD' and self.phase != 'LAND':
                        self.feed_planner(fused)
                        bad = self.planner._health(now)
                        if res.status == 'ACQUIRE' and not bad:
                            survivors = list(self.planner.ids)
                            # Provide a fresh reference before releasing HOLD, so the
                            # supervisor never switches the controller to IDLE.
                            self.publish_refs(self.hold_at({d: fused[d].position for d in self.ids}),
                                              t_exec, 'ACQUIRE')
                            self.set_phase('ACQUIRE')
                            self.wave_t0 = None
                            self.request('release', f'RESUMED_AFTER_HOLD survivors={survivors}')
                            self.event('RESUMED_AFTER_HOLD', f'survivors={survivors}')
                        elif bad and 'state stale/future' in bad:
                            self.event('RESUME_WAITING_FOR_FRESH_STATE', bad)
                        else:
                            self.land('RESUME_FAILED ' + str(res.info if res.status != 'ACQUIRE' else bad))

            # ===== phase machine (executive.Mission.run) =========================================
            if self.phase == 'DISCOVER':
                self.discover(now, rel, fused)
            if self.phase in ('TAKEOFF', 'SETTLE'):
                self.takeoff_settle(now, rel, fused, t_exec)
            if self.phase == 'PLAN':
                self.plan_phase(now, fused, t_exec)
            if self.phase == 'CBS_DEBUG':
                self.publish_refs(self.hold_at({d: fused[d].position for d in self.ids}), t_exec, 'SETTLE')
                self.publish_cbs_debug(self.cbs_debug)
                if now >= self.cbs_debug_until:
                    self.land('PLAN_FAILED ' + str(self.cbs_debug.get('conflicts', [])))
            if self.phase in ('ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'TRANSITION') and sm == 'CONTINUE':
                self.mission_phase(now, rel, fused)
            # resume after a cleared supervisor HOLD (the supervisor is another node: wait for its status to show
            # the release before another resume can be considered)
            if (self.sup.get('resume_ok') and sm == 'HOLD' and self.future is None
                    and now - self.last_release_t > 0.5 and self.sup.get('stamp', 0) > self.last_release_t):
                self.resume(now, fused)
            # mission end: everyone landed and disarmed
            dm = self.sup.get('drone_mode', {})
            if self.phase == 'LAND' and dm and all(dm.get(d) == 'DISARMED' for d in self.ids):
                fault_land = any(f[3] in ('LAND', 'DISARM') and not str(f[4]).startswith('MISSION_COMPLETE')
                                 for f in self.sup.get('faults', []))
                self.finish('TIMEOUT' if self.stop_reason == 'MAX_SECONDS_REACHED' else
                            ('FAULT_LANDING_COMPLETED' if fault_land else 'COMPLETED'), self.stop_reason)
            self.status(now)

        def discover(self, now, rel, fused):
            if rel > self.pf_timeout and self.preflight_ok < self.pf_frames:
                self.finish('PREFLIGHT_REJECTED', f'PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_{self.pf_timeout:.0f}S')
                return
            if rel > self.pf_timeout + 5.0:
                self.finish('PREFLIGHT_REJECTED', 'PREFLIGHT_STATE_UNCERTAIN_OR_NOT_GROUNDED')
                return
            if self.preflight_ok >= self.pf_frames and all(max(fused[d].pos_sigma) < 0.025 and
                                                           fused[d].status in ('TRACKING', 'PREDICTED') for d in self.ids):
                pc = self.pcfg
                obs = {d: fused[d].position.copy() for d in self.ids}
                mind = min(float(np.linalg.norm(obs[a][:2] - obs[b][:2])) for i, a in enumerate(self.ids) for b in self.ids[i + 1:])
                within = all(pc.x_min + .30 < p[0] < pc.x_max - .30 and pc.y_min + .30 < p[1] < pc.y_max - .30 for p in obs.values())
                grounded = all(abs(p[2]) < 0.08 for p in obs.values())
                why = None
                if mind < self.min_sep - 0.05:
                    why = f'PREFLIGHT_START_SPACING {mind:.3f}'
                elif not within:
                    why = 'PREFLIGHT_GROUND_GEOFENCE'
                elif not grounded:
                    why = 'PREFLIGHT_NOT_ON_GROUND'
                else:
                    try:
                        choose_formation(np.array([[*obs[d][:2], pc.hover_z] for d in self.ids]), self.tasks[0], pc)
                    except ValueError as ex:
                        why = 'PREFLIGHT_FORMATION_FOV ' + str(ex)
                if why:
                    self.finish('PREFLIGHT_REJECTED', why)
                    return
                self.home = {d: obs[d][:2].copy() for d in self.ids}
                self.takeoff_t0 = now
                for i, d in enumerate(self.ids):
                    self.t_start[d] = now + i * self.stagger
                self.set_phase('TAKEOFF')
                self.event('ARM_AFTER_PREFLIGHT', f'min_ground_sep={mind:.3f} homes=' +
                           ','.join(f'{d}:({p[0]:.2f},{p[1]:.2f})' for d, p in self.home.items()))

        def takeoff_settle(self, now, rel, fused, t_exec):
            disarmed = set(self.sup.get('disarmed', []))
            for d in self.ids:
                if now >= self.t_start[d] - 1e-9 and d not in self.armed_sent and d not in disarmed:
                    self.arm(d)
                    self.ident.commanded(d, now)
            bad = self.ident.evaluate(now)
            hz = self.pcfg.hover_z
            if bad:
                self.event('IDENTITY_MISMATCH', bad)
                self.land(f'IDENTITY_MISMATCH {bad}')
                return
            # executive.py measures this from mission start, where DISCOVER takes ~0.3 s; here discovery has real
            # sensor start-up time, so measure from the takeoff command instead.
            if self.phase == 'TAKEOFF' and now - self.takeoff_t0 > 10 + self.stagger * self.n:
                self.land('TAKEOFF_TIMEOUT')
                return
            if self.phase == 'TAKEOFF' and all(abs(fused[d].position[2] - hz) < 0.10 for d in self.ids):
                self.set_phase('SETTLE')
                self.settle_since = None
                self.event('ALTITUDE_REACHED')
            if self.phase == 'SETTLE':
                stable = all(np.linalg.norm(fused[d].velocity) < 0.14 and
                             np.linalg.norm(fused[d].position - np.array([*self.home[d], hz])) < 0.13 for d in self.ids)
                if stable:
                    self.settle_since = self.settle_since if self.settle_since is not None else now
                    if now - self.settle_since > 0.5:
                        self.set_phase('PLAN')
                else:
                    self.settle_since = None
                if now - self.takeoff_t0 > 25:
                    self.land('SETTLE_TIMEOUT')
                    return
            if self.phase in ('TAKEOFF', 'SETTLE'):
                refs = {}
                for d in self.ids:
                    z, vz, az = takeoff_profile(max(0.0, now - self.t_start[d]), hz, self.climb)
                    refs[d] = (np.array([*self.home[d], z]), np.array([0, 0, vz]), np.array([0, 0, az]))
                self.publish_refs(refs, t_exec, self.phase)

        def plan_phase(self, now, fused, t_exec):
            hz = self.pcfg.hover_z
            if self.future is None:
                self.feed_planner(fused)
                self.submit('plan', self._job_plan, self.tasks[self.task_i], now, list(self.ids))
                self.event('PLANNING_STARTED', self.tasks[self.task_i])
            if self.future_kind == 'plan' and self.future.done():
                fut, self.future, self.future_kind = self.future, None, None
                try:
                    res = fut.result()
                except Exception as ex:  # noqa: BLE001
                    self.land(f'PLAN_EXCEPTION {ex}')
                    return
                if res.status != 'ACQUIRE':
                    if res.info.get('cbs_debug'):
                        self.enter_cbs_debug(now, res.info['cbs_debug'], res.info.get('reason'))
                        return
                    self.land('PLAN_FAILED ' + str(res.info))
                    return
                self.event('HUNGARIAN_PLAN_ACCEPTED', f'{self.tasks[self.task_i]} {res.info}')
                self.set_phase('ACQUIRE')
                self.publish_refs(self.hold_at({d: [*self.home[d], hz] for d in self.ids}), t_exec, 'SETTLE')
                return
            # hover over home at hover_z while the worker plans (SETTLE semantics for the controller)
            self.publish_refs(self.hold_at({d: [*self.home[d], hz] for d in self.ids}), t_exec, 'SETTLE')

        def mission_phase(self, now, rel, fused):
            t_exec = now + self.lead
            if self.future is not None:
                if not self.future.done():
                    if self.hold_refs is not None:
                        self.publish_refs(self.hold_refs[0], t_exec, self.hold_refs[1])
                    return
                fut, kind = self.future, self.future_kind
                self.future, self.future_kind = None, None
                try:
                    res = fut.result()
                except Exception as ex:  # noqa: BLE001
                    self.land(f'{kind.upper()}_EXCEPTION {ex}')
                    return
                if kind == 'transition':
                    if res.status != 'ACQUIRE':
                        if res.info.get('cbs_debug'):
                            self.enter_cbs_debug(now, res.info['cbs_debug'], res.info.get('reason'))
                            return
                        self.land('TRANSITION_PLAN_FAILED ' + str(res.info))
                        return
                    self.set_phase('ACQUIRE')
                elif kind == 'recovery_replan':
                    if res.status == 'ACQUIRE':
                        self.event('LOCAL_RECOVERY_REPLAN_SAME_SLOTS')
                    else:
                        self.request('hold', f'PLANNER {res.status}: {res.info.get("reason")}')
                        self.event('PLANNER_FAULT_HOLD', res.info.get('reason'))
                        return
                self.hold_refs = None
            self.feed_planner(fused)
            prev_status = self.planner.status
            out = self.planner.step(now)
            self.planner_counts[out.status] += 1
            if out.status == 'RECOVERY' and prev_status != 'RECOVERY':
                trk = {d: round(float(np.linalg.norm(fused[d].position - out.setpoints[d].position)), 3)
                       for d in self.ids if d in out.setpoints} if out.setpoints else {}
                self.event('PLANNER_RECOVERY', f'est-vs-ref={trk} info=' +
                           json.dumps({k: v for k, v in out.info.items() if k in ('risks', 'warnings', 'reason', 'brake',
                                       'safety_mode', 'pairs')}, default=str)[:300])
            if out.status == 'RECOVERY' and out.info.get('replan_ready'):
                pos = {d: (self.last_setpoints[d].position if self.last_setpoints and d in self.last_setpoints
                           else fused[d].position) for d in self.ids}
                self.hold_refs = (self.hold_at(pos), 'RECOVERY')
                self.submit('recovery_replan', self.planner.replan_after_recovery, now)
                self.publish_refs(self.hold_refs[0], t_exec, 'RECOVERY')
                return
            if out.status in ('BLOCKED', 'REPLAN_REQUIRED'):
                self.request('hold', f'PLANNER {out.status}: {out.info.get("reason")}')
                self.event('PLANNER_FAULT_HOLD', out.info.get('reason'))
                return
            if not out.setpoints:
                return
            refs = {d: (r.position, r.velocity, r.acceleration) for d, r in out.setpoints.items()}
            stamp = next(iter(out.setpoints.values())).stamp
            self.set_phase(out.status)
            self.last_setpoints = out.setpoints
            if self.phase == 'WAVE' and self.wave_t0 is None:
                self.wave_t0 = now
                self.event('WAVE_STARTED', self.tasks[self.task_i])
            if self.phase == 'WAVE' and now - self.wave_t0 >= self.wave_s and self.planner.stop_tau is None:
                self.planner.stop()
                self.event('WAVE_STOP_REQUESTED')
            self.publish_refs(refs, stamp, out.status)
            if self.phase == 'COMPLETE':
                self.task_i += 1
                self.wave_t0 = None
                if self.task_i < len(self.tasks):
                    self.event('FORMATION_TRANSITION', self.tasks[self.task_i])
                    self.feed_planner(fused)
                    self.hold_refs = (refs, 'COMPLETE')
                    self.set_phase('TRANSITION')
                    self.submit('transition', self._job_plan, self.tasks[self.task_i], now, list(self.planner.ids))
                else:
                    self.event('LANDING_STARTED')
                    self.land('MISSION_COMPLETE_LANDING')

        def resume(self, now, fused):
            """executive.py: resume after the supervisor reports the HOLD cause cleared for 1 s."""
            dm = self.sup.get('drone_mode', {})
            disarmed = set(self.sup.get('disarmed', []))
            if self.phase in ('TAKEOFF', 'SETTLE'):
                self.resume_count += 1
                if self.resume_count > 3:
                    self.land('TOO_MANY_RESUMES')
                    return
                hz = self.pcfg.hover_z
                for d in self.ids:            # re-base each ramp on the current estimated height (no reference jump)
                    lo, hi = 0.0, 60.0
                    for _ in range(40):
                        mid = 0.5 * (lo + hi)
                        if takeoff_profile(mid, hz, self.climb)[0] < fused[d].position[2]:
                            lo = mid
                        else:
                            hi = mid
                    self.t_start[d] = now - 0.5 * (lo + hi)
                self.request('release', 'RESUMED_TAKEOFF_AFTER_HOLD')
                self.event('RESUMED_TAKEOFF_AFTER_HOLD')
            elif self.phase in ('ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'TRANSITION', 'PLAN'):
                # A momentarily stale estimate is not a reason to abandon HOLD;
                # wait for a fresh sample before taking the planning snapshot.
                self.feed_planner(fused)
                bad = self.planner._health(now)
                if bad and 'state stale/future' in bad:
                    return
                self.resume_count += 1
                if self.resume_count > 3:
                    self.land('TOO_MANY_RESUMES')
                    return
                survivors = [d for d in self.ids if d not in disarmed and dm.get(d) != 'LAND']
                self.submit('resume', self.planner.resume_after_hold, now, survivors)

        # ------------------------------------------------------------------ status / report
        def status(self, now):
            self.status_pub.publish(json_msg({
                'phase': self.phase, 'controller_phase': self.ctl_phase, 'mission_t0': self.mission_t0,
                'stamp': now, 't_rel': round(self.rel(now), 3), 'task': self.tasks[min(self.task_i, len(self.tasks) - 1)],
                'tasks': self.tasks, 'task_index': self.task_i, 'planner_status': self.planner.status,
                'planning_in_progress': self.future is not None, 'swarm_mode': self.swarm_mode,
                'outcome': self.outcome, 'stop_reason': self.stop_reason, 'events': self.events[-12:]}))

        def finish(self, outcome, reason):
            if self.phase == 'DONE':
                return
            self.outcome = outcome
            self.stop_reason = reason
            self.set_phase('DONE')
            self.event('MISSION_END', f'{outcome} {reason or ""}')
            self.write_report()
            self.status(self.now())
            self.finished_wall_time = time.monotonic()

        def write_report(self):
            if self.report_written:
                return
            self.report_written = True
            rep = dict(
                config=dict(n=self.n, tasks=self.tasks, wave_s=self.wave_s, max_seconds=self.max_s,
                            transition_planner=self.pcfg.transition_planner),
                outcome=self.outcome, stop_reason=self.stop_reason, mission_seconds=round(self.rel(), 2),
                events=self.events, faults_logged=self.sup.get('faults', []),
                supervisor_stats=self.sup.get('stats'), supervisor_final_modes=self.sup.get('drone_mode'),
                controller_status_counts=dict(self.ctl_counts), controller_tier_counts_by_phase=dict(self.tier_counts),
                controller_emergency_ticks=self.emergency_ticks, planner_status_counts=dict(self.planner_counts),
                phase_seconds={a: round(b, 2) for a, b in self.phase_time.items()},
                perception=self.perception_status, camera=self.camera_status,
                plant=dict(hard_landings=self.plant_status.get('hard_landings'),
                           touchdown_impact_speeds_m_s=self.plant_status.get('touchdown_impact_speeds_m_s'),
                           rc_packets_sent=self.plant_status.get('rc_packets_sent'),
                           rc_packets_lost=self.plant_status.get('rc_packets_lost'),
                           faults_injected=self.plant_status.get('faults_injected')),
                truth_forwarded_to_estimator=False,
                notes=['Truth-based metrics (min separation, tracking/estimation error) are in the logger run folder '
                       '(summary.txt / timeseries.csv) and /swarm/metrics, computed from ground truth outside the GCS.',
                       'Yaw is not estimated from vision; the IMU heading is used.',
                       'Firmware RC-loss failsafe in the plant is an ASSUMPTION; Pluto behaviour is UNVERIFIED.'])
            d = self.report_dir or os.path.expanduser('~/swarm_sim_logs')
            try:
                os.makedirs(d, exist_ok=True)
                path = os.path.join(d, f'mission_v4_n{self.n}_report.json')
                with open(path, 'w') as fh:
                    json.dump(rep, fh, indent=2, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
                self.get_logger().info(f'MISSION {self.outcome}: report written to {path}')
            except OSError as e:
                self.get_logger().error(f'could not write report: {e}')

    node = V4ExecutiveNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.finished_wall_time is not None and time.monotonic()-node.finished_wall_time >= 1.0:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        # Humble may fail to convert an in-flight message during SIGINT teardown.
        if rclpy.ok() or 'Unable to convert call argument to Python object' not in str(exc):
            raise
    finally:
        if node.phase not in ('DONE',) and node.mission_t0 is not None:
            node.outcome = node.outcome if node.outcome != 'RUNNING' else 'ENDED'
            node.stop_reason = node.stop_reason or 'SHUTDOWN'
            node.write_report()
        node.pool.shutdown(wait=True, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
