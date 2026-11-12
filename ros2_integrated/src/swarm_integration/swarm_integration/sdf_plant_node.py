#!/usr/bin/env python3
"""ROS 2 plant driven by the supplied Pluto 1.2 (Primus V5) SDF.

Replaces ``plant_node`` / ``pybullet_plant_node`` with a true 6-DoF rigid body:
SDF mass + full inertia tensor + rotor positions, 4 rotors with first-order speed lag,
an emulated on-board angle-mode flight controller (RC packet -> attitude -> motors),
quadratic drag against a wind field, ground contact, delayed camera/baro sensors that
read the marker on the airframe (so tilt really moves the measured point).

Topics are identical to the other plants, so every other node is unchanged.
Extra: /swarm/<id>/ground_truth_rpy, /swarm/plant_status (JSON), /swarm/wind.
SIMULATION ONLY. Propulsion/FC constants are assumptions until measured.
"""
import json
import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from .plant import initial_positions
from .pluto_dynamics import FcParams, MotorParams, PlutoSwarm, load_sdf_params
from .ros_helpers import to_stamp

MAX_SUBSTEP = 0.002


def main(args=None):
    rclpy.init(args=args)

    class SdfPlantNode(Node):
        def __init__(self):
            super().__init__('swarm_sdf_plant')
            mp, fp = MotorParams(), FcParams()
            defaults = [
                ('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('viewer', 'none'),
                ('sdf_path', ''), ('plant_hz', 100.0), ('camera_hz', 30.0), ('baro_hz', 20.0),
                ('heading_hz', 50.0), ('camera_capture_delay_s', 0.02),
                ('baro_capture_delay_s', 0.10), ('camera_sigma_xy_m', 0.006),
                ('camera_sigma_z_m', 0.008), ('baro_sigma_m', 0.045), ('baro_bias_m', 0.065),
                ('baro_bias_walk_m_per_sqrt_s', 0.002), ('heading_sigma_rad', 0.005),
                ('camera_marker_compensation', True), ('command_timeout_s', 0.16), ('rc_link_delay_s', 0.015), ('random_seed', 17),
                ('camera_dropout_start_s', -1.0), ('camera_dropout_duration_s', 2.0),
                ('inject_headon_start_s', -1.0), ('headon_speed', 0.30),
                ('enable_wind', True), ('wind_mean_x', 0.40), ('wind_mean_y', 0.20),
                ('wind_mean_z', 0.00), ('wind_gust_amp', 0.15), ('wind_gust_freq', 0.40),
                ('wind_turb_sigma', 0.05), ('wind_ramp_s', 6.0),
                # propulsion / FC assumptions (see pluto_dynamics.py)
                ('twr', mp.twr), ('omega_max', mp.omega_max), ('c_q', mp.c_q),
                ('tau_motor_s', mp.tau_motor_s), ('drag_lin', mp.drag_lin),
                ('drag_quad', mp.drag_quad), ('thrust_scale', mp.thrust_scale),
                ('k_angle', fp.k_angle), ('kp_rate', fp.kp_rate), ('ki_rate', fp.ki_rate),
                ('kd_rate', fp.kd_rate), ('hover_rc', fp.hover_rc),
            ]
            for k, v in defaults:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value

            self.ids = sorted(g('drone_ids'))
            self.n = len(self.ids)
            self.rng = np.random.default_rng(int(g('random_seed')))
            sdf = load_sdf_params(g('sdf_path') or None)
            mp = MotorParams(twr=g('twr'), omega_max=g('omega_max'), c_q=g('c_q'),
                             tau_motor_s=g('tau_motor_s'), drag_lin=g('drag_lin'),
                             drag_quad=g('drag_quad'), thrust_scale=g('thrust_scale'))
            fp = FcParams(k_angle=g('k_angle'), kp_rate=g('kp_rate'), ki_rate=g('ki_rate'),
                          kd_rate=g('kd_rate'), hover_rc=g('hover_rc'))
            self.sw = PlutoSwarm(self.n, initial_positions(self.n), sdf, mp, fp,
                                 seed=int(g('random_seed')))
            self.sw.settle(6.0)
            self.get_logger().info(
                f"Pluto 1.2 SDF model: {sdf['source']} | mass {sdf['mass']*1000:.1f} g | "
                f"Ixx {sdf['J'][0,0]:.3e} Iyy {sdf['J'][1,1]:.3e} Izz {sdf['J'][2,2]:.3e} kg m2 | "
                f"hover {self.sw.om.mean():.0f}/{mp.omega_max:.0f} rad/s")

            self.wind_on = bool(g('enable_wind'))
            self.wind_mean = np.array([g('wind_mean_x'), g('wind_mean_y'), g('wind_mean_z')], float)
            self.gust_amp = float(g('wind_gust_amp'))
            self.gust_f = float(g('wind_gust_freq'))
            self.turb_sigma = float(g('wind_turb_sigma'))
            self.wind_ramp = max(1e-3, float(g('wind_ramp_s')))
            self.turb = np.zeros((self.n, 3))
            self.gust_phase = self.rng.uniform(0, 2 * math.pi, (self.n, 2))
            self.headon_start = float(g('inject_headon_start_s'))
            self.headon_speed = float(g('headon_speed'))
            self.headon_done = False

            self.cmd_timeout = float(g('command_timeout_s'))
            self.rc_delay = float(g('rc_link_delay_s'))
            self.rc_queue = deque()
            self.rc_active = np.tile([1500., 1500., 1500., self.sw.fp.hover_rc], (self.n, 1))
            self.rc_neutral = self.rc_active.copy()
            self.rc_applied_t = -math.inf
            self.first_cmd_t = None
            self.marker_comp = bool(g('camera_marker_compensation'))
            self.marker_h = float(self.sw.marker_h)
            self.cap_cam = float(g('camera_capture_delay_s'))
            self.cap_baro = float(g('baro_capture_delay_s'))
            self.xy_sigma = float(g('camera_sigma_xy_m'))
            self.z_sigma = float(g('camera_sigma_z_m'))
            self.baro_sigma = float(g('baro_sigma_m'))
            self.baro_bias = np.full(self.n, float(g('baro_bias_m')))
            self.baro_walk = float(g('baro_bias_walk_m_per_sqrt_s'))
            self.head_sigma = float(g('heading_sigma_rad'))
            self.drop_start = float(g('camera_dropout_start_s'))
            self.drop_dur = float(g('camera_dropout_duration_s'))
            self.start_t = None
            self.last_t = None
            self.yaw_bias_acc = np.zeros(self.n)
            self.hist = deque(maxlen=200)
            self.step_ms = deque(maxlen=500)

            self.cam_pub, self.baro_pub, self.head_pub = {}, {}, {}
            self.gt_pub, self.rpy_pub = {}, {}
            self.wind_pub = self.create_publisher(Vector3Stamped, '/swarm/wind', 10)
            self.status_pub = self.create_publisher(String, '/swarm/plant_status', 10)
            for d in self.ids:
                self.cam_pub[d] = self.create_publisher(PoseWithCovarianceStamped, f'/swarm/{d}/camera_pose', 10)
                self.baro_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/baro_sample', 10)
                self.head_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/imu_heading', 10)
                self.gt_pub[d] = self.create_publisher(Odometry, f'/swarm/{d}/ground_truth', 10)
                self.rpy_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/ground_truth_rpy', 10)
            self.create_subscription(String, '/swarm/rc_candidates', self.on_candidate, 10)

            self.viewer = None
            self._setup_viewer(str(g('viewer')).lower())

            self.plant_dt = 1.0 / float(g('plant_hz'))
            self.create_timer(self.plant_dt, self.step_physics)
            self.create_timer(1.0 / float(g('camera_hz')), self.camera_cb)
            self.create_timer(1.0 / float(g('baro_hz')), self.baro_cb)
            self.create_timer(1.0 / float(g('heading_hz')), self.heading_cb)
            self.create_timer(0.5, self.status_cb)
            self.get_logger().info(
                f'SDF 6-DoF plant ready: {self.n} drones, viewer={str(g("viewer"))}, wind={self.wind_on}')

        # --------------------------------------------------------- helpers
        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _setup_viewer(self, kind):
            if kind in ('', 'none', 'false'):
                return
            try:
                from .pluto_viewer import make_viewer
                self.viewer = make_viewer(kind, self.ids, self.sw)
                self.create_timer(1.0 / 30.0, self.viewer_cb)
            except Exception as e:  # viewer must never break the simulation
                self.get_logger().error(f'viewer "{kind}" disabled: {e}')

        def viewer_cb(self):
            if self.viewer is not None:
                self.viewer.update(self.sw.p, self.sw.q, self.sw.om, 1.0 / 30.0)

        def on_candidate(self, m):
            try:
                obj = json.loads(m.data)
                if not obj.get('preview_only', False) or obj.get('drone_ids') != self.ids:
                    return
                inc = obj.get('rc_preview', {})
                if set(inc) != set(self.ids):
                    return
                rc = np.array([inc[d] for d in self.ids], float)
                if rc.shape != (self.n, 4) or not np.isfinite(rc).all():
                    return
                t = self.now()
                if self.first_cmd_t is None:
                    self.first_cmd_t = t
                self.rc_queue.append((t + self.rc_delay, t, np.clip(rc, 1000.0, 2000.0)))
            except Exception:
                return

        def wind_at(self, t, dt):
            if not self.wind_on or self.first_cmd_t is None:
                return np.zeros((self.n, 3)), np.zeros(3)
            e = t - self.first_cmd_t
            ramp = min(1.0, e / self.wind_ramp)
            om = 2 * math.pi * self.gust_f
            # Gusts are frozen-turbulence: one travelling wave advected by the mean wind, so
            # neighbouring drones (0.5 m apart) see almost the same gust, slightly delayed.
            u = self.wind_mean[:2]
            speed = max(0.3, float(np.linalg.norm(u)))
            along = (self.sw.p[:, :2] @ (u / max(1e-6, np.linalg.norm(u)))) if np.linalg.norm(u) > 1e-6 \
                else np.zeros(self.n)
            ph = -om * along / speed
            gust = self.gust_amp * np.stack([np.cos(om * e + ph),
                                             np.sin(om * e + ph + 0.7),
                                             0.15 * np.sin(2 * (om * e + ph))], axis=1)
            tau = 1.0                                     # OU turbulence, 1 s correlation
            self.turb += (-self.turb / tau) * dt + self.turb_sigma * math.sqrt(2 * dt / tau) * \
                self.rng.normal(size=(self.n, 3))
            w = ramp * (self.wind_mean[None, :] + gust + self.turb)
            return w, w.mean(axis=0)

        def lookup(self, tq):
            """Interpolate (marker_pos, p, yaw) history at time tq."""
            h = self.hist
            if not h:
                return None
            if tq <= h[0][0]:
                return h[0][1:]
            if tq >= h[-1][0]:
                return h[-1][1:]
            for i in range(len(h) - 1, 0, -1):
                if h[i - 1][0] <= tq <= h[i][0]:
                    a = (tq - h[i - 1][0]) / max(1e-9, h[i][0] - h[i - 1][0])
                    return tuple(h[i - 1][j] * (1 - a) + h[i][j] * a for j in (1, 2, 3))
            return h[-1][1:]

        # --------------------------------------------------------- physics
        def step_physics(self):
            wall0 = time.perf_counter()
            t = self.now()
            if self.start_t is None:
                self.start_t = t
            dt = self.plant_dt if self.last_t is None else t - self.last_t
            self.last_t = t
            if not 0.001 <= dt <= 0.06:
                return

            if (self.headon_start >= 0 and not self.headon_done
                    and t - self.start_t >= self.headon_start and self.n >= 4):
                self.headon_done = True
                ia = (self.n - 1) // 2
                self.sw.v[ia, 0] += self.headon_speed / 2
                self.sw.v[ia + 1, 0] -= self.headon_speed / 2
                self.get_logger().warn(
                    f'INJECTED HEAD-ON VELOCITY: {self.ids[ia]} / {self.ids[ia+1]} at {self.headon_speed:.2f} m/s')

            wind, wind_mean = self.wind_at(t, dt)
            nsub = max(1, int(math.ceil(dt / MAX_SUBSTEP)))
            sub = dt / nsub
            for k in range(nsub):
                ts = t - dt + (k + 1) * sub
                while self.rc_queue and self.rc_queue[0][0] <= ts:
                    _, recv_t, rc = self.rc_queue.popleft()
                    self.rc_active = rc
                    self.rc_applied_t = recv_t
                rc_use = self.rc_active if (ts - self.rc_applied_t) <= self.cmd_timeout else self.rc_neutral
                self.sw.step(rc_use, sub, wind)
            self.yaw_bias_acc += self.sw.yaw_bias * dt

            rpy = self.sw.rpy()
            self.hist.append((t, self.sw.marker_position().copy(), self.sw.p.copy(), rpy[:, 2].copy()))
            stamp = to_stamp(t)
            if self.wind_on:
                wm = Vector3Stamped()
                wm.header.frame_id = 'map'
                wm.header.stamp = stamp
                wm.vector.x, wm.vector.y, wm.vector.z = map(float, wind_mean)
                self.wind_pub.publish(wm)
            for i, d in enumerate(self.ids):
                gt = Odometry()
                gt.header.frame_id = 'map'
                gt.child_frame_id = 'map'
                gt.header.stamp = stamp
                gt.pose.pose.position.x, gt.pose.pose.position.y, gt.pose.pose.position.z = map(float, self.sw.p[i])
                q = self.sw.q[i]
                gt.pose.pose.orientation.w, gt.pose.pose.orientation.x = float(q[0]), float(q[1])
                gt.pose.pose.orientation.y, gt.pose.pose.orientation.z = float(q[2]), float(q[3])
                gt.twist.twist.linear.x, gt.twist.twist.linear.y, gt.twist.twist.linear.z = map(float, self.sw.v[i])
                self.gt_pub[d].publish(gt)
                rm = Vector3Stamped()
                rm.header.frame_id = 'map'
                rm.header.stamp = stamp
                rm.vector.x, rm.vector.y, rm.vector.z = map(float, rpy[i])
                self.rpy_pub[d].publish(rm)
            self.step_ms.append((time.perf_counter() - wall0) * 1e3)

        # --------------------------------------------------------- sensors
        def camera_cb(self):
            now = self.now()
            if self.start_t is not None and self.drop_start >= 0:
                e = now - self.start_t
                if self.drop_start <= e < self.drop_start + self.drop_dur:
                    return
            snap = self.lookup(now - self.cap_cam)
            if snap is None:
                return
            marker = snap[0]
            for i, d in enumerate(self.ids):
                # The camera sees the marker on top of the airframe. The detector subtracts the
                # calibrated *vertical* marker height; the tilt-dependent part stays as real error.
                centre = marker[i] - np.array([0.0, 0.0, self.marker_h]) if self.marker_comp else marker[i]
                noisy = centre + self.rng.normal(0, [self.xy_sigma, self.xy_sigma, self.z_sigma])
                m = PoseWithCovarianceStamped()
                m.header.frame_id = 'map'
                m.header.stamp = to_stamp(now - self.cap_cam)
                m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, noisy)
                m.pose.pose.orientation.w = 1.0
                m.pose.covariance[0] = self.xy_sigma ** 2
                m.pose.covariance[7] = self.xy_sigma ** 2
                m.pose.covariance[14] = self.z_sigma ** 2
                self.cam_pub[d].publish(m)

        def baro_cb(self):
            now = self.now()
            snap = self.lookup(now - self.cap_baro)
            if snap is None:
                return
            self.baro_bias += self.rng.normal(0, self.baro_walk * math.sqrt(0.05), self.n)
            for i, d in enumerate(self.ids):
                m = Vector3Stamped()
                m.header.frame_id = 'map'
                m.header.stamp = to_stamp(now - self.cap_baro)
                m.vector.z = float(snap[1][i, 2] + self.baro_bias[i] + self.rng.normal(0, self.baro_sigma))
                m.vector.x = float(self.sw.v[i, 2] + self.rng.normal(0, 0.05))
                m.vector.y = self.baro_sigma
                self.baro_pub[d].publish(m)

        def heading_cb(self):
            now = self.now()
            yaw = self.sw.rpy()[:, 2]
            for i, d in enumerate(self.ids):
                m = Vector3Stamped()
                m.header.frame_id = 'map'
                m.header.stamp = to_stamp(now)
                m.vector.z = float(yaw[i] + self.yaw_bias_acc[i] + self.rng.normal(0, self.head_sigma))
                self.head_pub[d].publish(m)

        def status_cb(self):
            rpy = self.sw.rpy()
            tilt = np.degrees(np.hypot(rpy[:, 0], rpy[:, 1]))
            ms = np.array(self.step_ms) if self.step_ms else np.zeros(1)
            m = String()
            m.data = json.dumps({
                'model': 'pluto_1_2 SDF 6-DoF', 'mass_g': round(self.sw.m * 1e3, 2),
                'max_tilt_deg': round(float(tilt.max()), 2),
                'motor_saturation_max': round(float(self.sw.sat_frac.max()), 3),
                'rotor_rad_s_min': round(float(self.sw.om.min()), 0),
                'rotor_rad_s_max': round(float(self.sw.om.max()), 0),
                'physics_tick_ms_p50': round(float(np.percentile(ms, 50)), 2),
                'physics_tick_ms_p99': round(float(np.percentile(ms, 99)), 2),
                'on_ground': int(self.sw.on_ground.sum()),
                **(self.viewer.stats() if self.viewer is not None and hasattr(self.viewer, 'stats') else {})})
            self.status_pub.publish(m)

    node = SdfPlantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.viewer is not None:
            node.viewer.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
