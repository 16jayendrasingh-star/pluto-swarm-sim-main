"""ROS 2 GCS state estimator for RGB-ONLY (monocular) cameras: pixel ray + marker-size range + barometer.

Drop-in alternative to estimator_node (v4 / RGB-D) with IDENTICAL output interfaces:
    /swarm/<id>/estimated_state   nav_msgs/Odometry (x y z, vx vy vz, 6x6 pos/vel covariance incl. x-y-z cross terms)
    /swarm/<id>/estimator_health  JSON (status, flight_ready, age_s{xy,cam1,cam2,baro}, pos_sigma_m, ...)
    /swarm/<id>/heading           Vector3Stamped (IMU heading pass-through, as in estimator_node)
Inputs
    /swarm/perception/detections  JSON from v4_rgb_perception_node / hw_vision_node(rgb_rays): each detection carries
                                  'ray' {o, d, sigma_ang, range_m, sigma_range_m, lift_m}. Detections without a ray are
                                  counted and ignored (no height from an unreliable point).
    /swarm/<id>/baro_sample       barometer altitude (primary height source; bias-corrected inside the filter)
    /swarm/<id>/telemetry         'armed' flag: a disarmed drone on the floor anchors height = 0
    /swarm/<id>/imu_heading, /swarm/time_sync/status
Implementation and rationale: swarm_v4/rgb/estimator.py, docs/RGB_ESTIMATOR.md. No ground truth is read.
"""
import json
import math

from swarm_v4.rgb.estimator import RgbConfig, SwarmRgbEstimator
from .ros_helpers import seconds, to_stamp


def main():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Vector3Stamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    class RgbEstimatorNode(Node):
        def __init__(self):
            super().__init__('swarm_gcs_rgb')
            defaults = [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('publish_hz', 50.0), ('command_delay_s', 0.03),
                        ('minimum_warmup_s', 0.40), ('flight_ready_sigma_m', 0.06), ('ready_max_xy_age_s', 0.35),
                        ('ready_max_z_age_s', 0.35), ('marker_lift_m', 0.015), ('q_xy', 0.6), ('q_z', 1.2), ('range_min_dt_s', 0.10), ('range_var_scale', 4.0),
                        ('baro_bias_rw', 0.010), ('inv_range_bias_rw', 2e-5), ('sigma_ext_m', 0.010),
                        ('max_measurement_age_s', 0.8), ('xy_tracking_s', 0.30), ('xy_degraded_s', 0.60),
                        ('xy_lost_s', 1.0), ('z_lost_s', 1.2)]
            for k, v in defaults:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = list(g('drone_ids'))
            self.delay = float(g('command_delay_s'))
            self.warmup = float(g('minimum_warmup_s'))
            self.ready_sigma = float(g('flight_ready_sigma_m'))
            self.ready_xy_age = float(g('ready_max_xy_age_s'))
            self.ready_z_age = float(g('ready_max_z_age_s'))
            cfg = RgbConfig(lift_m=float(g('marker_lift_m')), q_xy=float(g('q_xy')), q_z=float(g('q_z')),
                            baro_bias_rw=float(g('baro_bias_rw')), range_min_dt_s=float(g('range_min_dt_s')),
                            range_var_scale=float(g('range_var_scale')), inv_range_bias_rw=float(g('inv_range_bias_rw')),
                            sigma_ext_m=float(g('sigma_ext_m')), max_age_s=float(g('max_measurement_age_s')),
                            xy_tracking_s=float(g('xy_tracking_s')), xy_degraded_s=float(g('xy_degraded_s')),
                            xy_lost_s=float(g('xy_lost_s')), z_lost_s=float(g('z_lost_s')))
            self.est = SwarmRgbEstimator(self.ids, cfg)
            self.first_camera, self.last_heading, self.last_det_recv = {}, {}, {}
            self.no_ray = 0
            self.drone_clock_offset_s = {}
            self.create_subscription(String, '/swarm/time_sync/status', self.on_clock_sync, 10)
            self.create_subscription(String, '/swarm/perception/detections', self.on_detections, 20)
            self.odom, self.health, self.heading = {}, {}, {}
            for d in self.ids:
                self.odom[d] = self.create_publisher(Odometry, f'/swarm/{d}/estimated_state', 10)
                self.health[d] = self.create_publisher(String, f'/swarm/{d}/estimator_health', 10)
                self.heading[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/heading', 10)
                self.create_subscription(Vector3Stamped, f'/swarm/{d}/baro_sample',
                                         lambda m, id=d: self.on_baro(id, m), 10)
                self.create_subscription(Vector3Stamped, f'/swarm/{d}/imu_heading',
                                         lambda m, id=d: self.on_heading(id, m), 10)
                self.create_subscription(String, f'/swarm/{d}/telemetry', lambda m, id=d: self.on_telemetry(id, m), 10)
            self.create_timer(1 / float(g('publish_hz')), self.tick)
            self.get_logger().info('RGB-only estimator (ray + range + barometer). Not hardware validated.')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_clock_sync(self, m):
            try:
                offsets = json.loads(m.data).get('offsets_s') or {}
                self.drone_clock_offset_s = {d: float(v) for d, v in offsets.items() if math.isfinite(float(v))}
            except (ValueError, TypeError, AttributeError):
                return

        def gcs_time(self, d, drone_stamp_s):
            return drone_stamp_s - self.drone_clock_offset_s.get(d, 0.0)

        def on_detections(self, m):
            t = self.now()
            try:
                fr = json.loads(m.data)
                t_cap = float(fr['t_capture'])
                for x in fr.get('detections', []):
                    d = x['drone_id']
                    if d not in self.ids:
                        continue
                    ray = x.get('ray')
                    if not ray:
                        self.no_ray += 1
                        continue
                    ok = self.est.drones[d].add_camera(
                        t_cap, t, ray['o'], ray['d'], float(ray['sigma_ang']), float(ray['range_m']),
                        float(ray['sigma_range_m']), max(float(x.get('quality', 1.0)), 0.3), t)
                    self.last_det_recv[d] = t
                    if ok:
                        self.first_camera.setdefault(d, t)
            except (ValueError, TypeError, KeyError):
                return

        def on_baro(self, d, m):
            if m.header.frame_id != 'map':
                return
            t = self.now()
            z, sig = float(m.vector.z), float(m.vector.y)
            if not (math.isfinite(z) and math.isfinite(sig) and 0 < sig < 2):
                return
            self.est.drones[d].add_baro(self.gcs_time(d, seconds(m.header.stamp)), t, z, sig, t)

        def on_telemetry(self, d, m):
            try:
                x = json.loads(m.data)
                armed = x.get('armed')
                if isinstance(armed, bool):
                    t = self.now()
                    self.est.drones[d].add_armed(min(float(x.get('stamp', t)), t), armed, t)
            except (ValueError, TypeError):
                return

        def on_heading(self, d, m):
            if m.header.frame_id != 'map' or not math.isfinite(m.vector.z):
                return
            self.last_heading[d] = (self.gcs_time(d, seconds(m.header.stamp)), float(m.vector.z), self.now())

        def tick(self):
            now = self.now()
            for d in self.ids:
                if d not in self.first_camera:
                    continue
                try:
                    s = self.est.get_state(d, now, self.delay)
                except (ValueError, KeyError):
                    continue
                ages = s.freshness
                xy = float(ages.get('xy', math.inf))
                z_age = min(float(ages.get('range', math.inf)), float(ages.get('baro', math.inf)))
                ready = (now - self.first_camera[d] >= self.warmup and s.status in ('TRACKING', 'PREDICTED')
                         and max(s.pos_sigma) < self.ready_sigma and xy <= self.ready_xy_age
                         and z_age <= self.ready_z_age)
                m = Odometry()
                m.header.frame_id = 'map'
                m.child_frame_id = 'map'
                m.header.stamp = to_stamp(s.control_time)
                m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, s.position)
                m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = map(float, s.velocity)
                m.pose.pose.orientation.w = 1.0
                for i in range(3):
                    for j in range(3):
                        m.pose.covariance[6 * i + j] = float(s.covariance[i, j])
                        m.twist.covariance[6 * i + j] = float(s.covariance[3 + i, 3 + j])
                self.odom[d].publish(m)
                h = String()
                h.data = json.dumps({
                    'drone_id': d, 'status': s.status, 'flight_ready': bool(ready),
                    # same keys the executive / supervisor read; cam1 = last accepted camera sample, cam2 unused
                    'age_s': {'xy': xy if math.isfinite(xy) else None,
                              'cam1': float(ages['cam1']) if math.isfinite(ages['cam1']) else None,
                              'cam2': None,
                              'range': float(ages['range']) if math.isfinite(ages['range']) else None,
                              'baro': float(ages['baro']) if math.isfinite(ages['baro']) else None},
                    'max_pos_sigma_m': float(max(s.pos_sigma)), 'pos_sigma_m': [float(x) for x in s.pos_sigma],
                    'max_vel_sigma_m_s': float(max(s.vel_sigma)),
                    'last_detection_receive_t': self.last_det_recv.get(d), 'rejected': dict(s.rejected),
                    'adaptive': {k: float(v) for k, v in s.health.items()},
                    'baro_bias_m': float(s.baro_bias_m), 'baro_bias_sigma_m': float(s.baro_bias_sigma_m),
                    'inv_range_bias_per_m': float(s.inv_range_bias), 'filter_ms': float(s.compute_latency_ms),
                    'detections_without_ray': self.no_ray, 'predicted_to_s': float(s.control_time),
                    'source': 'GCS_RGB_ONLY'})
                self.health[d].publish(h)
                hd = self.last_heading.get(d)
                if hd and 0 <= now - hd[2] <= 0.12 and 0 <= now - hd[0] <= 0.15:
                    msg = Vector3Stamped()
                    msg.header.frame_id = 'map'
                    msg.header.stamp = to_stamp(hd[0])
                    msg.vector.z = hd[1]
                    self.heading[d].publish(msg)

    rclpy.init()
    node = RgbEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
