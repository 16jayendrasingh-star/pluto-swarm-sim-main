"""ROS 2 GCS multi-drone state estimation node wrapping SwarmFusion filter.

WHAT THIS FILE DOES:
  Fuses simulated overhead camera marker detections (ArUco / RGB-D), barometer altitude samples,
  and IMU yaw heading data into smooth 3D position and velocity state estimates for each drone.

HOW IT WORKS:
  1. Measurement Ingestion:
     - Subscribes to camera pose / perception detections, barometer pressure/altitude, and IMU heading.
     - Supports both legacy v3 single-camera modes and v4 multi-detection RGB-D frames with quality weights.
  2. Fixed-Lag Kalman Fusion (SwarmFusion):
     - Applies measurements at their true historical optical capture times using packet replay.
     - Calibrates barometer ground-elevation drift and residual sensor biases online against camera ground truth.
  3. Output Publication (50 Hz):
     - Predicts state ahead by `command_delay_s` to compensate for communication latency.
     - Publishes `nav_msgs/Odometry` (`/swarm/<id>/estimated_state`) with full 6x6 covariance.
     - Publishes JSON telemetry (`/swarm/<id>/estimator_health`) containing flight-readiness flags and sensor ages.
"""

import json, math
import numpy as np
from swarm_v4.state_layer.fusion import SwarmFusion
from swarm_v4.state_layer.filter_core import Packet
from .ros_helpers import seconds, to_stamp


def main():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    class EstimatorNode(Node):
        def __init__(self):
            super().__init__('swarm_gcs_v3')
            self.declare_parameter('drone_ids', ['D1', 'D2', 'D3', 'D4'])
            self.declare_parameter('publish_hz', 50.0)
            self.declare_parameter('command_delay_s', 0.03)
            self.declare_parameter('minimum_warmup_s', 0.40)
            self.declare_parameter('flight_ready_sigma_m', 0.026)
            # v4 mode (standalone v4 RGB-D pipeline): detections with quality from /swarm/perception/detections,
            # xy only from 'rgbd' markers, barometer fused bias-corrected WITHOUT a vario channel.
            self.declare_parameter('v4_mode', False)
            self.declare_parameter('ready_max_xy_age_s', 0.13)
            self.declare_parameter('ready_max_z_age_s', 0.18)
            self.ids = list(self.get_parameter('drone_ids').value)
            self.delay = float(self.get_parameter('command_delay_s').value)
            self.warmup = float(self.get_parameter('minimum_warmup_s').value)
            self.ready_sigma = float(self.get_parameter('flight_ready_sigma_m').value)
            self.v4 = bool(self.get_parameter('v4_mode').value)
            self.ready_xy_age = float(self.get_parameter('ready_max_xy_age_s').value)
            self.ready_z_age = float(self.get_parameter('ready_max_z_age_s').value)
            # oldest IMU heading (by its stamp) still relayed to the controller; 0.15 s suits the simulator, a
            # Wi-Fi MSP link delivers attitude irregularly (hardware launch: 0.30 s, matching max_heading_age_s)
            self.declare_parameter('heading_relay_max_age_s', 0.15)
            self.heading_max_age = float(self.get_parameter('heading_relay_max_age_s').value)
            # False: height from the camera only. A depth camera measures it to ~1 cm at 12 Hz, while the Pluto's
            # firmware altitude drifted to +1.6 m armed on the ground and dragged the estimate to +1.27 m
            # (live_20261119_225009): the controller then commanded descent and the drone never took off.
            self.declare_parameter('use_baro', True)
            self.use_baro = bool(self.get_parameter('use_baro').value)
            # Oldest camera sample (capture -> now) still fused. 0.18 s suits the simulator; on hardware the
            # Windows -> WSL hop added 120-190 ms in some runs and EVERY frame was rejected as 'old' -> estimate
            # LOST at take-off (live_20261119_235650). Late samples are replayed at their capture time anyway.
            self.declare_parameter('camera_max_age_s', 0.18)
            self.cam_max_age = float(self.get_parameter('camera_max_age_s').value)   # applied once self.est exists
            if self.v4:  # exactly the executive's construction (swarm_v4/mission/executive.py)
                self.est = SwarmFusion(
                    self.ids, whycon_weight=0.0, use_imu_accel=False, use_vario=False, xy_from=('rgbd',)
                )
            else:
                self.est = SwarmFusion(self.ids, whycon_weight=0.0, use_imu_accel=False)
            for ch in ('cam1', 'cam2'):                  # shared Config object: reaches every DroneEstimator
                self.est.cfg.max_age_s[ch] = self.cam_max_age
            self.first_camera = {}
            self.last_heading = {}
            self.last_det_recv = {}
            # Per-drone clock offset (drone clock minus GCS clock) from clock_sync_node. Sensor stamps taken on a
            # drone's clock (barometer, IMU heading) are converted to GCS time with it. Empty until synchronised.
            self.drone_clock_offset_s = {}
            self.subs_clock = self.create_subscription(String, '/swarm/time_sync/status', self.on_clock_sync, 10)
            self.odom = {}
            self.health = {}
            self.heading = {}
            self.subs = []
            if self.v4:
                self.subs.append(
                    self.create_subscription(String, '/swarm/perception/detections', self.on_detections, 20)
                )
            for d in self.ids:
                self.odom[d] = self.create_publisher(Odometry, f'/swarm/{d}/estimated_state', 10)
                self.health[d] = self.create_publisher(String, f'/swarm/{d}/estimator_health', 10)
                self.heading[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/heading', 10)
                if not self.v4:
                    self.subs.append(
                        self.create_subscription(
                            PoseWithCovarianceStamped,
                            f'/swarm/{d}/camera_pose',
                            lambda m, id=d: self.on_camera(id, m),
                            10,
                        )
                    )
                self.subs.append(
                    self.create_subscription(
                        Vector3Stamped, f'/swarm/{d}/baro_sample', lambda m, id=d: self.on_baro(id, m), 10
                    )
                )
                self.subs.append(
                    self.create_subscription(
                        Vector3Stamped, f'/swarm/{d}/imu_heading', lambda m, id=d: self.on_heading(id, m), 10
                    )
                )
            self.create_timer(1 / float(self.get_parameter('publish_hz').value), self.tick)
            self.get_logger().warning('GCS V3: synthetic camera/barometer adapters only; not hardware validated')

        # Returns current node clock time in floating-point seconds.
        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        # Stores the per-drone clock offsets published by clock_sync_node.
        def on_clock_sync(self, m):
            try:
                offsets = json.loads(m.data).get('offsets_s') or {}
                self.drone_clock_offset_s = {d: float(v) for d, v in offsets.items() if math.isfinite(float(v))}
            except (ValueError, TypeError, AttributeError):
                return

        # Converts a time stamp taken on drone d's clock into GCS time.
        def gcs_time(self, d, drone_stamp_s):
            return drone_stamp_s - self.drone_clock_offset_s.get(d, 0.0)

        # Ingests simulated camera pose detection and passes coordinates to the fusion filter.
        def on_camera(self, d, m):
            if m.header.frame_id != 'map':
                return
            t = self.now()
            cap = seconds(m.header.stamp)
            p = m.pose.pose.position
            diag = [m.pose.covariance[i] for i in (0, 7, 14)]
            if not all(math.isfinite(x) and 0 < x < 1 for x in diag):
                return
            sg = tuple(math.sqrt(x) for x in diag)
            try:
                ok = self.est.add_camera_detection(
                    d, t_capture=cap, t_receive=t, point_map_m=[p.x, p.y, p.z], sigma_m=sg, marker_type='aruco', now=t
                )
                if ok:
                    self.first_camera.setdefault(d, t)
            except (ValueError, TypeError):
                return

        # Ingests v4 multi-drone RGB-D detection frame with quality and covariance estimates.
        def on_detections(self, m):
            """v4: one JSON message per processed RGB-D frame (rgbd_perception.MarkerMeasurement list)."""
            t = self.now()
            try:
                fr = json.loads(m.data)
                t_cap = float(fr['t_capture'])
                for x in fr.get('detections', []):
                    d = x['drone_id']
                    if d not in self.ids:
                        continue
                    ok = self.est.add_camera_detection(
                        d,
                        t_capture=t_cap,
                        t_receive=t,
                        point_map_m=x['position'],
                        sigma_m=tuple(x['sigma']),
                        marker_type='rgbd',
                        quality=max(float(x['quality']), 0.3),
                        now=t,
                    )
                    self.last_det_recv[d] = t
                    if ok:
                        self.first_camera.setdefault(d, t)
            except (ValueError, TypeError, KeyError):
                return

        # Ingests barometer altitude measurement and updates altitude/bias Kalman states.
        def on_baro(self, d, m):
            if not self.use_baro or m.header.frame_id != 'map':
                return
            t = self.now()
            cap = self.gcs_time(d, seconds(m.header.stamp))
            z = float(m.vector.z)
            vz = float(m.vector.x)
            sig = float(m.vector.y)
            # v4 plant sends vector.x = NaN: there is no vario channel, only the bias-corrected altitude.
            if not all(math.isfinite(x) for x in (z, sig)) or not 0 < sig < 2:
                return
            if not self.v4 and not math.isfinite(vz):
                return
            # Direct measurement packet is solely for the simulated altimeter.
            self.est.swarm.add(
                d,
                Packet(
                    'baro',
                    cap,
                    t,
                    (math.nan, math.nan, z),
                    ((0.06, 0.06, sig) if self.v4 else (0.05, 0.05, sig)),
                    seq=self.est._next(),
                ),
                t,
            )
            if math.isfinite(vz) and not self.v4:
                self.est.swarm.add(
                    d, Packet('vz', cap, t, (math.nan, math.nan, vz), (0.05, 0.05, 0.09), seq=self.est._next()), t
                )

        # Ingests magnetometer/IMU yaw vector measurement for drone d.
        def on_heading(self, d, m):
            if m.header.frame_id != 'map' or not math.isfinite(m.vector.z):
                return
            self.last_heading[d] = (self.gcs_time(d, seconds(m.header.stamp)), float(m.vector.z), self.now())

        # Periodic 50 Hz estimation cycle predicting states to control time and publishing Odometry.
        def tick(self):
            now = self.now()
            for d in self.ids:
                if d not in self.first_camera:
                    continue
                try:
                    s = self.est.get_state(d, now, command_delay_s=self.delay)
                except (ValueError, KeyError):
                    continue
                ages = s.raw.freshness
                xy = float(ages.get('xy', math.inf))
                z_candidates = [ages.get(ch, math.inf) for ch in ('cam1', 'cam2', 'baro')]
                z_age = min(float(a) for a in z_candidates)
                # Flight-ready is a simulation controller gate, NOT an airworthiness certification.
                ready = (
                    now - self.first_camera[d] >= self.warmup
                    and s.status in ('TRACKING', 'PREDICTED')
                    and max(s.pos_sigma) < self.ready_sigma
                    and xy <= self.ready_xy_age
                    and z_age <= self.ready_z_age
                )
                m = Odometry()
                m.header.frame_id = 'map'
                m.child_frame_id = 'map'
                m.header.stamp = to_stamp(s.raw.control_time)
                m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, s.position)
                m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = map(float, s.velocity)
                m.pose.pose.orientation.w = 1.0  # dummy; real heading is another subscribed stream
                for i in range(3):
                    for j in range(3):
                        m.pose.covariance[6 * i + j] = float(s.covariance[i, j])
                        m.twist.covariance[6 * i + j] = float(s.covariance[3 + i, 3 + j])
                self.odom[d].publish(m)
                h = String()
                h.data = json.dumps(
                    {
                        'drone_id': d,
                        'status': s.status,
                        'flight_ready': bool(ready),
                        'age_s': {k: (float(v) if math.isfinite(v) else None) for k, v in ages.items()},
                        'max_pos_sigma_m': float(max(s.pos_sigma)),
                        'pos_sigma_m': [float(x) for x in s.pos_sigma],
                        'max_vel_sigma_m_s': float(max(s.vel_sigma)),
                        'last_detection_receive_t': self.last_det_recv.get(d),
                        'rejected': dict(s.raw.rejected),
                        'adaptive': {k: float(v) for k, v in s.raw.health.items()},
                        'baro_bias_m': float(s.raw.baro_bias_m),
                        'filter_ms': float(s.raw.compute_latency_ms),
                        'predicted_to_s': float(s.raw.control_time),
                        'source': 'GCS_V4_RGBD_SIM_ONLY' if self.v4 else 'GCS_V3_SIM_ONLY',
                    }
                )
                self.health[d].publish(h)
                hd = self.last_heading.get(d)
                if hd and 0 <= now - hd[2] <= 0.12 and 0 <= now - hd[0] <= self.heading_max_age:
                    msg = Vector3Stamped()
                    msg.header.frame_id = 'map'
                    msg.header.stamp = to_stamp(hd[0])
                    msg.vector.z = hd[1]
                    self.heading[d].publish(msg)

    rclpy.init()
    node = EstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
