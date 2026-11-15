#!/usr/bin/env python3
"""v4 GCS RGB-ONLY perception: ArUco on the COLOUR image -> pixel ray + marker-size range (no depth image is read).

RGB-camera counterpart of v4_perception_node (which uses depth). Same topics out, superset message:
  /swarm/perception/detections  JSON per frame; each detection keeps drone_id/position/sigma/quality and adds `ray`
  /swarm/<id>/camera_pose       legacy PoseWithCovarianceStamped (back-projected point, stamp = capture time)
  /camera/rgbd/overlay          detection overlay;   /swarm/perception/status  JSON 1 Hz
In: /camera/rgbd/color/image_raw (the simulated camera publishes it; its depth topic is ignored here) and the camera's
ESTIMATED calibration /camera/rgbd/estimated_calibration (intrinsics + floor-tag extrinsics; never truth).
GCS-side fault outlier_packet{drone,offset_m,t0,t1} is applied to the measured point, as in v4_perception_node.
"""
import json
import time
from collections import deque

import numpy as np

from .v4_common import image_array, image_msg, json_msg, latched_qos, parse_faults


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import String
    from swarm_v4.rgb.perception import RgbMarkerPerception, make_cfg
    from swarm_v4.simulation.rgbd_camera import Intrinsics
    from swarm_v4.state_layer import rgbd_perception as P
    from .ros_helpers import to_stamp

    rclpy.init(args=args)

    class V4RgbPerceptionNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_rgb_perception')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('overlay_every', 4), ('faults_json', ''),
                         ('marker_side_m', float(P.MARKER_SIDE_M)), ('marker_lift_m', float(P.MARKER_HEIGHT_ABOVE_COM_M)),
                         ('arena_x_m', 6.0), ('arena_y_m', 6.0), ('pixel_sigma', 0.35), ('min_side_px', 9.0),
                         ('max_reproj_px', 2.5)]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            self.m2d = {i: d for i, d in enumerate(self.ids)}
            self.cfg = make_cfg(float(g('marker_side_m')), float(g('marker_lift_m')), float(g('arena_x_m')),
                                float(g('arena_y_m')), pixel_sigma=float(g('pixel_sigma')),
                                min_side_px=float(g('min_side_px')), max_reproj_px=float(g('max_reproj_px')),
                                xy_margin_m=1.0, z_margin_m=1.0, floor_tag_ids=list(range(40, 48)))
            self.overlay_every = max(0, int(g('overlay_every')))
            self.faults = [f for f in parse_faults(g('faults_json')) if f['kind'] == 'outlier_packet']
            self.mission_t0 = None
            self.perc = None
            self.ms, self.out_age, self.recv_age = deque(maxlen=200), deque(maxlen=200), deque(maxlen=200)
            self.frames = 0
            img_qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Image, '/camera/rgbd/color/image_raw', self.on_color, img_qos)
            self.create_subscription(String, '/camera/rgbd/estimated_calibration', self.on_calib, latched_qos())
            self.create_subscription(String, '/swarm/mission_status', self.on_mission, 10)
            self.det_pub = self.create_publisher(String, '/swarm/perception/detections', 20)
            self.status_pub = self.create_publisher(String, '/swarm/perception/status', 10)
            self.overlay_pub = self.create_publisher(Image, '/camera/rgbd/overlay', 2)
            self.pose_pub = {d: self.create_publisher(PoseWithCovarianceStamped, f'/swarm/{d}/camera_pose', 10)
                             for d in self.ids}
            self.create_timer(1.0, self.status_cb)
            self.get_logger().info('RGB-only perception: waiting for /camera/rgbd/estimated_calibration ...')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_calib(self, m):
            e = json.loads(m.data)['estimated_camera']
            cam = P.EstimatedCamera(Intrinsics(**{**e['intr'], 'dist': tuple(e['intr']['dist'])}),
                                    np.array(e['C'], float), np.array(e['R_cw'], float), 0.0,
                                    float(e['sigma_xy_m']), float(e['sigma_z_m']), e.get('diag', {}))
            self.perc = RgbMarkerPerception(cam, self.m2d, self.cfg)
            self.get_logger().info(f'RGB perception ready: f={cam.intr.fx:.1f}px C=({cam.C[0]:.3f},{cam.C[1]:.3f},'
                                   f'{cam.C[2]:.3f}); range from marker size only (depth image ignored)')

        def on_mission(self, m):
            if self.mission_t0 is None:
                try:
                    t0 = json.loads(m.data).get('mission_t0')
                except ValueError:
                    return
                if t0 is not None:
                    self.mission_t0 = float(t0)

        def on_color(self, cm):
            if self.perc is None:
                return
            w0 = time.perf_counter()
            now = self.now()
            t_cap = cm.header.stamp.sec + 1e-9 * cm.header.stamp.nanosec
            self.recv_age.append((now - t_cap) * 1e3)
            self.frames += 1
            meas = self.perc.process(image_array(cm), t_cap, now)
            rel = None if self.mission_t0 is None else now - self.mission_t0
            dets = []
            for x in meas:
                det = x.as_detection()
                if rel is not None:
                    for f in self.faults:
                        if f.get('drone') == x.drone_id and f['t0'] <= rel < f['t1']:
                            # an offset on the reported point = a different ray + range (same camera centre)
                            pt = np.asarray(x.origin) + x.range_m * np.asarray(x.direction) + np.array(f['offset_m'], float)
                            v = pt - np.asarray(x.origin)
                            rng = float(np.linalg.norm(v))
                            det['ray']['d'] = (v / rng).tolist()
                            det['ray']['range_m'] = rng
                            det['position'] = (np.asarray(x.position) + np.array(f['offset_m'], float)).tolist()
                dets.append(det)
                pos = det['position']
                pm = PoseWithCovarianceStamped()
                pm.header.frame_id = 'map'
                pm.header.stamp = to_stamp(x.t_capture)
                pm.pose.pose.position.x, pm.pose.pose.position.y, pm.pose.pose.position.z = (float(v) for v in pos)
                pm.pose.pose.orientation.w = 1.0
                for i in range(3):
                    pm.pose.covariance[7 * i] = float(x.sigma[i]) ** 2
                for i in range(3, 6):
                    pm.pose.covariance[7 * i] = 1e6
                self.pose_pub[x.drone_id].publish(pm)
            self.det_pub.publish(json_msg({'seq': self.frames, 't_capture': t_cap, 't_arrival': now,
                                           'n_markers': len({d['drone_id'] for d in dets}), 'detections': dets,
                                           'source': 'RGB_ONLY'}))
            self.ms.append((time.perf_counter() - w0) * 1e3)
            self.out_age.append((self.now() - t_cap) * 1e3)
            if self.overlay_every and self.frames % self.overlay_every == 0 and self.overlay_pub.get_subscription_count():
                self.overlay_pub.publish(image_msg(self.perc.overlay(image_array(cm), meas), t_cap,
                                                   cm.header.frame_id, 'bgr8'))

        def status_cb(self):
            st = self.perc.stats if self.perc else None
            ms = np.array(self.ms) if self.ms else np.zeros(1)
            self.status_pub.publish(json_msg({
                'ready': self.perc is not None, 'mode': 'rgb', 'frames': st.frames if st else 0,
                'detections': st.detections if st else 0, 'rejected': st.rejected if st else {},
                'sync_dropped': 0,
                'unknown_marker_ids': {str(k): v for k, v in (st.unknown_ids.items() if st else [])},
                'processing_ms_mean': round(float(ms.mean()), 1), 'processing_ms_max': round(float(ms.max()), 1),
                'capture_to_receive_ms_mean': round(float(np.mean(self.recv_age)), 1) if self.recv_age else None,
                'capture_to_detection_ms_mean': round(float(np.mean(self.out_age)), 1) if self.out_age else None,
                'capture_to_detection_ms_p95': round(float(np.percentile(self.out_age, 95)), 1) if self.out_age else None}))

    node = V4RgbPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
