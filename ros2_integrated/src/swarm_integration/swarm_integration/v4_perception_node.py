#!/usr/bin/env python3
"""v4 GCS RGB-D perception: ArUco detection + depth back-projection with the ESTIMATED camera model.

Wraps swarm_state_layer.rgbd_perception.RGBDMarkerPerception unchanged. Inputs are ONLY the camera images and the
estimated calibration published by the camera; output is a world-frame airframe-centre measurement per marker:
  /swarm/perception/detections  (JSON, one message per frame, carries quality -> estimator)
  /swarm/<id>/camera_pose       (PoseWithCovarianceStamped, legacy contract, stamp = capture time)
  /camera/rgbd/overlay          (bgr8 detection overlay at `overlay_every` frames, for rqt_image_view)
  /swarm/perception/status      (JSON 1 Hz)
GCS-side fault `outlier_packet{drone,offset_m,t0,t1}` is applied to the measurement stream here, as in v4.
"""
import json
import time
from collections import deque

import numpy as np

from .v4_common import parse_faults, json_msg, latched_qos, image_msg, image_array


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import String
    from swarm_simulation.rgbd_camera import Intrinsics, RGBDFrame
    from swarm_state_layer import rgbd_perception as P
    from .ros_helpers import to_stamp

    rclpy.init(args=args)

    class V4PerceptionNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_perception')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('overlay_every', 4), ('faults_json', '')]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            # marker id k <-> radio id D(k+1): the configured physical table, as in the executive
            self.m2d = {i: d for i, d in enumerate(self.ids)}
            self.overlay_every = max(0, int(g('overlay_every')))
            self.faults = [f for f in parse_faults(g('faults_json')) if f['kind'] == 'outlier_packet']
            self.mission_t0 = None
            self.perc = None
            self.pending = {}          # stamp_ns -> {'c': msg, 'd': msg}
            self.ms = deque(maxlen=200)
            self.recv_age = deque(maxlen=200)     # capture -> both images received here (sim time)
            self.out_age = deque(maxlen=200)      # capture -> detections published (what the GCS sees)
            self.frames = 0
            img_qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Image, '/camera/rgbd/color/image_raw', lambda m: self.on_img('c', m), img_qos)
            self.create_subscription(Image, '/camera/rgbd/depth/image_raw', lambda m: self.on_img('d', m), img_qos)
            self.create_subscription(String, '/camera/rgbd/estimated_calibration', self.on_calib, latched_qos())
            self.create_subscription(String, '/swarm/mission_status', self.on_mission, 10)
            self.det_pub = self.create_publisher(String, '/swarm/perception/detections', 20)
            self.status_pub = self.create_publisher(String, '/swarm/perception/status', 10)
            self.overlay_pub = self.create_publisher(Image, '/camera/rgbd/overlay', 2)
            self.pose_pub = {d: self.create_publisher(PoseWithCovarianceStamped, f'/swarm/{d}/camera_pose', 10)
                             for d in self.ids}
            self.create_timer(1.0, self.status_cb)
            self.get_logger().info('waiting for /camera/rgbd/estimated_calibration ...')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_calib(self, m):
            e = json.loads(m.data)['estimated_camera']
            cam = P.EstimatedCamera(Intrinsics(**{**e['intr'], 'dist': tuple(e['intr']['dist'])}), np.array(e['C'], float),
                                    np.array(e['R_cw'], float), float(e['depth_bias_m']), float(e['sigma_xy_m']),
                                    float(e['sigma_z_m']), e.get('diag', {}))
            self.perc = P.RGBDMarkerPerception(cam, self.m2d)
            self.get_logger().info(f'perception ready with ESTIMATED camera: f={cam.intr.fx:.1f}px '
                                   f'C=({cam.C[0]:.3f},{cam.C[1]:.3f},{cam.C[2]:.3f}) depth_bias={cam.depth_bias_m*1e3:.1f}mm')

        def on_mission(self, m):
            if self.mission_t0 is None:
                try:
                    t0 = json.loads(m.data).get('mission_t0')
                except ValueError:
                    return
                if t0 is not None:
                    self.mission_t0 = float(t0)

        def on_img(self, kind, m):
            key = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
            slot = self.pending.setdefault(key, {})
            slot[kind] = m
            if len(slot) == 2:
                del self.pending[key]
                self.process(slot['c'], slot['d'])
            if len(self.pending) > 6:          # unmatched halves (dropped by DDS): forget the oldest
                for k in sorted(self.pending)[:-6]:
                    del self.pending[k]

        def process(self, cm, dm):
            if self.perc is None:
                return
            w0 = time.perf_counter()
            now = self.now()
            t_cap = cm.header.stamp.sec + 1e-9 * cm.header.stamp.nanosec
            self.recv_age.append((now - t_cap) * 1e3)
            self.frames += 1
            fr = RGBDFrame(self.frames, t_cap, t_cap, now, image_array(cm), image_array(dm))
            meas = self.perc.process(fr)
            rel = None if self.mission_t0 is None else now - self.mission_t0
            dets = []
            for x in meas:
                pos = x.position.copy()
                if rel is not None:
                    for f in self.faults:
                        if f.get('drone') == x.drone_id and f['t0'] <= rel < f['t1']:
                            pos = pos + np.array(f['offset_m'], float)
                dets.append({'drone_id': x.drone_id, 'marker_id': int(x.marker_id), 'position': pos.tolist(),
                             'sigma': [float(s) for s in x.sigma], 'quality': float(x.quality),
                             'n_depth_px': int(x.n_depth_px)})
                pm = PoseWithCovarianceStamped()
                pm.header.frame_id = 'map'
                pm.header.stamp = to_stamp(x.t_capture)
                pm.pose.pose.position.x, pm.pose.pose.position.y, pm.pose.pose.position.z = (float(v) for v in pos)
                pm.pose.pose.orientation.w = 1.0
                for i in range(3):
                    pm.pose.covariance[7 * i] = float(x.sigma[i]) ** 2
                for i in range(3, 6):
                    pm.pose.covariance[7 * i] = 1e6       # orientation not measured
                self.pose_pub[x.drone_id].publish(pm)
            self.det_pub.publish(json_msg({'seq': self.frames, 't_capture': t_cap, 't_arrival': now,
                                           'n_markers': len({d['drone_id'] for d in dets}), 'detections': dets}))
            self.ms.append((time.perf_counter() - w0) * 1e3)
            self.out_age.append((self.now() - t_cap) * 1e3)
            if self.overlay_every and self.frames % self.overlay_every == 0 and self.overlay_pub.get_subscription_count():
                self.overlay_pub.publish(image_msg(self.perc.overlay(fr, meas), t_cap, cm.header.frame_id, 'bgr8'))

        def status_cb(self):
            st = self.perc.stats if self.perc else None
            ms = np.array(self.ms) if self.ms else np.zeros(1)
            self.status_pub.publish(json_msg({
                'ready': self.perc is not None, 'frames': st.frames if st else 0,
                'detections': st.detections if st else 0, 'rejected': st.rejected if st else {},
                'sync_dropped': st.frames_dropped_sync if st else 0,
                'unknown_marker_ids': {str(k): v for k, v in (st.unknown_ids.items() if st else [])},
                'processing_ms_mean': round(float(ms.mean()), 1), 'processing_ms_max': round(float(ms.max()), 1),
                'capture_to_receive_ms_mean': round(float(np.mean(self.recv_age)), 1) if self.recv_age else None,
                'capture_to_detection_ms_mean': round(float(np.mean(self.out_age)), 1) if self.out_age else None,
                'capture_to_detection_ms_p95': round(float(np.percentile(self.out_age, 95)), 1) if self.out_age else None}))

    node = V4PerceptionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        # Humble may fail to convert an in-flight message during SIGINT teardown.
        if rclpy.ok() or 'Unable to convert call argument to Python object' not in str(exc):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
