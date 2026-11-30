#!/usr/bin/env python3
"""Hardware vision: browser webcam frames over HTTP -> ArUco marker perception -> the v4 detection topics.

Replaces BOTH simulated vision nodes (v4_rgbd_camera_node + v4_perception_node). Frames arrive as JPEG over HTTP
(swarm_v4.hardware.web_camera) and are processed in this same process, so a 1080p image never crosses DDS.

  out  /swarm/perception/detections   JSON per frame {seq, t_capture, t_arrival, detections:[{drone_id, position,
                                      sigma, quality, yaw, ...}]}   (same contract as the RGB-D pipeline + yaw)
       /swarm/<id>/camera_pose        PoseWithCovarianceStamped, stamp = capture time
       /swarm/perception/status       JSON 1 Hz: ready, frames, detections, rejected, latency
       /camera/rgbd/status            JSON 1 Hz: calibrated, frames, fps (the executive's "camera_capturing" gate)
       /camera/rgbd/camera_info       the intrinsics in use (latched)
       /camera/rgbd/overlay           small bgr8 detection overlay (only while someone subscribes)
  in   /swarm/mission_status, /swarm/plant_status   only to show them on the web page
  web  http://<host>:<port>/          capture page + live view; optional LAND / KILL buttons (token required)

Perception is `ready` only when frames of a resolution the calibration can serve are arriving and (if enabled)
the floor-tag pose refinement has finished. Until then no detection is published and the mission cannot arm.
"""
import json
import math
import time
from collections import deque

import numpy as np

from swarm_v4.hardware import camera_model as CM
from swarm_v4.hardware.config import HardwareConfigError, load_hardware_config, marker_table
from swarm_v4.hardware.mono_perception import MonoMarkerPerception
from swarm_v4.rgb.perception import RgbMarkerPerception
from swarm_v4.hardware.web_camera import WebCameraServer
from .ros_helpers import to_stamp
from .v4_common import image_msg, json_msg, latched_qos

FLOOR_TAG_FRAMES = 12          # frames averaged for the floor-tag pose
FLOOR_TAG_GIVE_UP = 90         # frames after which the configured mount is used instead


def main(args=None):
    import cv2
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String

    rclpy.init(args=args)

    class HwVisionNode(Node):
        def __init__(self):
            super().__init__('swarm_hw_vision')
            for k, v in [('hardware_config', ''), ('require_complete', True), ('drone_ids', ['']), ('rgb_rays', False)]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            if self.get_parameter('use_sim_time').value:
                raise RuntimeError('hw_vision_node stamps real frames: run it with use_sim_time:=false')
            self.cfg = load_hardware_config(str(g('hardware_config')), require_complete=bool(g('require_complete')))
            self.ids = list(self.cfg['drones'])
            given = sorted(d for d in g('drone_ids') if d)
            if given and given != sorted(self.ids):
                raise HardwareConfigError(f'drone_ids {given} do not match the hardware config {sorted(self.ids)}')
            cam = self.cfg['camera']
            self.base_intr = None
            self.nominal = False
            if cam['calibration_file']:
                self.base_intr = CM.load_intrinsics(cam['calibration_file'])     # raises CalibrationError
                self.get_logger().info(f'camera calibration {cam["calibration_file"]}: '
                                       f'{self.base_intr.width}x{self.base_intr.height}, fx={self.base_intr.fx:.1f}')
            elif cam['allow_nominal_intrinsics']:
                self.nominal = True
                self.get_logger().warning(f'NO camera calibration: using a nominal {cam["nominal_hfov_deg"]} deg lens '
                                          f'model without distortion. Positions will be biased.')
            self.rgb_rays = bool(g('rgb_rays'))       # True: publish pixel ray + range (rgb_estimator_node)
            self.overlay_every = int(self.cfg['perception']['overlay_every'])
            self.overlay_width = int(self.cfg['perception']['overlay_width'])
            self.yaw_offsets = {d: e['marker_yaw_offset_deg'] for d, e in self.cfg['drones'].items()}
            self.use_floor_tags = bool(cam['floor_tags_enabled'])

            self.perc = None                 # built on the first frame (its resolution fixes the intrinsics)
            self.frame_size = None
            self.error = None
            self.extrinsics = 'configured mount'
            self.floor_obs = {}              # tag id -> list of 4x2 corners
            self.floor_frames = 0
            self.floor_done = not self.use_floor_tags
            self.frames = 0
            self.decode_failed = 0
            self.proc_ms = deque(maxlen=200)
            self.latency_ms = deque(maxlen=200)       # capture -> detections published
            self.frame_times = deque(maxlen=60)
            self.last_seen = {}              # drone -> (t_capture, position)
            self.mission_phase = None
            self.plant = {}
            self.controls = deque()

            self.det_pub = self.create_publisher(String, '/swarm/perception/detections', 20)
            self.perc_status_pub = self.create_publisher(String, '/swarm/perception/status', 10)
            self.cam_status_pub = self.create_publisher(String, '/camera/rgbd/status', 10)
            self.info_pub = self.create_publisher(CameraInfo, '/camera/rgbd/camera_info', latched_qos())
            self.overlay_pub = self.create_publisher(Image, '/camera/rgbd/overlay', 2)
            self.pose_pub = {d: self.create_publisher(PoseWithCovarianceStamped, f'/swarm/{d}/camera_pose', 10)
                             for d in self.ids}
            self.req_pub = self.create_publisher(String, '/swarm/supervisor_request', 10)
            self.arm_pub = self.create_publisher(String, '/swarm/arm_cmd', 10)
            self.create_subscription(String, '/swarm/mission_status', self.on_mission, 10)
            self.create_subscription(String, '/swarm/plant_status', self.on_plant, 10)

            # HTTP threads only store the frame and trigger this guard condition; all processing and publishing
            # happens on the ROS executor thread.
            self.frame_ready = self.create_guard_condition(self.on_frame_ready)
            self.server = WebCameraServer(cam, on_frame=self.frame_ready.trigger, on_control=self.controls.append,
                                          on_log=lambda text: self.get_logger().info('[browser page] ' + text))
            self.server.start()
            self.create_timer(1.0, self.status_cb)
            self.create_timer(0.1, self.fast_cb)
            self.get_logger().info(
                f'hardware vision: open http://localhost:{self.server.port}/ in a browser on the machine with the '
                f'webcam (marker {self.cfg["marker"]["size_m"] * 100:.1f} cm {self.cfg["marker"]["dictionary"]}, '
                f'camera {cam["mount_height_m"]:.3f} m above the floor)')
            if cam['token']:
                self.get_logger().info('operator controls enabled: add ?token=<camera.token> to the page URL')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        # ------------------------------------------------------------------ camera model
        def build_perception(self, width, height, pose=None):
            if self.base_intr is not None:
                intr = CM.scale_intrinsics(self.base_intr, width, height)       # raises on another aspect ratio
            else:
                intr = CM.nominal_intrinsics(width, height, float(self.cfg['camera']['nominal_hfov_deg']))
            camera = CM.build_camera(self.cfg, intr, pose=pose, nominal=self.nominal)
            perc_cls = RgbMarkerPerception if self.rgb_rays else MonoMarkerPerception
            self.perc = perc_cls(camera, marker_table(self.cfg), self.cfg, self.yaw_offsets)
            self.frame_size = (width, height)
            info = CameraInfo()
            info.header.frame_id = 'overhead_camera'
            info.header.stamp = to_stamp(self.now())
            info.width, info.height = int(width), int(height)
            info.distortion_model = 'plumb_bob'
            info.d = [float(x) for x in intr.dist]
            info.k = [float(x) for x in intr.K.ravel()]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [intr.fx, 0.0, intr.cx, 0.0, 0.0, intr.fy, intr.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.info_pub.publish(info)
            self.get_logger().info(f'perception model: {width}x{height}, fx={intr.fx:.1f} '
                                   f'(hfov {CM.hfov_deg(intr):.1f} deg), pose from {camera.diag["extrinsics"]}')

        def refine_from_floor_tags(self):
            """Collect floor-tag corners over a few frames, then solve the camera pose once."""
            self.floor_frames += 1
            for ident, corners in self.perc.last_floor_corners.items():
                self.floor_obs.setdefault(ident, []).append(corners)
            ready = {i: np.median(np.array(v), axis=0) for i, v in self.floor_obs.items() if len(v) >= FLOOR_TAG_FRAMES}
            cam = self.cfg['camera']
            if ready and (len(ready) == len(cam['floor_tags']) or self.floor_frames >= 3 * FLOOR_TAG_FRAMES):
                try:
                    C, R, info = CM.pose_from_floor_tags(ready, cam['floor_tags'], float(cam['floor_tag_size_m']),
                                                         self.perc.cam.intr, CM.mount_pose(cam))
                    self.build_perception(*self.frame_size, pose=(C, R))
                    self.extrinsics = f'floor tags {info}'
                    self.get_logger().info(f'camera pose refined from floor tags: {info}')
                    self.floor_done = True
                    return
                except CM.CalibrationError as exc:
                    if self.floor_frames >= FLOOR_TAG_GIVE_UP:
                        self.get_logger().error(f'{exc}; using the configured mount')
            if self.floor_frames >= FLOOR_TAG_GIVE_UP:
                self.extrinsics = 'configured mount (floor tags not usable)'
                self.get_logger().error('floor tags enabled but not usable after '
                                        f'{FLOOR_TAG_GIVE_UP} frames: using the configured camera mount')
                self.floor_done = True

        # ------------------------------------------------------------------ frames
        def on_frame_ready(self):
            frame = self.server.take_frame()
            if frame is None:
                return
            w0 = time.perf_counter()
            gray = cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None or gray.ndim != 2 or gray.shape[0] < 64 or gray.shape[1] < 64:
                self.decode_failed += 1
                return
            height, width = gray.shape
            if self.frame_size != (width, height):
                try:
                    self.build_perception(width, height)
                    self.error = None
                    if self.use_floor_tags:
                        self.floor_obs, self.floor_frames, self.floor_done = {}, 0, False
                except CM.CalibrationError as exc:
                    self.perc, self.frame_size = None, (width, height)
                    self.error = str(exc)
                    self.get_logger().error(self.error)
                    return
            if self.perc is None:
                return
            self.frames += 1
            self.frame_times.append(frame.t_arrival)
            meas = self.perc.process(gray, frame.t_capture, frame.t_arrival)
            if not self.floor_done:
                self.refine_from_floor_tags()
                return                                   # no detections until the camera pose is settled
            dets = []
            for m in meas:
                dets.append(m.as_detection())
                self.last_seen[m.drone_id] = (m.t_capture, [float(v) for v in m.position])
                pm = PoseWithCovarianceStamped()
                pm.header.frame_id = 'map'
                pm.header.stamp = to_stamp(m.t_capture)
                pm.pose.pose.position.x, pm.pose.pose.position.y, pm.pose.pose.position.z = (float(v) for v in m.position)
                if m.yaw is not None:
                    half = 0.5 * m.yaw
                    pm.pose.pose.orientation.z, pm.pose.pose.orientation.w = math.sin(half), math.cos(half)
                else:
                    pm.pose.pose.orientation.w = 1.0                           # yaw withheld: ambiguous pose
                for i in range(3):
                    pm.pose.covariance[7 * i] = float(m.sigma[i]) ** 2
                pm.pose.covariance[21] = pm.pose.covariance[28] = 1e6          # roll / pitch not measured
                pm.pose.covariance[35] = 1e6 if m.yaw_sigma is None else float(m.yaw_sigma) ** 2
                self.pose_pub[m.drone_id].publish(pm)
            now = self.now()
            self.det_pub.publish(json_msg({'seq': self.frames, 't_capture': frame.t_capture, 't_arrival': now,
                                           'n_markers': len(dets), 'detections': dets,
                                           'stamp_source': frame.stamp_source, 'source': 'HW_MONO_ARUCO'}))
            self.latency_ms.append((self.now() - frame.t_capture) * 1e3)
            self.proc_ms.append((time.perf_counter() - w0) * 1e3)
            if self.overlay_every and self.frames % self.overlay_every == 0:
                img = self.perc.overlay(gray, meas, self.overlay_width)
                ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    self.server.set_overlay(jpg.tobytes())
                if self.overlay_pub.get_subscription_count():
                    self.overlay_pub.publish(image_msg(img, frame.t_capture, 'overhead_camera', 'bgr8'))

        # ------------------------------------------------------------------ status / web / controls
        def on_mission(self, m):
            try:
                self.mission_phase = json.loads(m.data).get('phase')
            except (ValueError, AttributeError):
                pass

        def on_plant(self, m):
            try:
                obj = json.loads(m.data)
                self.plant = obj if isinstance(obj, dict) else {}
            except ValueError:
                pass

        def fps(self):
            t = self.frame_times
            return 0.0 if len(t) < 2 or t[-1] <= t[0] else (len(t) - 1) / (t[-1] - t[0])

        def ready(self):
            """(ready, reason). Ready = a usable model, the pose settled, and frames arriving right now."""
            if self.error:
                return False, 'calibration does not fit the frames'
            if self.perc is None:
                return False, 'waiting for the first frame'
            if not self.floor_done:
                return False, 'reading floor tags'
            last = self.server.last_arrival
            if last is None or time.time() - last > 1.0:
                return False, 'no frames arriving'
            return True, None

        def fast_cb(self):
            """Operator requests from the web page (queued by the HTTP thread)."""
            while self.controls:
                cmd = self.controls.popleft()
                if cmd == 'land':
                    self.get_logger().warning('OPERATOR (web page): land all')
                    self.req_pub.publish(json_msg({'cmd': 'land', 'reason': 'OPERATOR_WEB_LAND'}))
                elif cmd == 'kill':
                    self.get_logger().error('OPERATOR (web page): KILL, disarming every drone')
                    self.arm_pub.publish(json_msg({'drones': {d: False for d in self.ids},
                                                   'source': 'operator_web', 'reason': 'OPERATOR_WEB_KILL'}))

        def status_cb(self):
            ok, reason = self.ready()
            st = self.perc.stats if self.perc else None
            ms = np.array(self.proc_ms) if self.proc_ms else np.zeros(1)
            lat = np.array(self.latency_ms) if self.latency_ms else None
            fps = round(self.fps(), 1)
            http = dict(self.server.stats)
            self.perc_status_pub.publish(json_msg({
                'ready': ok, 'reason': reason, 'error': self.error, 'frames': st.frames if st else 0,
                'detections': st.detections if st else 0, 'rejected': st.rejected if st else {},
                'sync_dropped': 0, 'unknown_marker_ids': {str(k): v for k, v in (st.unknown_ids.items() if st else [])},
                'processing_ms_mean': round(float(ms.mean()), 1), 'processing_ms_max': round(float(ms.max()), 1),
                'capture_to_receive_ms_mean': None,
                'capture_to_detection_ms_mean': None if lat is None else round(float(lat.mean()), 1),
                'capture_to_detection_ms_p95': None if lat is None else round(float(np.percentile(lat, 95)), 1),
                'source': 'HW_MONO_ARUCO', 'extrinsics': self.extrinsics,
                'intrinsics': 'nominal' if self.nominal else 'calibrated'}))
            self.cam_status_pub.publish(json_msg({
                'calibrated': self.perc is not None and not self.nominal, 'camera_hz': fps, 'frames': self.frames,
                'dropped': http['dropped_newer_arrived'] + http['dropped_stale'], 'hidden': 0, 'blackout': 0,
                'decode_failed': self.decode_failed, 'resolution': self.frame_size, 'source': 'browser_http',
                'http': http}))
            now = self.now()
            links = self.plant.get('links') or {}
            drones = {}
            for d in self.ids:
                seen = self.last_seen.get(d)
                link = links.get(d) or {}
                drones[d] = {'link_ok': bool(link.get('link_ok')), 'state': link.get('state'),
                             'battery_v': link.get('voltage_v'),
                             'seen_age_s': None if seen is None else round(max(0.0, now - seen[0]), 2),
                             'position': None if seen is None else seen[1]}
            self.server.set_status({'perception': {'ready': ok, 'reason': reason, 'error': self.error, 'fps': fps,
                                                   'latency_ms': None if lat is None else round(float(lat.mean()), 1)},
                                    'mission_phase': self.mission_phase, 'dry_run': self.plant.get('dry_run'),
                                    'drones': drones})

        def shutdown(self):
            self.server.stop()

    try:
        node = HwVisionNode()
    except (HardwareConfigError, CM.CalibrationError, OSError) as exc:
        print(f'[hw_vision_node] {exc}', flush=True)
        rclpy.try_shutdown()
        raise SystemExit(2)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):      # Ctrl+C or SIGTERM (docker stop)
        pass
    except Exception:
        if rclpy.ok():          # a callback failing only because the context is shutting down is not an error
            raise
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
