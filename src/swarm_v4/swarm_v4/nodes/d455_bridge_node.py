"""D455f tracker -> v4 perception topics (replaces hw_vision_node when vision:=d455).

The external D455f ArUco tracker (<repo>/d455f_aruco/d455f_aruco_ros2, unchanged; --output-mode raw and a
--mount-default so it reports the drone centre and body attitude) reaches this node in one of two ways:

  tcp_port > 0 (default 8091)  tools/d455_windows_sender.py runs the tracker on WINDOWS, where the camera is plugged
                               in, and streams one JSON line per frame to this port (WSL localhost forwarding).
  tcp_port = 0                 run_d455_tracker.sh runs it inside Ubuntu (camera passed through with usbipd) with
                               --ros: /drone_<id>/pose + /drone_<id>/tracking_status.

Every fresh (observed) measurement becomes what the v4 stack already reads:
  /swarm/perception/detections  JSON per measurement (position, sigma, quality, yaw)   -> estimator, bridge, supervisor
  /swarm/<D>/camera_pose        PoseWithCovarianceStamped in 'map'
  /swarm/perception/status, /camera/rgbd/status   JSON 1 Hz                           -> executive preflight
Predicted (coasting) tracker output is NOT forwarded: the v4 estimator does its own prediction.

Frames: the tracker's automatic floor frame has its origin under the camera, x = image right, y = image up, z up
(its own depth floor fit removes the mount tilt). camera.mount_x_m / mount_y_m / mount_yaw_deg place it in the arena.
Yaw = world direction of the marker's top edge + marker_yaw_offset_deg (the same convention as mono_perception).
Clock: Windows capture times are moved onto this machine's clock with the smallest observed (receive - send) offset.
"""
import json
import math
import socket
import threading
from collections import deque


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _rot_from_quat(x, y, z, w):
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def main(args=None):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    from swarm_v4.hardware.config import HardwareConfigError, load_hardware_config
    from .ros_helpers import to_stamp
    from .v4_common import json_msg

    rclpy.init(args=args)

    class D455BridgeNode(Node):
        def __init__(self):
            super().__init__('swarm_d455_bridge')
            self.declare_parameter('drone_ids', ['D1'])
            self.declare_parameter('hardware_config', '')
            self.declare_parameter('require_complete', True)
            self.declare_parameter('default_sigma_m', 0.03)
            self.declare_parameter('stale_s', 1.0)
            self.declare_parameter('tcp_port', 8091)
            # The tracker labels a depth-confirmed height with ~8 cm sigma, but the measured scatter of a resting
            # drone is 0.9-1.3 cm (2026-11-19 runs). The controller gates on the LARGEST axis sigma (6 cm), so the
            # inflated z label alone kept it blocked (ESTIMATOR_UNCERTAIN). Cap at ~2x the measured scatter.
            self.declare_parameter('max_sigma_z_m', 0.025)
            self.max_sigma_z = float(self.get_parameter('max_sigma_z_m').value)
            # Optional: floor on the height sigma of frames WITHOUT depth (their colour-only height reads +10 cm low /
            # -14 cm above 0.6 m vs depth, 109 pairs, 2026-11-19). OFF (0): a replay of three flights showed no fewer
            # height jumps with 0.20 but a 2x larger estimator sigma (more SIGMA_HIGH holds / PLAN_FAILED).
            self.declare_parameter('min_sigma_z_no_depth_m', 0.0)
            self.min_sigma_z_no_depth = float(self.get_parameter('min_sigma_z_no_depth_m').value)
            self.ids = list(self.get_parameter('drone_ids').value)
            cfg = load_hardware_config(str(self.get_parameter('hardware_config').value or ''),
                                       require_complete=bool(self.get_parameter('require_complete').value))
            cam = cfg['camera']
            self.off_x, self.off_y = float(cam['mount_x_m']), float(cam['mount_y_m'])
            self.rot = math.radians(float(cam['mount_yaw_deg']))
            self.default_sigma = float(self.get_parameter('default_sigma_m').value)
            self.stale_s = float(self.get_parameter('stale_s').value)
            self.marker_of = {d: int(cfg['drones'][d]['marker_id']) for d in self.ids}
            self.drone_of = {m: d for d, m in self.marker_of.items()}
            self.yaw_offset = {d: math.radians(float(cfg['drones'][d].get('marker_yaw_offset_deg') or 0.0))
                               for d in self.ids}
            # the tracker reports the MARKER centre (zero lever arm, see tools/run_d455_windows.ps1); the drone
            # centre is this far below it. Applied along world z: < 4 mm error at 10 deg tilt for a 2 cm lift.
            self.marker_lift = float(cfg['marker']['height_above_com_m'])
            self.lock = threading.Lock()

            self.det_pub = self.create_publisher(String, '/swarm/perception/detections', 20)
            self.perc_status_pub = self.create_publisher(String, '/swarm/perception/status', 10)
            self.cam_status_pub = self.create_publisher(String, '/camera/rgbd/status', 10)
            self.pose_pub = {d: self.create_publisher(PoseWithCovarianceStamped, f'/swarm/{d}/camera_pose', 10)
                             for d in self.ids}
            self.seq = self.frames = self.detections = 0
            self.rejected = {}
            self.calibration = 'NO TRACKER'
            self.last_status_t = self.last_valid_t = None
            self.frame_times = deque(maxlen=60)
            self.latency_ms = deque(maxlen=200)
            self.clock_off = deque(maxlen=100)      # (receive here - send on Windows) samples
            self.last_pose = {}
            self.tcp_port = int(self.get_parameter('tcp_port').value)
            if self.tcp_port > 0:
                self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                self.server.bind(('0.0.0.0', self.tcp_port))
                self.server.listen(2)
                threading.Thread(target=self.tcp_loop, name='d455-tcp', daemon=True).start()
                src = f'TCP :{self.tcp_port} (Windows: tools\\d455_windows_sender.py)'
            else:
                qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
                for d, mid in self.marker_of.items():
                    self.create_subscription(PoseWithCovarianceStamped, f'/drone_{mid}/pose',
                                             lambda m, d=d: self.on_pose(d, m), qos)
                    self.create_subscription(String, f'/drone_{mid}/tracking_status',
                                             lambda m, d=d: self.on_status(d, m), qos)
                src = 'ROS topics /drone_<id>/pose + tracking_status (run_d455_tracker.sh)'
            self.create_timer(1.0, self.status_cb)
            self.get_logger().info(f'D455f bridge: {src}; ' +
                                   ', '.join(f'{d} <- marker {m}' for d, m in self.marker_of.items()))

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def to_world(self, p):
            c, s = math.cos(self.rot), math.sin(self.rot)
            return [c * p[0] - s * p[1] + self.off_x, s * p[0] + c * p[1] + self.off_y, p[2] - self.marker_lift]

        def _reject(self, why):
            self.rejected[why] = self.rejected.get(why, 0) + 1

        # ------------------------------------------------------------------ input: TCP from the Windows sender
        def tcp_loop(self):
            while rclpy.ok():
                try:
                    conn, peer = self.server.accept()
                except OSError:
                    return
                self.get_logger().info(f'D455f sender connected from {peer[0]}')
                buf = b''
                with conn:
                    conn.settimeout(5.0)
                    while rclpy.ok():
                        try:
                            chunk = conn.recv(65536)
                        except (socket.timeout, OSError):
                            break
                        if not chunk:
                            break
                        buf += chunk
                        while b'\n' in buf:
                            line, buf = buf.split(b'\n', 1)
                            try:
                                self.on_frame(json.loads(line))
                            except Exception as exc:          # one bad line must not stop the stream
                                self._reject('bad_message')
                                self.get_logger().warning(f'bad tracker message: {exc}',
                                                          throttle_duration_sec=5.0)
                self.get_logger().warning('D455f sender disconnected')

        def on_frame(self, msg):
            now = self.now()
            with self.lock:
                if msg.get('send_unix') is not None:
                    self.clock_off.append(now - float(msg['send_unix']))
                off = min(self.clock_off) if self.clock_off else 0.0
            cap = msg.get('capture_unix')
            t_cap = now if cap is None else float(cap) + off
            for mk in msg.get('markers') or ():
                d = self.drone_of.get(int(mk.get('id', -1)))
                if d is None:
                    continue
                cov = mk.get('pose_covariance')
                if cov is not None:
                    cov = [float(v) for row in cov for v in (row if isinstance(row, list) else [row])]
                pcov = mk.get('position_covariance')            # 3x3, also when the attitude is ambiguous
                psig = None
                if pcov is not None:
                    try:
                        flat = [float(v) for row in pcov for v in (row if isinstance(row, list) else [row])]
                        psig = [math.sqrt(max(flat[4 * i], 0.0)) for i in range(3)] if len(flat) >= 9 else None
                    except (TypeError, ValueError):
                        psig = None
                self.measurement(d, now, world_valid=bool(msg.get('world_valid')),
                                 calibration=msg.get('calibration'), observed=bool(mk.get('observed')),
                                 predicted=bool(mk.get('predicted')), status=mk.get('status'),
                                 position=mk.get('position_m'), depth_confirmed=bool(mk.get('depth_confirmed')),
                                 pose_quality=mk.get('pose_quality'), t_cap=t_cap, quat=mk.get('quaternion_xyzw'),
                                 cov=cov, sigma_m=mk.get('sigma_m'), ts_source=msg.get('timestamp_source'),
                                 pos_sigma=psig)

        # ------------------------------------------------------------------ input: ROS topics (tracker in Ubuntu)
        def on_pose(self, d, m):
            ns = m.header.stamp.sec * 10 ** 9 + m.header.stamp.nanosec
            self.last_pose[d] = (ns, m)

        def on_status(self, d, m):
            try:
                st = json.loads(m.data)
            except ValueError:
                return
            now = self.now()
            quat = cov = None
            pose = self.last_pose.get(d)
            if pose is not None and pose[0] == st.get('stamp_ns'):
                q = pose[1].pose.pose.orientation
                quat, cov = [q.x, q.y, q.z, q.w], list(pose[1].pose.covariance)
            t_cap = float(st.get('stamp_ns') or 0) * 1e-9 or now
            self.measurement(d, now, world_valid=bool(st.get('world_valid')), calibration=st.get('calibration'),
                             observed=bool(st.get('observed')), predicted=bool(st.get('predicted')),
                             status=st.get('status'), position=st.get('position_m'),
                             depth_confirmed=bool(st.get('depth_confirmed')), pose_quality=st.get('pose_quality'),
                             t_cap=t_cap, quat=quat, cov=cov, sigma_m=st.get('sigma_m'),
                             ts_source=st.get('timestamp_source'))

        # ------------------------------------------------------------------ common conversion
        def measurement(self, d, now, *, world_valid, calibration, observed, predicted, status, position,
                        depth_confirmed, pose_quality, t_cap, quat, cov, sigma_m, ts_source, pos_sigma=None):
            with self.lock:
                self.last_status_t = now
                self.calibration = calibration or self.calibration
                if not world_valid:
                    return
                self.last_valid_t = now
                self.frames += 1
                self.frame_times.append(now)
                if not observed or predicted:
                    self._reject(str(status or 'not_observed').lower())
                    return
                if not position or any(v is None or not math.isfinite(float(v)) for v in position):
                    self._reject('no_position')
                    return
                sigma = [self.default_sigma] * 3
                yaw = yaw_sigma = None
                if cov is not None and len(cov) >= 36:
                    sig = [math.sqrt(max(float(cov[7 * i]), 0.0)) for i in range(3)]
                    if all(math.isfinite(v) and v > 0 for v in sig):
                        sigma = [max(v, 0.003) for v in sig]
                elif pos_sigma is not None and all(math.isfinite(v) and v > 0 for v in pos_sigma):
                    sigma = [max(v, 0.003) for v in pos_sigma]
                elif sigma_m is not None and math.isfinite(float(sigma_m)):
                    sigma = [max(float(sigma_m), 0.003)] * 3
                if depth_confirmed and self.max_sigma_z > 0:
                    sigma[2] = min(sigma[2], self.max_sigma_z)
                elif not depth_confirmed and self.min_sigma_z_no_depth > 0:
                    sigma[2] = max(sigma[2], self.min_sigma_z_no_depth)
                if quat is not None and len(quat) == 4 and all(v is not None for v in quat):
                    R = _rot_from_quat(*[float(v) for v in quat])
                    top = (R[0][1], R[1][1])        # marker top edge (body +y) in the tracker floor frame
                    if math.hypot(*top) > 1e-6:
                        yaw = _wrap(math.atan2(top[1], top[0]) + self.rot + self.yaw_offset[d])
                        ys = float(cov[35]) if cov is not None and len(cov) >= 36 else math.nan
                        yaw_sigma = math.sqrt(ys) if math.isfinite(ys) and 0 < ys < 1e3 else None
                world = self.to_world([float(v) for v in position])
                det = {'drone_id': d, 'marker_id': self.marker_of[d], 'position': world, 'sigma': sigma,
                       'quality': 1.0 if depth_confirmed else 0.7, 'n_depth_px': 0,
                       'yaw': yaw, 'yaw_sigma': yaw_sigma, 'pose_quality': pose_quality or 'single',
                       'depth_confirmed': bool(depth_confirmed)}
                self.seq += 1
                self.detections += 1
                seq = self.seq
                self.latency_ms.append((now - t_cap) * 1e3)
            self.det_pub.publish(json_msg({'seq': seq, 't_capture': t_cap, 't_arrival': now, 'n_markers': 1,
                                           'detections': [det], 'stamp_source': ts_source,
                                           'source': 'D455F_TRACKER'}))
            pm = PoseWithCovarianceStamped()
            pm.header.frame_id = 'map'
            pm.header.stamp = to_stamp(t_cap)
            pm.pose.pose.position.x, pm.pose.pose.position.y, pm.pose.pose.position.z = world
            if yaw is None:
                pm.pose.pose.orientation.w = 1.0
            else:
                pm.pose.pose.orientation.z, pm.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            for i in range(3):
                pm.pose.covariance[7 * i] = sigma[i] ** 2
            pm.pose.covariance[21] = pm.pose.covariance[28] = 1e6
            pm.pose.covariance[35] = 1e6 if yaw_sigma is None else yaw_sigma ** 2
            self.pose_pub[d].publish(pm)

        # ------------------------------------------------------------------ status
        def ready(self):
            now = self.now()
            if self.last_status_t is None:
                return False, ('no data from the D455f tracker (start tools\\d455_windows_sender.py on Windows)'
                               if self.tcp_port > 0 else 'no messages from the D455f tracker (run_d455_tracker.sh)')
            if now - self.last_status_t > self.stale_s:
                return False, 'D455f tracker silent'
            if self.last_valid_t is None or now - self.last_valid_t > self.stale_s:
                return False, f'D455f tracker not calibrated ({self.calibration})'
            return True, None

        def status_cb(self):
            with self.lock:
                ok, reason = self.ready()
                t = list(self.frame_times)
                lat = sorted(self.latency_ms)
                frames, dets, rej, calib = self.frames, self.detections, dict(self.rejected), self.calibration
            hz = 0.0 if len(t) < 2 or t[-1] <= t[0] else (len(t) - 1) / (t[-1] - t[0])
            mean = round(sum(lat) / len(lat), 1) if lat else None
            p95 = round(lat[int(0.95 * (len(lat) - 1))], 1) if lat else None
            self.perc_status_pub.publish(json_msg({
                'ready': ok, 'reason': reason, 'error': None, 'frames': frames, 'detections': dets,
                'rejected': rej, 'sync_dropped': 0, 'unknown_marker_ids': {},
                'capture_to_receive_ms_mean': None, 'capture_to_detection_ms_mean': mean,
                'capture_to_detection_ms_p95': p95, 'source': 'D455F_TRACKER', 'calibration': calib,
                'intrinsics': 'calibrated'}))
            self.cam_status_pub.publish(json_msg({
                'calibrated': ok, 'camera_hz': round(hz, 1), 'frames': frames, 'dropped': 0, 'hidden': 0,
                'blackout': 0, 'decode_failed': 0, 'source': 'd455f_tracker'}))
            if not ok:
                self.get_logger().warning(f'waiting: {reason}', throttle_duration_sec=5.0)

    try:
        node = D455BridgeNode()
    except (HardwareConfigError, OSError, KeyError) as exc:
        print(f'[d455_bridge_node] {exc}', flush=True)
        rclpy.try_shutdown()
        raise SystemExit(2)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.tcp_port > 0:
            try:
                node.server.close()
            except OSError:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
