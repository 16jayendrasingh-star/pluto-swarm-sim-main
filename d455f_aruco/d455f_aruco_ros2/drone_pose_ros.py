"""Optional ROS 2 pose publisher. DDS calls run on a latest-only worker."""
import json
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from rclpy.context import Context
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String

from d455f_aruco_swarm import Latest


def fill_xyz(message, values):
    message.x, message.y, message.z = map(float,values)


class PosePublisher:
    def __init__(self, ids, stale_seconds):
        self.context = Context()
        rclpy.init(args=[],context=self.context,signal_handler_options=SignalHandlerOptions.NO)
        try:
            self.node = rclpy.create_node('d455f_drone_localization',context=self.context,
                                         start_parameter_services=False)
            sensor_qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
            self.poses = {mid:self.node.create_publisher(
                PoseWithCovarianceStamped,f'/drone_{mid}/pose',sensor_qos) for mid in ids}
            self.velocities = {mid:self.node.create_publisher(
                TwistWithCovarianceStamped,f'/drone_{mid}/velocity',sensor_qos) for mid in ids}
            self.status = {mid:self.node.create_publisher(String,f'/drone_{mid}/tracking_status',1)
                           for mid in ids}
        except Exception:
            if hasattr(self,'node'):
                self.node.destroy_node()
            rclpy.try_shutdown(context=self.context)
            raise
        self.ids = ids
        self.stale_seconds = stale_seconds
        self.latest = Latest()
        self.wake = threading.Event()
        self.stop = threading.Event()
        self.frame = ''
        self.worker = threading.Thread(target=self.run,name='aruco-ros-publisher')
        self.worker.start()

    def offer(self, event):
        self.latest.put(event)
        self.wake.set()

    def frame_age(self, event, now):
        receipt = event.get('capture_monotonic_s')
        if receipt is None:
            return None
        return max(0.,now-receipt)+event.get('capture_to_receipt_s',0.)

    def publish(self, event, now, *, forced_status=None):
        self.frame = event.get('frame_id',self.frame)
        frame_age = self.frame_age(event,now)
        world_valid = bool(event.get('world_valid')) and forced_status is None
        calibration = forced_status or event.get('calibration','UNAVAILABLE')
        stamp = event.get('capture_timestamp_unix_s',event.get('timestamp_unix_s'))
        header_time = (self.node.get_clock().now() if stamp is None or forced_status else
                       Time(nanoseconds=round(stamp*1e9))).to_msg()
        records = {r['id']:r for r in event.get('drones',())}
        for mid in self.ids:
            record = records.get(mid,{}) if forced_status is None else {}
            position = record.get('position_m') if world_valid else None
            velocity = record.get('velocity_m_s') if position is not None else None
            body = record.get('mount_configured',False)
            orientation = record.get('quaternion_xyzw') if position is not None else None
            covariance = record.get('pose_covariance')
            orientation_valid = position is not None and record.get('orientation_valid',False)
            orientation_held = position is not None and record.get('orientation_held',False)
            observed = position is not None and record.get('verified',False)
            predicted = position is not None and record.get('predicted',False)

            # Standard Pose always needs a quaternion. Missing or ambiguous
            # attitude is reported through status, with no identity placeholder.
            pose_sent = bool(body and orientation is not None and covariance is not None
                             and (orientation_valid or orientation_held))
            if pose_sent:
                message = PoseWithCovarianceStamped()
                message.header.frame_id, message.header.stamp = self.frame,header_time
                fill_xyz(message.pose.pose.position,position)
                (message.pose.pose.orientation.x,message.pose.pose.orientation.y,
                 message.pose.pose.orientation.z,message.pose.pose.orientation.w) = map(float,orientation)
                message.pose.covariance = np.asarray(covariance,dtype=float).ravel().tolist()
                self.poses[mid].publish(message)

            if body and velocity is not None:
                twist = TwistWithCovarianceStamped()
                twist.header.frame_id,twist.header.stamp = self.frame,header_time
                fill_xyz(twist.twist.twist.linear,velocity)
                cov = np.eye(6)*1e6  # Angular velocity is not observed by this tracker.
                if record.get('velocity_covariance_m2_s2') is not None:
                    cov[:3,:3] = record['velocity_covariance_m2_s2']
                twist.twist.covariance = cov.ravel().tolist()
                self.velocities[mid].publish(twist)

            age = record.get('age_s')
            status = dict(id=mid,frame_id=self.frame,stamp_ns=header_time.sec*10**9+header_time.nanosec,
                          timestamp_source='status_clock' if forced_status else event.get('timestamp_source','host_receipt'),
                          calibration=calibration,world_valid=world_valid,
                          status=record.get('status','LOST') if world_valid else 'LOST',
                          mount_configured=body,reference_point=record.get('reference_point'),
                          decoded=record.get('decoded',False),observed=observed,predicted=predicted,
                          orientation_valid=orientation_valid,orientation_held=orientation_held,
                          pose_published=pose_sent,position_m=position,velocity_m_s=velocity,
                          frame_age_s=frame_age,observation_age_s=None if age is None else age+(frame_age or 0.),
                          marker_height_m=record.get('marker_height_m') if observed else None,
                          drone_center_height_m=record.get('drone_center_height_m') if position is not None else None,
                          depth_m=record.get('camera_depth_m'),depth_confirmed=record.get('depth_confirmed',False),
                          sigma_m=record.get('sigma_m') if position is not None else None,
                          reason=forced_status or record.get('reason'),
                          pose_quality=record.get('pose_quality'))
            self.status[mid].publish(String(data=json.dumps(status,allow_nan=False)))

    def run(self):
        last = 0
        sent_stale = False
        while not self.stop.is_set():
            self.wake.wait(.05)
            self.wake.clear()
            seq,event = self.latest.get()
            if event is None:
                continue
            now = time.monotonic()
            age = self.frame_age(event,now)
            stale = age is not None and age > self.stale_seconds
            try:
                if stale and (not sent_stale or seq != last):
                    self.publish(event,now,forced_status='STALE_FRAME')
                elif seq != last:
                    self.publish(event,now)
            except Exception as exc:
                self.node.get_logger().error(f'Localization publication failed: {exc}',throttle_duration_sec=2.)
            last,sent_stale = seq,stale

    def close(self):
        self.stop.set()
        self.wake.set()
        self.worker.join()
        try:
            self.publish({},time.monotonic(),forced_status='STOPPED')
        finally:
            self.node.destroy_node()
            rclpy.try_shutdown(context=self.context)
