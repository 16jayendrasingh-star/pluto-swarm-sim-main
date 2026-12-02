#!/usr/bin/env python3
"""Expose live tracker telemetry as a typed ROS 2 topic."""
import argparse
import math
import sys

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import remove_ros_args

from d455f_aruco_tracker.msg import Marker, MarkerArray


def number(value):
    return math.nan if value is None else float(value)


def set_xyz(message, values):
    message.x, message.y, message.z = (
        (math.nan, math.nan, math.nan) if values is None else tuple(map(float, values))
    )


class TrackerPublisher(Node):
    def __init__(self, *, publish_points=False):
        super().__init__('d455f_aruco_tracker')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.markers = self.create_publisher(MarkerArray, 'd455f/markers', qos)
        self.point_publishers = {} if publish_points else None
        self.qos = qos
        self.frame_id = ''

    def publish_telemetry(self, event):
        message = MarkerArray()
        stamp = event.get('capture_timestamp_unix_s', event.get('timestamp_unix_s'))
        message.header.stamp = (self.get_clock().now() if stamp is None
                                else Time(nanoseconds=round(stamp*1e9))).to_msg()
        self.frame_id = event.get('frame_id', self.frame_id)
        message.header.frame_id = self.frame_id
        message.camera_frame_number = event.get('frame', 0)
        message.world_valid = event['world_valid']
        message.calibration = event['calibration']
        message.floor_height_m = number((event.get('floor') or {}).get('height_m'))
        output_mode = event.get('output_mode')

        for record in event['drones']:
            marker = Marker()
            marker.id = record['id']
            marker.status = record['status']
            marker.decoded = record.get('decoded', False)
            marker.verified = message.world_valid and record['verified']
            if marker.verified:
                position_key = 'position_m' if output_mode else 'measured_position_m'
                position = record.get(position_key)
            elif message.world_valid and marker.status == 'PREDICTED':
                position = record.get('position_m')
            else:
                position = None
            set_xyz(marker.position, position)
            set_xyz(marker.velocity, record.get('velocity_m_s') if position is not None else None)
            marker.height_m = number(record.get('marker_height_m') if marker.verified else None)
            marker.observation_age_s = number(record.get('age_s'))
            marker.depth_m = number(record.get('camera_depth_m'))
            marker.center_depth_m = number(record.get('center_depth_m'))
            marker.corner_avg_depth_m = number(record.get('corner_avg_depth_m'))
            marker.depth_confirmed = (record.get('depth_confirmed', False) if output_mode
                                      else record.get('depth_detail') == 'depth confirmed')
            marker.depth_detail = record.get('depth_detail') or ''
            marker.approximate_pose = record.get('approximate_pose', False)
            marker.measurement_source = record.get('measurement_source') or ''
            marker.reason = record.get('reason') or ''
            message.markers.append(marker)
            if self.point_publishers is not None and marker.verified and position is not None:
                self.publish_position(marker.id, message.header, position)

        self.markers.publish(message)

    def publish_position(self, marker_id, header, position):
        if not all(math.isfinite(value) for value in position):
            return
        publisher = self.point_publishers.get(marker_id)
        if publisher is None:
            publisher = self.create_publisher(PointStamped, f'drone_{marker_id}/position', self.qos)
            self.point_publishers[marker_id] = publisher
        message = PointStamped(header=header)
        set_xyz(message.point, position)
        publisher.publish(message)


def main(argv=None):
    argv = sys.argv if argv is None else argv
    tracker_args = remove_ros_args(args=argv)[1:]
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--localization', action='store_true')
    options, tracker_args = parser.parse_known_args(tracker_args)
    if options.localization:
        from d455f_aruco_localization import main as run_tracker
    else:
        from d455f_aruco_swarm import main as run_tracker

    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = TrackerPublisher(publish_points=options.localization)
        node.get_logger().info(f'Publishing {node.markers.topic_name} (best effort)')
        return run_tracker(tracker_args, on_telemetry=node.publish_telemetry)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
