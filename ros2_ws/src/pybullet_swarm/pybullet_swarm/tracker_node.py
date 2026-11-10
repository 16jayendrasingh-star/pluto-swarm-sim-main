#!/usr/bin/env python3
"""
ROS 2 Vision Tracker Node for Pluto Drone Swarm.
Subscribes to:
  - /whycon/poses (geometry_msgs/msg/PoseArray): Raw unlabelled WhyCon detections.
  - /drone_{i}/ground_truth (nav_msgs/msg/Odometry): For drone attitude (roll/pitch) tilt compensation.
Publishes:
  - /drone_{i}/odom (nav_msgs/msg/Odometry): Filtered 3D position and velocity estimates from Kalman Filter.
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry

from pybullet_swarm import swarm_core as core


class TrackerNode(Node):
    def __init__(self):
        super().__init__('tracker_node')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('task_mode', 'both')
        self.declare_parameter('rate_hz', 40.0)

        num_drones = self.get_parameter('num_drones').get_parameter_value().integer_value
        task_mode = self.get_parameter('task_mode').get_parameter_value().string_value
        rate_hz = self.get_parameter('rate_hz').get_parameter_value().double_value

        self.cfg = core.SwarmConfig(
            num_drones=num_drones,
            task_mode=task_mode,
            dt=1.0 / rate_hz
        )

        if self.cfg.task_mode == "circle":
            R = self.cfg.effective_circle_radius
            init_positions = [
                np.array([R * math.cos(2.0 * math.pi * i / self.cfg.num_drones),
                          R * math.sin(2.0 * math.pi * i / self.cfg.num_drones), 0.0])
                for i in range(self.cfg.num_drones)
            ]
        else:
            init_positions = [
                np.array([(i - (self.cfg.num_drones - 1) / 2.0) * self.cfg.line_spacing, 0.0, 0.0])
                for i in range(self.cfg.num_drones)
            ]

        self.tracker = core.SwarmTracker(self.cfg, init_positions)
        self.drone_rpy_list = [np.zeros(3) for _ in range(num_drones)]
        self.sim_time = 0.0

        # Subscriptions
        self.whycon_sub = self.create_subscription(
            PoseArray,
            '/whycon/poses',
            self.whycon_callback,
            10
        )

        self.gt_subs = []
        for i in range(num_drones):
            sub = self.create_subscription(
                Odometry,
                f'/drone_{i}/ground_truth',
                self._make_gt_callback(i),
                10
            )
            self.gt_subs.append(sub)

        # Publishers for filtered odometry
        self.odom_pubs = [
            self.create_publisher(Odometry, f'/drone_{i}/odom', 10)
            for i in range(num_drones)
        ]

        self.get_logger().info(f"Tracker Node running (Hungarian matching + Kalman filter for {num_drones} drones).")

    def _make_gt_callback(self, drone_idx):
        def callback(msg: Odometry):
            # Extract roll, pitch, yaw from quaternion if present
            q = msg.pose.pose.orientation
            sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
            cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
            roll = math.atan2(sinr_cosp, cosr_cosp)

            sinp = 2 * (q.w * q.y - q.z * q.x)
            pitch = math.asin(np.clip(sinp, -1.0, 1.0))

            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            self.drone_rpy_list[drone_idx] = np.array([roll, pitch, yaw])
        return callback

    def whycon_callback(self, msg: PoseArray):
        raw_poses = []
        for p in msg.poses:
            raw_poses.append(np.array([p.position.x, p.position.y, p.position.z]))

        # Run Hungarian data association and Kalman Filter update
        self.tracker.step(raw_poses, self.drone_rpy_list, self.sim_time)
        self.sim_time += self.cfg.dt

        # Publish estimated state as Odometry
        now = self.get_clock().now().to_msg()
        for i, trk in enumerate(self.tracker.tracks):
            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = 'world'
            odom.child_frame_id = f'drone_{i}'

            # Filtered 3D position
            odom.pose.pose.position.x = float(trk.x[0])
            odom.pose.pose.position.y = float(trk.x[1])
            odom.pose.pose.position.z = float(trk.x[2])

            # Filtered 3D velocity
            odom.twist.twist.linear.x = float(trk.x[3])
            odom.twist.twist.linear.y = float(trk.x[4])
            odom.twist.twist.linear.z = float(trk.x[5])

            self.odom_pubs[i].publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
