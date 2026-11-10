#!/usr/bin/env python3
"""
ROS 2 Swarm Planner & Controller Node for Pluto Drone Swarm.
Subscribes to:
  - /drone_{i}/odom (nav_msgs/msg/Odometry): Filtered state estimates from tracker.
  - /drone_{i}/battery (std_msgs/msg/Float32): Battery voltages.
Publishes:
  - /drone_{i}/rc_cmd (std_msgs/msg/Int32MultiArray): RC PWM flight commands.
  - /swarm/setpoints (geometry_msgs/msg/PoseArray): Planned 3D position setpoints for visualization.
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Int32MultiArray

from pybullet_swarm import swarm_core as core


class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner_node')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('task_mode', 'both')
        self.declare_parameter('orbit_speed', 0.65)
        self.declare_parameter('rate_hz', 40.0)
        self.declare_parameter('enable_drift_correction', True)

        num_drones = self.get_parameter('num_drones').get_parameter_value().integer_value
        task_mode = self.get_parameter('task_mode').get_parameter_value().string_value
        orbit_speed = self.get_parameter('orbit_speed').get_parameter_value().double_value
        rate_hz = self.get_parameter('rate_hz').get_parameter_value().double_value
        enable_drift_correction = self.get_parameter('enable_drift_correction').get_parameter_value().bool_value

        self.cfg = core.SwarmConfig(
            num_drones=num_drones,
            task_mode=task_mode,
            circle_orbit_omega=orbit_speed,
            dt=1.0 / rate_hz,
            enable_drift_correction=enable_drift_correction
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

        self.planner = core.SwarmTrajectoryPlanner(self.cfg, init_positions)
        self.controller = core.SwarmPIDController(self.cfg)

        # Tracks representation for the planner & controller
        self.tracks = [
            core.DroneKalmanTrack(i, init_positions[i], self.cfg.dt)
            for i in range(num_drones)
        ]
        self.batteries = [4.15 for _ in range(num_drones)]
        self.drone_rpy_list = [np.zeros(3) for _ in range(num_drones)]
        self.last_state = ""
        self.sim_time = 0.0

        # Subscriptions
        self.odom_subs = []
        self.battery_subs = []
        for i in range(num_drones):
            self.odom_subs.append(
                self.create_subscription(
                    Odometry,
                    f'/drone_{i}/odom',
                    self._make_odom_callback(i),
                    10
                )
            )
            self.battery_subs.append(
                self.create_subscription(
                    Float32,
                    f'/drone_{i}/battery',
                    self._make_battery_callback(i),
                    10
                )
            )

        # Publishers
        self.rc_pubs = [
            self.create_publisher(Int32MultiArray, f'/drone_{i}/rc_cmd', 10)
            for i in range(num_drones)
        ]
        self.setpoint_pub = self.create_publisher(PoseArray, '/swarm/setpoints', 10)

        # Control loop timer
        self.timer = self.create_timer(self.cfg.dt, self.timer_callback)
        self.get_logger().info(f"Swarm Planner & Controller Node running (Task: {task_mode.upper()}).")

    def _make_odom_callback(self, drone_idx):
        def callback(msg: Odometry):
            p = msg.pose.pose.position
            v = msg.twist.twist.linear
            self.tracks[drone_idx].x[0] = p.x
            self.tracks[drone_idx].x[1] = p.y
            self.tracks[drone_idx].x[2] = p.z
            self.tracks[drone_idx].x[3] = v.x
            self.tracks[drone_idx].x[4] = v.y
            self.tracks[drone_idx].x[5] = v.z
        return callback

    def _make_battery_callback(self, drone_idx):
        def callback(msg: Float32):
            self.batteries[drone_idx] = msg.data
        return callback

    def timer_callback(self):
        # 1. Log state transitions
        if self.planner.state != self.last_state:
            self.get_logger().info(
                f"[{self.sim_time:5.2f}s] FSM State: {self.planner.state} (Formation: {self.planner.current_formation.upper()})"
            )
            self.last_state = self.planner.state

        # 2. Compute Trajectory Setpoints
        pos_sp, vel_sp, acc_sp = self.planner.compute_setpoints(
            self.sim_time, self.tracks, self.batteries
        )

        # 3. Compute Outer-Loop PID & Feedforward RC Commands
        rc_cmds = self.controller.compute_rc_commands(
            self.tracks,
            pos_sp,
            vel_sp,
            acc_sp,
            self.drone_rpy_list,
            self.batteries,
            self.planner.state,
        )

        # 4. Publish RC Commands to each drone
        for i, cmd in enumerate(rc_cmds):
            msg = Int32MultiArray()
            msg.data = [int(x) for x in cmd]
            self.rc_pubs[i].publish(msg)

        # 5. Publish Setpoints for RViz visualization
        now = self.get_clock().now().to_msg()
        sp_msg = PoseArray()
        sp_msg.header.stamp = now
        sp_msg.header.frame_id = 'world'
        for i in range(self.cfg.num_drones):
            p = Pose()
            p.position.x = float(pos_sp[i, 0])
            p.position.y = float(pos_sp[i, 1])
            p.position.z = float(max(0.0, pos_sp[i, 2]))
            sp_msg.poses.append(p)
        self.setpoint_pub.publish(sp_msg)

        self.sim_time += self.cfg.dt


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
