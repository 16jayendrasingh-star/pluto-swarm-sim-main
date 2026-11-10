#!/usr/bin/env python3
"""
ROS 2 Simulation Node for Pluto Drone Swarm in PyBullet.
Publishes:
  - /whycon/poses (geometry_msgs/msg/PoseArray): Simulated unlabelled WhyCon camera detections.
  - /drone_{i}/ground_truth (nav_msgs/msg/Odometry): True physical state from PyBullet.
  - /drone_{i}/battery (std_msgs/msg/Float32): Current 1S LiPo battery voltage.
Subscribes to:
  - /drone_{i}/rc_cmd (std_msgs/msg/Int32MultiArray): RC PWM signals [roll, pitch, yaw, throttle, aux4].
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Int32MultiArray

from pybullet_swarm import swarm_core as core
from pybullet_swarm.run_pybullet_swarm import PyBulletWorld, PyBulletDroneSim
import pybullet_swarm.run_pybullet_swarm as rps


class SimNode(Node):
    def __init__(self):
        super().__init__('sim_node')

        # Declare parameters
        self.declare_parameter('num_drones', 4)
        self.declare_parameter('task_mode', 'both')
        self.declare_parameter('gui', True)
        self.declare_parameter('rate_hz', 40.0)
        self.declare_parameter('test_occlusion', False)

        num_drones = self.get_parameter('num_drones').get_parameter_value().integer_value
        task_mode = self.get_parameter('task_mode').get_parameter_value().string_value
        gui = self.get_parameter('gui').get_parameter_value().bool_value
        rate_hz = self.get_parameter('rate_hz').get_parameter_value().double_value
        simulate_occlusion = self.get_parameter('test_occlusion').get_parameter_value().bool_value

        self.cfg = core.SwarmConfig(
            num_drones=num_drones,
            task_mode=task_mode,
            dt=1.0 / rate_hz,
            simulate_occlusion=simulate_occlusion
        )

        self.get_logger().info(f"Initializing PyBullet simulation with {num_drones} drones (GUI={gui})...")

        # Initialize PyBullet World
        rps.WORLD = PyBulletWorld(self.cfg, gui=gui)
        core.PlutoDroneSim = PyBulletDroneSim

        self.rng = np.random.default_rng(42)

        # Initial positions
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

        self.drones = [PyBulletDroneSim(i, init_positions[i], self.rng) for i in range(num_drones)]
        self.camera = core.SimulatedWhyConCamera(self.cfg, self.rng)

        # Latest RC commands per drone [roll, pitch, yaw, throttle, aux4]
        # Default: 1500 neutral, throttle 1000, aux4 1000 (disarmed)
        self.rc_cmds = [[1500, 1500, 1500, 1000, 1000] for _ in range(num_drones)]

        # Publishers
        self.whycon_pub = self.create_publisher(PoseArray, '/whycon/poses', 10)
        self.gt_pubs = [
            self.create_publisher(Odometry, f'/drone_{i}/ground_truth', 10)
            for i in range(num_drones)
        ]
        self.battery_pubs = [
            self.create_publisher(Float32, f'/drone_{i}/battery', 10)
            for i in range(num_drones)
        ]

        # Subscribers for RC commands
        self.rc_subs = []
        for i in range(num_drones):
            sub = self.create_subscription(
                Int32MultiArray,
                f'/drone_{i}/rc_cmd',
                self._make_rc_callback(i),
                10
            )
            self.rc_subs.append(sub)

        # Simulation step timer
        self.sim_time = 0.0
        self.timer = self.create_timer(self.cfg.dt, self.timer_callback)
        self.get_logger().info("PyBullet Simulation Node ready.")

    def _make_rc_callback(self, drone_idx):
        def callback(msg: Int32MultiArray):
            if len(msg.data) >= 5:
                self.rc_cmds[drone_idx] = list(msg.data[:5])
        return callback

    def timer_callback(self):
        # 1. Step drones in PyBullet using latest RC commands
        for i, drone in enumerate(self.drones):
            rc = self.rc_cmds[i]
            drone.step(rc[0], rc[1], rc[2], rc[3], rc[4], self.cfg.dt, self.cfg.max_arena_z)

        # 2. Publish Ground Truth Odometry & Battery
        now = self.get_clock().now().to_msg()
        for i, drone in enumerate(self.drones):
            # Odometry
            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = 'world'
            odom.child_frame_id = f'drone_{i}'
            odom.pose.pose.position.x = float(drone.pos[0])
            odom.pose.pose.position.y = float(drone.pos[1])
            odom.pose.pose.position.z = float(drone.pos[2])
            odom.twist.twist.linear.x = float(drone.vel[0])
            odom.twist.twist.linear.y = float(drone.vel[1])
            odom.twist.twist.linear.z = float(drone.vel[2])
            self.gt_pubs[i].publish(odom)

            # Battery
            bat_msg = Float32()
            bat_msg.data = float(drone.battery_v)
            self.battery_pubs[i].publish(bat_msg)

        # 3. Capture camera detections (WhyCon camera with lens distortion, tilt effect, and shuffle)
        raw_poses = self.camera.capture_poses(self.drones, self.sim_time)
        whycon_msg = PoseArray()
        whycon_msg.header.stamp = now
        whycon_msg.header.frame_id = 'whycon_camera'

        for p_raw in raw_poses:
            p = Pose()
            p.position.x = float(p_raw[0])  # pixel xc
            p.position.y = float(p_raw[1])  # pixel yc
            p.position.z = float(p_raw[2])  # z_raw
            whycon_msg.poses.append(p)

        self.whycon_pub.publish(whycon_msg)
        self.sim_time += self.cfg.dt

    def destroy_node(self):
        if rps.WORLD is not None:
            rps.WORLD.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
