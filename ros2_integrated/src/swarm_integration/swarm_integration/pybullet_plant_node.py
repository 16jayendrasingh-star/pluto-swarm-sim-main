#!/usr/bin/env python3
"""
PyBullet 3D Physics Plant Node for InterIIT Swarm Simulation.
Features:
  - 3D Pluto 1.2 [Primus V5] mesh visualization in PyBullet GUI.
  - Realistic multi-body quadrotor dynamics with lag, drag, and tilt.
  - Dynamic aerodynamic wind disturbance (mean vector + turbulent sinusoidal gusts).
  - Synchronous / multi-rate sensor synthesis (Camera @ 30Hz, Barometer @ 20Hz, IMU @ 50Hz).
  - Ground truth odometry and wind telemetry publishing.
"""

import os
import json
import math
import numpy as np
import pybullet as p
import pybullet_data
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from .plant import initial_positions, rc_to_world_accel
from .ros_helpers import to_stamp


def find_pluto_mesh():
    """Locate the Pluto 1.2 [Primus V5] 3D mesh model."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('swarm_integration')
        cand = os.path.join(share, 'models', 'pluto_drone.obj')
        if os.path.exists(cand):
            return cand
    except Exception:
        pass
    src_cand = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'models', 'pluto_drone.obj'))
    if os.path.exists(src_cand):
        return src_cand
    home_cand = '/home/joker/pluto_drone.obj'
    if os.path.exists(home_cand):
        return home_cand
    return None


class PyBulletDrone:
    MASS = 0.048  # Pluto mass ~48g

    def __init__(self, drone_id_str, idx, init_pos, rgba):
        self.drone_id_str = drone_id_str
        self.idx = idx
        self.p = np.array(init_pos, dtype=float)
        self.v = np.zeros(3, dtype=float)
        self.a = np.zeros(3, dtype=float)
        self.rpy = np.zeros(3, dtype=float)
        self.lag_s = 0.075
        self.drag_s_inv = 0.10

        mesh_path = find_pluto_mesh()
        if mesh_path and os.path.exists(mesh_path):
            visual = p.createVisualShape(
                p.GEOM_MESH,
                fileName=mesh_path,
                meshScale=[1.0, 1.0, 1.0],
                rgbaColor=rgba
            )
            collision = p.createCollisionShape(
                p.GEOM_BOX, halfExtents=[0.082, 0.082, 0.024]
            )
        else:
            collision = p.createCollisionShape(
                p.GEOM_BOX, halfExtents=[0.055, 0.055, 0.0125]
            )
            visual = p.createVisualShape(
                p.GEOM_BOX, halfExtents=[0.055, 0.055, 0.0125], rgbaColor=rgba
            )

        start = [float(init_pos[0]), float(init_pos[1]), float(init_pos[2])]
        self.body_id = p.createMultiBody(
            baseMass=self.MASS,
            baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual,
            basePosition=start,
        )
        p.changeDynamics(
            self.body_id,
            -1,
            lateralFriction=0.7,
            rollingFriction=0.002,
            spinningFriction=0.002,
            linearDamping=0.05,
            angularDamping=0.05,
        )

    @property
    def pos(self):
        return self.p.copy()

    @property
    def vel(self):
        return self.v.copy()

    def step(self, a_cmd, dt, wind_force=None):
        target_a = np.array(a_cmd, dtype=float)
        if wind_force is not None:
            target_a += np.array(wind_force, dtype=float) / self.MASS

        alpha = min(1.0, dt / max(1e-4, self.lag_s))
        self.a += alpha * (target_a - self.a)
        self.v += (self.a - self.drag_s_inv * self.v) * dt
        self.p += self.v * dt

        # Floor safety boundary
        if self.p[2] < 0.025:
            self.p[2] = 0.025
            self.v[2] = max(0.0, self.v[2])

        # Compute dynamic visual roll and pitch tilts from body acceleration
        pitch = math.atan2(self.a[0], 9.80665)
        roll = -math.atan2(self.a[1], 9.80665)
        self.rpy = np.array([roll, pitch, 0.0])
        quat = p.getQuaternionFromEuler([roll, pitch, 0.0])

        p.resetBasePositionAndOrientation(self.body_id, list(self.p), quat)
        p.resetBaseVelocity(self.body_id, list(self.v), [0, 0, 0])


def main(args=None):
    rclpy.init(args=args)

    class PyBulletPlantNode(Node):
        def __init__(self):
            super().__init__('swarm_pybullet_plant')

            for k, v in [
                ('drone_ids', ['D1', 'D2', 'D3', 'D4']),
                ('gui', True),
                ('plant_hz', 100.0),
                ('camera_hz', 30.0),
                ('baro_hz', 20.0),
                ('heading_hz', 50.0),
                ('plant_lag_s', 0.075),
                ('camera_capture_delay_s', 0.02),
                ('baro_capture_delay_s', 0.10),
                ('camera_sigma_xy_m', 0.006),
                ('camera_sigma_z_m', 0.008),
                ('baro_sigma_m', 0.045),
                ('baro_bias_m', 0.065),
                ('command_timeout_s', 0.16),
                ('random_seed', 17),
                ('camera_dropout_start_s', -1.0),
                ('camera_dropout_duration_s', 2.0),
                ('inject_headon_start_s', -1.0),
                ('headon_speed', 0.30),
                ('enable_wind', True),
                ('wind_mean_x', 0.40),
                ('wind_mean_y', 0.20),
                ('wind_mean_z', 0.00),
                ('wind_gust_amp', 0.30),
                ('wind_gust_freq', 0.40),
                ('wind_drag_coeff', 0.015),
            ]:
                self.declare_parameter(k, v)

            self.ids = sorted(self.get_parameter('drone_ids').value)
            gui = bool(self.get_parameter('gui').value)
            self.rng = np.random.default_rng(int(self.get_parameter('random_seed').value))

            self.enable_wind = bool(self.get_parameter('enable_wind').value)
            self.wind_mean = np.array([
                float(self.get_parameter('wind_mean_x').value),
                float(self.get_parameter('wind_mean_y').value),
                float(self.get_parameter('wind_mean_z').value)
            ], dtype=float)
            self.wind_gust_amp = float(self.get_parameter('wind_gust_amp').value)
            self.wind_gust_freq = float(self.get_parameter('wind_gust_freq').value)
            self.wind_drag_coeff = float(self.get_parameter('wind_drag_coeff').value)

            self.headon_start = float(self.get_parameter('inject_headon_start_s').value)
            self.headon_speed = float(self.get_parameter('headon_speed').value)
            self.headon_injected = False

            # Initialize PyBullet
            self.client = p.connect(p.GUI if gui else p.DIRECT)
            p.setAdditionalSearchPath(pybullet_data.getDataPath())
            p.setGravity(0, 0, -9.80665)
            self.plant_dt = 1.0 / float(self.get_parameter('plant_hz').value)
            p.setTimeStep(self.plant_dt)
            p.setRealTimeSimulation(0)
            p.loadURDF("plane.urdf")

            if gui:
                p.resetDebugVisualizerCamera(
                    cameraDistance=3.8,
                    cameraYaw=45,
                    cameraPitch=-32,
                    cameraTargetPosition=[0, 0, 0.85],
                )
                p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)

            color_palette = [
                [0.10, 0.42, 0.95, 1.0],  # D1: Blue
                [0.92, 0.16, 0.16, 1.0],  # D2: Red
                [0.85, 0.35, 0.78, 1.0],  # D3: Violet
                [0.05, 0.75, 0.78, 1.0],  # D4: Cyan
                [0.95, 0.60, 0.10, 1.0],  # D5: Orange
                [0.35, 0.75, 0.25, 1.0],  # D6: Green
                [0.55, 0.25, 0.75, 1.0],  # D7: Purple
                [0.25, 0.85, 0.55, 1.0],  # D8: Emerald
                [0.85, 0.85, 0.15, 1.0],  # D9: Yellow
                [0.45, 0.45, 0.45, 1.0],  # D10: Grey
            ]

            init_pos = initial_positions(len(self.ids))
            lag = float(self.get_parameter('plant_lag_s').value)
            self.drones = {}
            for i, d in enumerate(self.ids):
                dr = PyBulletDrone(d, i, init_pos[i], color_palette[i % len(color_palette)])
                dr.lag_s = lag
                self.drones[d] = dr

            self.start_t = None
            self.last_time = None
            self.drop_start = float(self.get_parameter('camera_dropout_start_s').value)
            self.drop_duration = float(self.get_parameter('camera_dropout_duration_s').value)
            self.targets = {d: np.zeros(3) for d in self.ids}
            self.cmd_recv = -math.inf
            self.cmd_timeout = float(self.get_parameter('command_timeout_s').value)
            self.cap_cam = float(self.get_parameter('camera_capture_delay_s').value)
            self.cap_baro = float(self.get_parameter('baro_capture_delay_s').value)
            self.xy_noise = float(self.get_parameter('camera_sigma_xy_m').value)
            self.z_noise = float(self.get_parameter('camera_sigma_z_m').value)
            self.baro_noise = float(self.get_parameter('baro_sigma_m').value)
            self.baro_bias = float(self.get_parameter('baro_bias_m').value)

            # Publishers
            self.cam_pub = {}
            self.baro_pub = {}
            self.heading_pub = {}
            self.gt_pub = {}
            self.wind_pub = self.create_publisher(Vector3Stamped, '/swarm/wind', 10)
            for d in self.ids:
                self.cam_pub[d] = self.create_publisher(PoseWithCovarianceStamped, f'/swarm/{d}/camera_pose', 10)
                self.baro_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/baro_sample', 10)
                self.heading_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/imu_heading', 10)
                self.gt_pub[d] = self.create_publisher(Odometry, f'/swarm/{d}/ground_truth', 10)

            # Subscriptions
            self.create_subscription(String, '/swarm/rc_candidates', self.on_candidate, 10)

            # Independent Timers for Physics and Multi-rate Sensors
            self.create_timer(self.plant_dt, self.step_physics)
            self.create_timer(1.0 / float(self.get_parameter('camera_hz').value), self.camera_callback)
            self.create_timer(1.0 / float(self.get_parameter('baro_hz').value), self.baro_callback)
            self.create_timer(1.0 / float(self.get_parameter('heading_hz').value), self.heading_callback)

            self.get_logger().info(f"PyBullet 3D Swarm Plant ready with {len(self.ids)} Pluto drones (GUI={gui}, Wind={self.enable_wind}).")

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_candidate(self, m):
            try:
                obj = json.loads(m.data)
                if not obj.get('preview_only', False) or obj.get('drone_ids') != self.ids:
                    return
                incoming = obj.get('rc_preview', {})
                if set(incoming) != set(self.ids):
                    return
                target = {d: rc_to_world_accel(incoming[d]) for d in self.ids}
                if any(not np.isfinite(a).all() or np.linalg.norm(a) > 3.0 for a in target.values()):
                    return
                self.targets = target
                self.cmd_recv = self.now()
            except Exception:
                return

        def step_physics(self):
            t = self.now()
            if self.start_t is None:
                self.start_t = t
            dt = self.plant_dt if self.last_time is None else t - self.last_time
            self.last_time = t
            if not 0.001 <= dt <= 0.06:
                return

            # Head-on disturbance injection
            if self.headon_start >= 0 and not self.headon_injected and t - self.start_t >= self.headon_start:
                self.headon_injected = True
                n = len(self.ids)
                ia = (n - 1) // 2
                ib = ia + 1
                self.drones[self.ids[ia]].v[0] = self.headon_speed / 2.0
                self.drones[self.ids[ib]].v[0] = -self.headon_speed / 2.0
                self.get_logger().warn(f'INJECTED HEAD-ON VELOCITY: {self.ids[ia]} and {self.ids[ib]} closing at {self.headon_speed:.2f} m/s')

            # Dynamic aerodynamic wind vector
            current_wind = np.zeros(3)
            if self.enable_wind and self.cmd_recv > 0:
                elapsed = max(0.0, t - self.cmd_recv)
                omega = 2.0 * math.pi * self.wind_gust_freq
                gust_x = self.wind_gust_amp * math.cos(omega * elapsed) + float(self.rng.normal(0, 0.03))
                gust_y = self.wind_gust_amp * math.sin(omega * elapsed) + float(self.rng.normal(0, 0.03))
                gust_z = 0.15 * self.wind_gust_amp * math.sin(2.0 * omega * elapsed)
                current_wind = self.wind_mean + np.array([gust_x, gust_y, gust_z])

            # Publish Wind Telemetry
            stamp = to_stamp(t)
            if self.enable_wind:
                w_msg = Vector3Stamped()
                w_msg.header.frame_id = 'map'
                w_msg.header.stamp = stamp
                w_msg.vector.x, w_msg.vector.y, w_msg.vector.z = map(float, current_wind)
                self.wind_pub.publish(w_msg)

            # Step drone physics & update PyBullet 3D scene
            age = t - self.cmd_recv
            for d, drone in self.drones.items():
                a_cmd = self.targets[d] if 0 <= age <= self.cmd_timeout else np.zeros(3)
                wind_force = None
                if self.enable_wind and self.cmd_recv > 0:
                    v_rel = current_wind - drone.v
                    speed_rel = float(np.linalg.norm(v_rel))
                    wind_force = self.wind_drag_coeff * speed_rel * v_rel

                drone.step(a_cmd, dt, wind_force=wind_force)

                gt = Odometry()
                gt.header.frame_id = 'map'
                gt.child_frame_id = 'map'
                gt.header.stamp = stamp
                gt.pose.pose.position.x = float(drone.p[0])
                gt.pose.pose.position.y = float(drone.p[1])
                gt.pose.pose.position.z = float(drone.p[2])
                gt.twist.twist.linear.x = float(drone.v[0])
                gt.twist.twist.linear.y = float(drone.v[1])
                gt.twist.twist.linear.z = float(drone.v[2])
                self.gt_pub[d].publish(gt)

            p.stepSimulation()

        def camera_callback(self):
            now = self.now()
            t = now - self.cap_cam
            if self.start_t is not None and self.drop_start >= 0:
                elapsed = now - self.start_t
                if self.drop_start <= elapsed < self.drop_start + self.drop_duration:
                    return

            for d, drone in self.drones.items():
                pos = drone.p - drone.v * self.cap_cam
                noise = self.rng.normal(0, [self.xy_noise, self.xy_noise, self.z_noise])
                noisy_pos = pos + noise
                m = PoseWithCovarianceStamped()
                m.header.frame_id = 'map'
                m.header.stamp = to_stamp(t)
                m.pose.pose.position.x = float(noisy_pos[0])
                m.pose.pose.position.y = float(noisy_pos[1])
                m.pose.pose.position.z = float(noisy_pos[2])
                m.pose.pose.orientation.w = 1.0
                m.pose.covariance[0] = self.xy_noise ** 2
                m.pose.covariance[7] = self.xy_noise ** 2
                m.pose.covariance[14] = self.z_noise ** 2
                self.cam_pub[d].publish(m)

        def baro_callback(self):
            now = self.now()
            t = now - self.cap_baro
            for d, drone in self.drones.items():
                m = Vector3Stamped()
                m.header.frame_id = 'map'
                m.header.stamp = to_stamp(t)
                m.vector.z = float(drone.p[2] - drone.v[2] * self.cap_baro + self.baro_bias + self.rng.normal(0, self.baro_noise))
                m.vector.x = float(drone.v[2] + self.rng.normal(0, 0.05))
                m.vector.y = self.baro_noise
                self.baro_pub[d].publish(m)

        def heading_callback(self):
            now = self.now()
            for d in self.ids:
                m = Vector3Stamped()
                m.header.frame_id = 'map'
                m.header.stamp = to_stamp(now)
                m.vector.z = 0.0
                self.heading_pub[d].publish(m)

    node = PyBulletPlantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        p.disconnect()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
