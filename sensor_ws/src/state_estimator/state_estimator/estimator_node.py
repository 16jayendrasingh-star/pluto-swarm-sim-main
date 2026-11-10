import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, CameraInfo
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
import numpy as np

class D455StateEstimator(Node):
    def __init__(self):
        super().__init__('d455_state_estimator')
        self.bridge = CvBridge()

        self.latest_rgb = None
        self.latest_depth_m = None
        self.latest_imu = None
        self.intrinsics = None

        # Subscribers for RealSense D455f
        self.rgb_sub = self.create_subscription(
            Image, '/camera/camera/color/image_raw', self.rgb_cb, 10)
        self.depth_sub = self.create_subscription(
            Image, '/camera/camera/aligned_depth_to_color/image_raw', self.depth_cb, 10)
        self.cam_info_sub = self.create_subscription(
            CameraInfo, '/camera/camera/aligned_depth_to_color/camera_info', self.cam_info_cb, 10)
        self.imu_sub = self.create_subscription(
            Imu, '/camera/camera/imu', self.imu_cb, 10)

        # Publisher for output state (x, y, z, vx, vy, vz)
        self.odom_pub = self.create_publisher(Odometry, '/state_estimation/odom', 10)

        # 30 Hz timer loop
        self.timer = self.create_timer(0.033, self.run_pipeline)
        self.get_logger().info("D455f Pipeline Node Started! Waiting for camera streams...")

    def cam_info_cb(self, msg):
        if self.intrinsics is None:
            self.intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
            self.get_logger().info(f"Intrinsics received: fx={msg.k[0]:.1f}, fy={msg.k[4]:.1f}")

    def rgb_cb(self, msg):
        self.latest_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def depth_cb(self, msg):
        depth_mm = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        self.latest_depth_m = depth_mm.astype(np.float32) / 1000.0

    def imu_cb(self, msg):
        accel = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        gyro = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        self.latest_imu = (accel, gyro)

    def calculate_state_algo(self, rgb, depth_meters, imu, intrinsics):
        # YOUR ALGORITHM GOES HERE TOMORROW
        x, y, z = 1.0, 2.0, 0.5
        vx, vy, vz = 0.1, 0.0, -0.05
        return x, y, z, vx, vy, vz

    def run_pipeline(self):
        if self.latest_rgb is None or self.latest_depth_m is None or self.latest_imu is None or self.intrinsics is None:
            return

        x, y, z, vx, vy, vz = self.calculate_state_algo(
            self.latest_rgb, self.latest_depth_m, self.latest_imu, self.intrinsics
        )

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'camera_link'
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.position.z = float(z)
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.linear.z = float(vz)
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = D455StateEstimator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
