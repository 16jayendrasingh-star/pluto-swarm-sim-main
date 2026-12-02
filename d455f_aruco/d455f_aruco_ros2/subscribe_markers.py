"""Print fresh floor measurements from /d455f/markers."""
import rclpy
from rclpy.qos import qos_profile_sensor_data

from d455f_aruco_tracker.msg import MarkerArray


def read_markers(message):
    if not message.world_valid:
        return
    for marker in message.markers:
        if not marker.verified:
            continue
        p = marker.position
        depth = f'{marker.depth_m:.3f} m' if marker.depth_confirmed else 'unavailable'
        print(f'ID {marker.id}: XYZ ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m, '
              f'marker height {marker.height_m:.3f} m, depth {depth}', flush=True)


def main():
    rclpy.init()
    node = rclpy.create_node('d455f_marker_listener')
    node.create_subscription(MarkerArray, '/d455f/markers', read_markers, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
