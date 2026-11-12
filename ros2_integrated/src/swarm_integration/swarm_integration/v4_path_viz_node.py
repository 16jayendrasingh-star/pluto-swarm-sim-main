#!/usr/bin/env python3
"""RViz-only desired versus actual trajectory overlay."""
import numpy as np

from .v4_common import read_traj_msg
from .viz_utils import TrailBuffer, darker, drone_color


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from geometry_msgs.msg import Point
    from nav_msgs.msg import Odometry
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init(args=args)

    class PathVizNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_path_viz')
            for key, value in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('rate_hz', 10.0),
                               ('trail_len', 300), ('min_step_m', 0.02)]:
                self.declare_parameter(key, value)
            get = lambda key: self.get_parameter(key).value
            self.ids = sorted(get('drone_ids'))
            length, step = int(get('trail_len')), float(get('min_step_m'))
            self.actual = {drone: TrailBuffer(length, step) for drone in self.ids}
            self.desired = {drone: TrailBuffer(length, step) for drone in self.ids}
            self.position, self.target = {}, {}
            for drone in self.ids:
                self.create_subscription(Odometry, f'/swarm/{drone}/ground_truth',
                                         lambda message, drone=drone: self.on_truth(drone, message), 10)
            self.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory', self.on_desired, 10)
            self.publisher = self.create_publisher(MarkerArray, '/swarm/viz/paths', 5)
            self.create_timer(1.0 / float(get('rate_hz')), self.publish_paths)

        def on_truth(self, drone, message):
            point = message.pose.pose.position
            self.position[drone] = np.array([point.x, point.y, point.z])
            self.actual[drone].track(self.position[drone])

        def on_desired(self, message):
            trajectory = read_traj_msg(message)
            if trajectory is None:
                return
            for drone, (position, _velocity, _acceleration) in trajectory[1].items():
                if drone in self.desired:
                    self.target[drone] = position
                    self.desired[drone].track(position)

        def line(self, namespace, marker_id, points, color, width):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns, marker.id = namespace, marker_id
            marker.type, marker.action = Marker.LINE_STRIP, Marker.ADD
            marker.scale.x = width
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (*color, 1.0)
            marker.pose.orientation.w = 1.0
            marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in points]
            return marker

        def sphere(self, marker_id, position, color):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns, marker.id = 'target', marker_id
            marker.type, marker.action = Marker.SPHERE, Marker.ADD
            marker.scale.x = marker.scale.y = marker.scale.z = 0.036
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (*color, 1.0)
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, position)
            marker.pose.orientation.w = 1.0
            return marker

        def publish_paths(self):
            output = MarkerArray()
            for index, drone in enumerate(self.ids):
                color = drone_color(index)
                if len(self.actual[drone].points) >= 2:
                    output.markers.append(self.line('actual', index, self.actual[drone].points, color, 0.014))
                if len(self.desired[drone].points) >= 2:
                    output.markers.append(self.line('desired', index, self.desired[drone].points, darker(color), 0.007))
                if drone in self.target:
                    output.markers.append(self.sphere(index, self.target[drone], darker(color)))
                if drone in self.target and drone in self.position:
                    output.markers.append(self.line('error', index, [self.position[drone], self.target[drone]],
                                                    darker(color, 0.6), 0.004))
            if output.markers:
                self.publisher.publish(output)

    node = PathVizNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
