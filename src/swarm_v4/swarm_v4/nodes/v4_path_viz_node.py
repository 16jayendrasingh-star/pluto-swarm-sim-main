#!/usr/bin/env python3
"""RViz path overlay: desired path vs actual path for every drone. Draw-only, nothing is fed back.

Subscribes
  /swarm/desired_trajectory        the references the controller is told to track (after the supervisor)
  /swarm/<id>/ground_truth         the drone's true position (a viewer/evaluation node, like metrics/logger)
Publishes
  /swarm/viz/paths                 visualization_msgs/MarkerArray, frame 'map', ~10 Hz

Per drone (colour from viz/palette.py):
  actual   bright line strip       where the drone really went
  desired  dark line strip         the commanded path
  target   dark sphere             the desired position right now
  error    thin line               from the drone to its current target (the instantaneous tracking error)

In RViz add a MarkerArray display on /swarm/viz/paths (the shipped v4_mission.rviz already has one).
The PyBullet window has its own copy of this overlay (nodes/pluto_viewer.py); both use viz/trails.py + viz/palette.py.
"""
import numpy as np

from swarm_v4.swarm_size import check_drone_count
from swarm_v4.viz.palette import drone_color, darker
from swarm_v4.viz.trails import TrailBuffer
from .v4_common import read_traj_msg


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Point
    from nav_msgs.msg import Odometry
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    from visualization_msgs.msg import Marker, MarkerArray

    rclpy.init(args=args)

    class PathVizNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_path_viz')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('rate_hz', 10.0), ('trail_len', 300),
                         ('min_step_m', 0.02)]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            check_drone_count(len(self.ids), 'v4_path_viz_node')
            n, step = int(g('trail_len')), float(g('min_step_m'))
            self.actual = {d: TrailBuffer(n, step) for d in self.ids}
            self.desired = {d: TrailBuffer(n, step) for d in self.ids}
            self.pos = {}
            self.target = {}
            for d in self.ids:
                self.create_subscription(Odometry, f'/swarm/{d}/ground_truth', lambda m, d=d: self.on_truth(d, m), 10)
            self.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory', self.on_desired, 10)
            self.pub = self.create_publisher(MarkerArray, '/swarm/viz/paths', 5)
            self.create_timer(1.0 / float(g('rate_hz')), self.publish)
            self.get_logger().info(f'path overlay for {len(self.ids)} drone(s) on /swarm/viz/paths')

        def on_truth(self, d, m):
            p = m.pose.pose.position
            self.pos[d] = np.array([p.x, p.y, p.z])
            self.actual[d].track(self.pos[d])

        def on_desired(self, m):
            r = read_traj_msg(m)
            if r is None:
                return
            for d, (p, _v, _a) in r[1].items():
                if d in self.desired:
                    self.target[d] = p
                    self.desired[d].track(p)

        def line(self, ns, idx, pts, color, width):
            mk = Marker()
            mk.header.frame_id = 'map'
            mk.header.stamp = self.get_clock().now().to_msg()
            mk.ns, mk.id, mk.type, mk.action = ns, idx, Marker.LINE_STRIP, Marker.ADD
            mk.scale.x = width
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = (*color, 1.0)
            mk.pose.orientation.w = 1.0
            mk.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
            return mk

        def sphere(self, idx, p, color):
            mk = Marker()
            mk.header.frame_id = 'map'
            mk.header.stamp = self.get_clock().now().to_msg()
            mk.ns, mk.id, mk.type, mk.action = 'target', idx, Marker.SPHERE, Marker.ADD
            mk.scale.x = mk.scale.y = mk.scale.z = 0.07
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = (*color, 1.0)
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = (float(x) for x in p)
            mk.pose.orientation.w = 1.0
            return mk

        def publish(self):
            out = MarkerArray()
            for k, d in enumerate(self.ids):
                col = drone_color(k)
                if len(self.actual[d].points) >= 2:
                    out.markers.append(self.line('actual', k, self.actual[d].points, col, 0.014))
                if len(self.desired[d].points) >= 2:
                    out.markers.append(self.line('desired', k, self.desired[d].points, darker(col), 0.007))
                if d in self.target:
                    out.markers.append(self.sphere(k, self.target[d], darker(col)))
                if d in self.target and d in self.pos:
                    out.markers.append(self.line('error', k, [self.pos[d], self.target[d]], darker(col, 0.6), 0.004))
            if out.markers:
                self.pub.publish(out)

    node = PathVizNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
