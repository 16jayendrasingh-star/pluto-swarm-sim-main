"""Aggregate simulation only: desired vs true XYZ, GCS estimate error, clearance."""

import os, json, math
import numpy as np
from .ros_helpers import seconds, odom_vectors
from swarm_v4.swarm_size import min_pairwise_distance


def find_pluto_mesh():
    try:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory('swarm_v4')
        cand = os.path.join(share, 'models', 'pluto_drone.obj')
        if os.path.exists(cand):
            return cand
    except Exception:
        pass
    src_cand = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'models', 'pluto_drone.obj'))
    if os.path.exists(src_cand):
        return src_cand
    home_cand = os.path.expanduser('~/pluto_drone.obj')    # was a fixed /home/<user>/ path (2026-12-03, portable)
    if os.path.exists(home_cand):
        return home_cand
    return None


def main():
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    from visualization_msgs.msg import Marker, MarkerArray
    from .ros_helpers import to_stamp

    class MetricsNode(Node):
        def __init__(self):
            super().__init__('swarm_bench_metrics')
            self.declare_parameter('drone_ids', ['D1', 'D2', 'D3', 'D4'])
            self.ids = sorted(self.get_parameter('drone_ids').value)
            self.truth = {}
            self.est = {}
            self.refs = {}
            self.controls = {}
            self.status = 'IDLE'
            self.rmse_sum = 0.0
            self.rmse_n = 0
            self.estimate_sum = 0.0
            self.estimate_n = 0
            self.min_separation = math.inf
            self.max_error = 0.0
            self.subs = []
            for d in self.ids:
                self.subs.append(
                    self.create_subscription(
                        Odometry, f'/swarm/{d}/ground_truth', lambda m, id=d: self.on_truth(id, m), 10
                    )
                )
                self.subs.append(
                    self.create_subscription(
                        Odometry, f'/swarm/{d}/estimated_state', lambda m, id=d: self.on_est(id, m), 10
                    )
                )
            self.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory', self.on_ref, 10)
            self.create_subscription(String, '/swarm/control_status', self.on_control, 10)
            self.create_subscription(String, '/swarm/formation_status', self.on_status, 10)
            self.out = self.create_publisher(String, '/swarm/metrics', 10)
            self.markers = self.create_publisher(MarkerArray, '/swarm/markers', 10)
            self.create_timer(1.0, self.tick)

        def on_truth(self, d, m):
            try:
                p, _, _, _ = odom_vectors(m)
                self.truth[d] = p
            except ValueError:
                return
            if all(k in self.truth for k in self.ids):
                positions = [self.truth[k] for k in self.ids]
                sep = min_pairwise_distance(positions)  # None for a single drone (no pair)
                if sep is not None:
                    self.min_separation = min(self.min_separation, sep)

        def on_est(self, d, m):
            try:
                p, _, _, _ = odom_vectors(m)
                self.est[d] = p
            except ValueError:
                return

        def on_ref(self, m):
            if not m.points:
                return
            self.refs = {
                d: np.array([tr.translation.x, tr.translation.y, tr.translation.z])
                for d, tr in zip(m.joint_names, m.points[0].transforms)
            }

        def on_control(self, m):
            try:
                j = json.loads(m.data)
                self.controls[j.get('status', '?')] = self.controls.get(j.get('status', '?'), 0) + 1
            except (ValueError, TypeError):
                pass

        def on_status(self, m):
            try:
                self.status = json.loads(m.data).get('status', 'INVALID')
            except (TypeError, ValueError):
                pass

        def tick(self):
            for d, p in self.truth.items():
                if d in self.refs:
                    e = float(np.linalg.norm(p - self.refs[d]))
                    self.rmse_sum += e * e
                    self.rmse_n += 1
                    self.max_error = max(self.max_error, e)
                if d in self.est:
                    e = float(np.linalg.norm(p - self.est[d]))
                    self.estimate_sum += e * e
                    self.estimate_n += 1
            out = {
                'phase': self.status,
                'tracking_rmse_m': math.sqrt(self.rmse_sum / self.rmse_n) if self.rmse_n else None,
                'max_position_error_m': self.max_error if self.rmse_n else None,
                'gcs_rmse_m': math.sqrt(self.estimate_sum / self.estimate_n) if self.estimate_n else None,
                'minimum_true_separation_m': self.min_separation if math.isfinite(self.min_separation) else None,
                'controller_status_counts': self.controls,
                'tracked_samples': self.rmse_n,
                'simulation_only': True,
            }
            m = String()
            m.data = json.dumps(out)
            self.out.publish(m)
            self.get_logger().info(json.dumps(out))
            # Actual drones use realistic Pluto 3D mesh; desired references are translucent spheres.
            marker_msg = MarkerArray()
            mesh_file = find_pluto_mesh()
            for i, d in enumerate(self.ids):
                for j, (label, data) in enumerate((('actual', self.truth), ('desired', self.refs))):
                    if d not in data:
                        continue
                    marker = Marker()
                    marker.header.frame_id = 'map'
                    marker.header.stamp = to_stamp(self.get_clock().now().nanoseconds * 1e-9)
                    marker.ns = 'swarm_' + label
                    marker.id = 2 * i + j
                    marker.action = Marker.ADD
                    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, data[d])
                    marker.pose.orientation.w = 1.0
                    if j == 0 and mesh_file:
                        marker.type = Marker.MESH_RESOURCE
                        marker.mesh_resource = 'file://' + mesh_file
                        marker.scale.x = marker.scale.y = marker.scale.z = 1.0
                        marker.mesh_use_embedded_materials = False
                    else:
                        marker.type = Marker.SPHERE
                        marker.scale.x = marker.scale.y = marker.scale.z = 0.14 if j == 0 else 0.09
                    marker.color.r = (i * 0.37) % 1.0
                    marker.color.g = (0.4 + i * 0.19) % 1.0
                    marker.color.b = (0.85 - i * 0.08) % 1.0
                    marker.color.a = 1.0 if j == 0 else 0.45
                    marker_msg.markers.append(marker)
            self.markers.publish(marker_msg)

    rclpy.init()
    node = MetricsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
