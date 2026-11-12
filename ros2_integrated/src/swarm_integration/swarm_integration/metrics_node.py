"""Aggregate simulation only: desired vs true XYZ, GCS estimate error, clearance."""
import os,json,math
from collections import deque
from pathlib import Path
import numpy as np
from .ros_helpers import seconds,odom_vectors


def find_pluto_mesh():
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
    if os.path.exists('/home/joker/pluto_drone.obj'):
        return '/home/joker/pluto_drone.obj'
    return None


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    from visualization_msgs.msg import Marker,MarkerArray
    from geometry_msgs.msg import PoseArray
    from .ros_helpers import to_stamp

    class MetricsNode(Node):
        def __init__(self):
            super().__init__('swarm_bench_metrics')
            self.declare_parameter('report_dir', '')
            self.report_dir = str(self.get_parameter('report_dir').value)
            self.pending = {'tracking': {}, 'estimate': {}}
            self.history = {}
            self.wave_sums = {'tracking': [0.0, 0], 'estimate': [0.0, 0]}
            self.declare_parameter('drone_ids',['D1','D2','D3','D4'])
            self.ids=sorted(self.get_parameter('drone_ids').value)
            self.truth={};self.est={};self.refs={};self.controls={};self.status='IDLE'
            self.rmse_sum=0.;self.rmse_n=0;self.estimate_sum=0.;self.estimate_n=0
            self.min_separation=math.inf;self.max_error=0.
            self.subs=[]
            for d in self.ids:
                self.subs.append(self.create_subscription(Odometry,f'/swarm/{d}/ground_truth',
                    lambda m,id=d:self.on_truth(id,m),10))
                self.subs.append(self.create_subscription(Odometry,f'/swarm/{d}/estimated_state',
                    lambda m,id=d:self.on_est(id,m),10))
            self.create_subscription(MultiDOFJointTrajectory,'/swarm/desired_trajectory',self.on_ref,10)
            self.create_subscription(String,'/swarm/control_status',self.on_control,10)
            self.create_subscription(String,'/swarm/formation_status',self.on_status,10)
            self.create_subscription(PoseArray, '/sim/truth_poses', self.on_truth_batch, 10)
            self.out=self.create_publisher(String,'/swarm/metrics',10)
            self.markers=self.create_publisher(MarkerArray,'/swarm/markers',10)
            self.create_timer(1.0,self.tick)
        def on_truth(self,d,m):
            try:p,_,_,_=odom_vectors(m);self.truth[d]=p
            except ValueError:return
            stamp = seconds(m.header.stamp)
            history = self.history.setdefault(d, deque(maxlen=1000))
            history.append((stamp, p.copy()))
            for kind in ('tracking', 'estimate'):
                pending = self.pending[kind].setdefault(d, deque())
                while pending and pending[0][0] <= stamp:
                    target_time, target, phase = pending.popleft()
                    bracket = next(((a, b) for a, b in zip(history, list(history)[1:])
                                    if a[0] <= target_time <= b[0]), None)
                    if bracket is None:
                        continue
                    a, b = bracket
                    fraction = (target_time-a[0]) / max(b[0]-a[0], 1e-12)
                    true_position = a[1] + fraction*(b[1]-a[1])
                    squared = float(np.sum((true_position-target)**2))
                    if kind == 'tracking':
                        self.rmse_sum += squared
                        self.rmse_n += 1
                        self.max_error = max(self.max_error, math.sqrt(squared))
                    else:
                        self.estimate_sum += squared
                        self.estimate_n += 1
                    if phase == 'WAVE':
                        self.wave_sums[kind][0] += squared
                        self.wave_sums[kind][1] += 1
        def on_truth_batch(self, message):
            if len(message.poses) != len(self.ids):
                return
            positions = np.array([[p.position.x, p.position.y, p.position.z] for p in message.poses])
            minimum = min(np.linalg.norm(positions[i]-positions[j])
                          for i in range(len(positions)) for j in range(i+1, len(positions)))
            self.min_separation = min(self.min_separation, float(minimum))
        def on_est(self,d,m):
            try:p,_,_,_=odom_vectors(m);self.est[d]=p
            except ValueError:return
            self.pending['estimate'].setdefault(d, deque()).append(
                (seconds(m.header.stamp), p.copy(), self.status))
        def on_ref(self,m):
            if not m.points:return
            stamp = seconds(m.header.stamp)
            self.refs={d:np.array([tr.translation.x,tr.translation.y,tr.translation.z])
                for d,tr in zip(m.joint_names,m.points[0].transforms)}
            for drone, position in self.refs.items():
                self.pending['tracking'].setdefault(drone, deque()).append((stamp, position, self.status))
        def on_control(self,m):
            try:j=json.loads(m.data);self.controls[j.get('status','?')]=self.controls.get(j.get('status','?'),0)+1
            except (ValueError,TypeError):pass
        def on_status(self,m):
            try:self.status=json.loads(m.data).get('status','INVALID')
            except (TypeError,ValueError):pass
        def tick(self):
            out={'phase':self.status,'tracking_rmse_m':math.sqrt(self.rmse_sum/self.rmse_n) if self.rmse_n else None,
                'max_position_error_m':self.max_error if self.rmse_n else None,
                'gcs_rmse_m':math.sqrt(self.estimate_sum/self.estimate_n) if self.estimate_n else None,
                'minimum_true_separation_m':self.min_separation if math.isfinite(self.min_separation) else None,
                'controller_status_counts':self.controls,'tracked_samples':self.rmse_n,
                'simulation_only':True}
            for kind, (total, count) in self.wave_sums.items():
                out[f'wave_{kind}_rms_cm'] = 100*math.sqrt(total/count) if count else None
                out[f'wave_{kind}_samples'] = count
            out['score_alignment'] = 'truth interpolated at each reference or estimate timestamp'
            if self.report_dir:
                folder = Path(self.report_dir)
                folder.mkdir(parents=True, exist_ok=True)
                temporary = folder / 'aligned_metrics.tmp'
                temporary.write_text(json.dumps(out, indent=2)+'\n')
                temporary.replace(folder / 'aligned_metrics.json')
            m=String();m.data=json.dumps(out);self.out.publish(m)
            self.get_logger().info(json.dumps(out))
            # Actual drones use realistic Pluto 3D mesh; desired references are translucent spheres.
            marker_msg=MarkerArray()
            mesh_file = find_pluto_mesh()
            for i,d in enumerate(self.ids):
                for j,(label,data) in enumerate((('actual',self.truth),('desired',self.refs))):
                    if d not in data:continue
                    marker=Marker();marker.header.frame_id='map';marker.header.stamp=to_stamp(self.get_clock().now().nanoseconds*1e-9)
                    marker.ns='swarm_'+label;marker.id=2*i+j
                    marker.action=Marker.ADD
                    marker.pose.position.x,marker.pose.position.y,marker.pose.position.z=map(float,data[d])
                    marker.pose.orientation.w=1.
                    if j==0 and mesh_file:
                        marker.type=Marker.MESH_RESOURCE
                        marker.mesh_resource='file://'+mesh_file
                        marker.scale.x=marker.scale.y=marker.scale.z=1.0
                        marker.mesh_use_embedded_materials=False
                    else:
                        marker.type=Marker.SPHERE
                        marker.scale.x=marker.scale.y=marker.scale.z=.14 if j==0 else .09
                    marker.color.r=(i*0.37)%1.0;marker.color.g=(.4+i*.19)%1.;marker.color.b=(.85-i*.08)%1.
                    marker.color.a=1. if j==0 else .45
                    marker_msg.markers.append(marker)
            self.markers.publish(marker_msg)
    rclpy.init();node=MetricsNode()
    try:rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):pass
    except RuntimeError as exc:
        # Humble may fail to convert an in-flight message during SIGINT teardown.
        if rclpy.ok() or 'Unable to convert call argument to Python object' not in str(exc):
            raise
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
