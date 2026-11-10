"""ROS 2 plant, camera, altimeter and yaw emulator for closed-loop pipeline.

Consumers of /swarm/rc_candidates MUST be simulation-only. There is NO motor
bridge and no ROS path to /drone_command or hardware arming in this workspace.
"""
import json,math
import numpy as np
from .plant import SimplePlant,initial_positions,rc_to_world_accel
from .ros_helpers import to_stamp


def main():
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseWithCovarianceStamped,Vector3Stamped
    from std_msgs.msg import String

    class PlantNode(Node):
        def __init__(self):
            super().__init__('swarm_synthetic_plant')
            for k,v in [('drone_ids',['D1','D2','D3','D4']),('plant_hz',100.),
                ('camera_hz',30.),('baro_hz',20.),('heading_hz',50.),
                ('camera_capture_delay_s',.02),('baro_capture_delay_s',.10),
                ('camera_sigma_xy_m',.006),('camera_sigma_z_m',.008),
                ('baro_sigma_m',.045),('baro_bias_m',.065),('command_timeout_s',.16),
                ('random_seed',17),('plant_lag_s',.075),
                ('camera_dropout_start_s',-1.),('camera_dropout_duration_s',2.),
                ('inject_headon_start_s',-1.),('headon_speed',0.30)]:self.declare_parameter(k,v)
            self.ids=sorted(self.get_parameter('drone_ids').value)
            self.rng=np.random.default_rng(int(self.get_parameter('random_seed').value))
            self.plants={d:SimplePlant.create(p) for d,p in zip(self.ids,initial_positions(len(self.ids)))}
            for p in self.plants.values():p.lag_s=float(self.get_parameter('plant_lag_s').value)
            self.start_t=None
            self.drop_start=float(self.get_parameter('camera_dropout_start_s').value)
            self.drop_duration=float(self.get_parameter('camera_dropout_duration_s').value)
            self.headon_start=float(self.get_parameter('inject_headon_start_s').value)
            self.headon_speed=float(self.get_parameter('headon_speed').value)
            self.headon_injected=False
            self.targets={d:np.zeros(3) for d in self.ids}
            self.cmd_recv=-math.inf;self.last_time=None
            self.cmd_timeout=float(self.get_parameter('command_timeout_s').value)
            self.cap_cam=float(self.get_parameter('camera_capture_delay_s').value)
            self.cap_baro=float(self.get_parameter('baro_capture_delay_s').value)
            self.xy_noise=float(self.get_parameter('camera_sigma_xy_m').value)
            self.z_noise=float(self.get_parameter('camera_sigma_z_m').value)
            self.baro_noise=float(self.get_parameter('baro_sigma_m').value)
            self.baro_bias=float(self.get_parameter('baro_bias_m').value)
            self.cam_pub={};self.baro_pub={};self.heading_pub={};self.gt_pub={}
            for d in self.ids:
                self.cam_pub[d]=self.create_publisher(PoseWithCovarianceStamped,f'/swarm/{d}/camera_pose',10)
                self.baro_pub[d]=self.create_publisher(Vector3Stamped,f'/swarm/{d}/baro_sample',10)
                self.heading_pub[d]=self.create_publisher(Vector3Stamped,f'/swarm/{d}/imu_heading',10)
                self.gt_pub[d]=self.create_publisher(Odometry,f'/swarm/{d}/ground_truth',10)
            self.create_subscription(String,'/swarm/rc_candidates',self.on_candidate,10)
            for name,hz,fn in [('plant_hz','plant_hz',self.step),('camera_hz','camera_hz',self.camera),
                               ('baro_hz','baro_hz',self.baro),('heading_hz','heading_hz',self.heading)]:
                self.create_timer(1/float(self.get_parameter(hz).value),fn)
            self.get_logger().warning('SIMULATION ONLY: toy point-mass model consuming preview RC')
        def now(self):return self.get_clock().now().nanoseconds*1e-9
        def on_candidate(self,m):
            try:
                obj=json.loads(m.data)
                if not obj.get('preview_only',False) or obj.get('drone_ids')!=self.ids:return
                incoming=obj.get('rc_preview',{})
                if set(incoming)!=set(self.ids):return
                target={d:rc_to_world_accel(incoming[d]) for d in self.ids}
                if any(not np.isfinite(a).all() or np.linalg.norm(a)>3 for a in target.values()):return
                self.targets=target;self.cmd_recv=self.now()
            except (ValueError,TypeError,KeyError):return
        def step(self):
            t=self.now();dt=.01 if self.last_time is None else t-self.last_time;self.last_time=t
            if self.start_t is None:self.start_t=t
            if not .001<=dt<=.06:return
            if self.headon_start>=0 and not self.headon_injected and t-self.start_t>=self.headon_start:
                self.headon_injected=True
                n=len(self.ids);ia=(n-1)//2;ib=ia+1
                self.plants[self.ids[ia]].v[0]=self.headon_speed/2
                self.plants[self.ids[ib]].v[0]=-self.headon_speed/2
                self.get_logger().warn(f'INJECTED HEAD-ON VELOCITY: {self.ids[ia]} and {self.ids[ib]} closing at {self.headon_speed:.2f} m/s')
            age=t-self.cmd_recv
            for d,plant in self.plants.items():
                # In simulation we model an ideal hover at command loss, not
                # a physical emergency procedure. External failsafe still needed.
                target=self.targets[d] if 0<=age<=self.cmd_timeout else np.zeros(3)
                plant.step(target,dt)
                gt=Odometry();gt.header.frame_id='map';gt.child_frame_id='map'
                gt.header.stamp=to_stamp(t)
                gt.pose.pose.position.x,gt.pose.pose.position.y,gt.pose.pose.position.z=map(float,plant.p)
                gt.pose.pose.orientation.w=1.
                gt.twist.twist.linear.x,gt.twist.twist.linear.y,gt.twist.twist.linear.z=map(float,plant.v)
                self.gt_pub[d].publish(gt)
        def camera(self):
            now=self.now();t=now-self.cap_cam
            if self.start_t is not None and self.drop_start>=0:
                elapsed=now-self.start_t
                if self.drop_start<=elapsed<self.drop_start+self.drop_duration:return
            for d,plant in self.plants.items():
                # First-order backward approximation to the image capture time.
                p=plant.p-plant.v*self.cap_cam
                noise=self.rng.normal(0,[self.xy_noise,self.xy_noise,self.z_noise])
                x=p+noise
                m=PoseWithCovarianceStamped();m.header.frame_id='map';m.header.stamp=to_stamp(t)
                m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,x)
                m.pose.pose.orientation.w=1.
                for i,sig in enumerate([self.xy_noise,self.xy_noise,self.z_noise]):
                    m.pose.covariance[6*i+i]=sig*sig
                self.cam_pub[d].publish(m)
        def baro(self):
            now=self.now();t=now-self.cap_baro
            for d,plant in self.plants.items():
                m=Vector3Stamped();m.header.frame_id='map';m.header.stamp=to_stamp(t)
                m.vector.z=float(plant.p[2]-plant.v[2]*self.cap_baro+self.baro_bias+self.rng.normal(0,self.baro_noise))
                m.vector.x=float(plant.v[2]+self.rng.normal(0,.05))
                m.vector.y=self.baro_noise
                self.baro_pub[d].publish(m)
        def heading(self):
            now=self.now()
            for d in self.ids:
                m=Vector3Stamped();m.header.frame_id='map';m.header.stamp=to_stamp(now)
                m.vector.z=0.  # fixed-yaw simplified model, no rotational physics
                self.heading_pub[d].publish(m)
    rclpy.init();node=PlantNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
