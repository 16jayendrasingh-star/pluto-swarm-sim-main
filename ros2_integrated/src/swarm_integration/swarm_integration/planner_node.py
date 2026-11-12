"""Swarm planner -> timestamped MultiDOF group references, 50 Hz.

Potentially slow Hungarian/A* acquisition runs on a worker, not on the
planner's reference-publication timer. No old references during replanning.
"""
from concurrent.futures import ThreadPoolExecutor
import json,math
import numpy as np
from swarm_planner.mission import SwarmPlanner
from swarm_planner.models import DroneState,PlannerConfig
from .ros_helpers import seconds,to_stamp,odom_vectors


def make_plan(states,ids,task,at_time,control_lead,previous_hold=None,planner_options=None):
    planner=SwarmPlanner(PlannerConfig(control_lead_s=control_lead,**(planner_options or {})))
    for d in ids:planner.update(states[d])
    planner.request(task,ids=ids)
    if previous_hold:
        # Preserve the last commanded noise-free hold on line -> circle chain.
        planner.prev_hold={d:p.copy() for d,p in previous_hold.items() if d in ids}
    result=planner.plan_now(at_time)
    return planner,result


def main():
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from trajectory_msgs.msg import MultiDOFJointTrajectory,MultiDOFJointTrajectoryPoint
    from geometry_msgs.msg import Transform,Twist
    from std_srvs.srv import Trigger

    class PlannerNode(Node):
        def __init__(self):
            super().__init__('swarm_trajectory_planner')
            for key,default in [('drone_ids',['D1','D2','D3','D4']),('task','circle'),
                ('publish_hz',50.0),('command_delay_s',.03),('autostart',True),
                ('auto_stop_wave_after_s',8.0),('acquisition_schedule','parallel'),
                # Simulation safety supervisor: the upstream planner goes silent on BLOCKED /
                # REPLAN_REQUIRED ("external safety supervisor REQUIRED"). An angle-mode drone with
                # no commands simply drifts with the wind, so hold position and replan instead.
                ('auto_hold',True),('auto_replan',True),('max_auto_replans',5),
                ('hold_settle_s',1.5),('hold_max_speed_m_s',0.12)]:self.declare_parameter(key,default)
            self.auto_hold=bool(self.get_parameter('auto_hold').value)
            self.auto_replan=bool(self.get_parameter('auto_replan').value)
            self.max_auto_replans=int(self.get_parameter('max_auto_replans').value)
            self.hold_settle=float(self.get_parameter('hold_settle_s').value)
            self.hold_max_speed=float(self.get_parameter('hold_max_speed_m_s').value)
            self.hold_pos=None;self.hold_since=None;self.auto_replans=0;self.was_complete=False;self.last_replan_t=-1e9
            self.ids=sorted(self.get_parameter('drone_ids').value)
            self.task=str(self.get_parameter('task').value)
            self.schedule=str(self.get_parameter('acquisition_schedule').value)
            self.lead=float(self.get_parameter('command_delay_s').value)
            self.planner=None;self.states={};self.health={};self.health_recv={}
            self.future=None;self.pool=ThreadPoolExecutor(max_workers=1)
            self.pending=None;self.wave_since=None;self.last_status='IDLE'
            self.auto_stop=float(self.get_parameter('auto_stop_wave_after_s').value)
            self.subs=[]
            for d in self.ids:
                self.subs.append(self.create_subscription(Odometry,f'/swarm/{d}/estimated_state',
                    lambda m,id=d:self.on_state(id,m),10))
                self.subs.append(self.create_subscription(String,f'/swarm/{d}/estimator_health',
                    lambda m,id=d:self.on_health(id,m),10))
            self.refpub=self.create_publisher(MultiDOFJointTrajectory,'/swarm/desired_trajectory',10)
            self.statuspub=self.create_publisher(String,'/swarm/formation_status',10)
            self.create_service(Trigger,'/swarm/request_line',lambda req,res:self.ask('line',res))
            self.create_service(Trigger,'/swarm/request_circle',lambda req,res:self.ask('circle',res))
            self.create_service(Trigger,'/swarm/stop_wave',self.stop)
            if bool(self.get_parameter('autostart').value):self.pending=self.task
            self.create_timer(1/float(self.get_parameter('publish_hz').value),self.tick)
        def now(self):return self.get_clock().now().nanoseconds*1e-9
        def on_state(self,d,m):
            try:
                p,v,sigma,_=odom_vectors(m)
                h=self.health.get(d,{})
                self.states[d]=DroneState(d,p,v,seconds(m.header.stamp),sigma,
                    str(h.get('status','LOST')))
            except (ValueError,TypeError):pass
        def on_health(self,d,m):
            try:
                h=json.loads(m.data)
                if h.get('drone_id')!=d:return
                self.health[d]=h;self.health_recv[d]=self.now()
                if d in self.states:
                    s=self.states[d]
                    self.states[d]=DroneState(d,s.position,s.velocity,s.stamp,s.sigma_m,
                                              str(h.get('status','LOST')))
            except (TypeError,ValueError):pass
        def ask(self,task,res):
            if self.future is not None or self.pending is not None or (self.planner and self.planner.status not in ('COMPLETE','BLOCKED','REPLAN_REQUIRED')):
                res.success=False;res.message='Mission already active or planning';return res
            self.pending=task;self.wave_since=None;self.was_complete=False
            res.success=True;res.message='Queued '+task+' after estimator ready';return res
        def stop(self,req,res):
            if self.planner is None or self.planner.status!='WAVE':
                res.success=False;res.message='Not in WAVE';return res
            self.planner.stop();res.success=True;res.message='Wave stop ramp requested';return res
        def ready(self,now):
            return all(d in self.states and d in self.health and
                bool(self.health[d].get('flight_ready',False)) and
                0<=now-self.health_recv.get(d,0)<.14 and
                -.08<=now-self.states[d].stamp<=.13 for d in self.ids)
        def publish_status(self,status,info):
            msg=String();msg.data=json.dumps({'status':status,'task':self.task,
                'drone_ids':self.ids,'stamp':self.now(),**info},default=str)
            self.statuspub.publish(msg)
        def publish_refs(self,out):
            msg=MultiDOFJointTrajectory();msg.header.frame_id='map'
            msg.header.stamp=to_stamp(next(iter(out.setpoints.values())).stamp)
            msg.joint_names=list(self.ids)
            pt=MultiDOFJointTrajectoryPoint()
            # Zero time_from_start means header.stamp is the *execution* timestamp.
            for d in self.ids:
                r=out.setpoints[d]
                tr=Transform();tr.translation.x,tr.translation.y,tr.translation.z=map(float,r.position)
                tr.rotation.w=1.
                v=Twist();v.linear.x,v.linear.y,v.linear.z=map(float,r.velocity)
                a=Twist();a.linear.x,a.linear.y,a.linear.z=map(float,r.acceleration)
                pt.transforms.append(tr);pt.velocities.append(v);pt.accelerations.append(a)
            msg.points.append(pt);self.refpub.publish(msg)
        # ---- simulation safety supervisor (position hold while the planner is silent) ----
        def hold_enter(self,now,why):
            if not self.auto_hold or self.hold_pos is not None:return self.hold_pos is not None
            if not all(d in self.states for d in self.ids):return False
            # freeze slightly ahead of the current estimate so the swarm brakes instead of snapping back
            self.hold_pos={d:self.states[d].position+np.clip(0.4*self.states[d].velocity,-.25,.25) for d in self.ids}
            self.hold_since=now
            self.get_logger().warning(f'SAFETY HOLD engaged ({why}); replans used {self.auto_replans}/{self.max_auto_replans}')
            return True
        def hold_publish(self,now,why):
            msg=MultiDOFJointTrajectory();msg.header.frame_id='map'
            msg.header.stamp=to_stamp(now+self.lead);msg.joint_names=list(self.ids)
            pt=MultiDOFJointTrajectoryPoint()
            for d in self.ids:
                tr=Transform();tr.translation.x,tr.translation.y,tr.translation.z=map(float,self.hold_pos[d])
                tr.rotation.w=1.
                pt.transforms.append(tr);pt.velocities.append(Twist());pt.accelerations.append(Twist())
            msg.points.append(pt);self.refpub.publish(msg)
            self.publish_status('HOLD',{'reason':why,'hold_s':round(now-self.hold_since,2),
                'auto_replans':self.auto_replans,'planner_status':getattr(self.planner,'status',None)})
            self.last_status='HOLD'
        def hold_maybe_replan(self,now):
            # A finished show that is later disturbed only holds; it never silently restarts the mission.
            if self.was_complete or not (self.auto_replan and self.future is None and self.pending is None):return
            if self.auto_replans>=self.max_auto_replans or now-max(self.hold_since,self.last_replan_t)<self.hold_settle:return
            if not self.ready(now):return
            if max(float(np.linalg.norm(self.states[d].velocity)) for d in self.ids)>self.hold_max_speed:return
            self.auto_replans+=1;self.pending=self.task;self.last_replan_t=now
            self.get_logger().info(f'Holding steadily; automatic replan {self.auto_replans}/{self.max_auto_replans}')
        def hold_active(self,now,why):
            """True if a hold reference was published (caller must return)."""
            if self.hold_pos is None and not self.hold_enter(now,why):return False
            if self.hold_pos is None:return False
            self.hold_publish(now,why);self.hold_maybe_replan(now);return True

        def tick(self):
            now=self.now()
            if self.future is not None:
                if not self.future.done():
                    # Replanning takes seconds: once a mission exists, hold position meanwhile.
                    if self.planner is not None:self.hold_enter(now,'replanning')
                    if self.hold_pos is not None:self.hold_publish(now,'replanning while holding position');return
                    self.publish_status('PLANNING',{'reason':'A*/Hungarian worker active; no commands'});return
                try:
                    planned,result=self.future.result()
                    if result.status=='ACQUIRE':
                        # The model was planned from a stationary snapshot; reject any
                        # large drift during long planning before publishing refs.
                        is_ready=self.ready(now)
                        drift={d:float(np.linalg.norm(self.states[d].position-planned.states[d].position))
                               for d in self.ids if d in self.states}
                        if not is_ready or any(x>.12 for x in drift.values()):
                            self.planner=None;self.pending=None
                            self.get_logger().warning(f'Plan rejected: ready={is_ready} drift_m={drift}')
                            if self.hold_active(now,'plan rejected: states drifted/stale during planning'):return
                            self.publish_status('BLOCKED',{'reason':'States drifted/stale during planning',
                                'estimates_ready':is_ready,'max_drift_m':max(drift.values()) if drift else None})
                            return
                        self.planner=planned;self.hold_pos=None
                        self.get_logger().info('Planned '+str(result.info))
                    else:
                        self.planner=planned;self.get_logger().error(str(result.info))
                except Exception as ex:
                    self.planner=None;self.pending=None
                    if self.hold_active(now,'planning worker exception: '+str(ex)):return
                    self.publish_status('BLOCKED',{'reason':'Planning worker exception: '+str(ex)});return
                finally:self.future=None
            if self.pending is not None and self.future is None:
                if not self.ready(now):
                    if self.hold_pos is not None:self.hold_publish(now,'holding; waiting for fresh estimates');return
                    self.publish_status('WAITING_FOR_GCS',{'reason':'Need fresh flight-ready estimates'});return
                task=self.pending;self.pending=None;self.task=task
                snapshot={d:self.states[d] for d in self.ids}
                previous_hold=(self.planner.hold_xy.copy() if self.planner and
                    self.planner.status=='COMPLETE' and self.planner.hold_xy else None)
                self.future=self.pool.submit(make_plan,snapshot,self.ids,task,now,self.lead,previous_hold,{'acquisition_schedule':self.schedule})
                self.publish_status('PLANNING',{'reason':'Planning worker started'});return
            if self.planner is None:
                if self.hold_pos is not None:
                    self.hold_publish(now,'holding; no active plan');self.hold_maybe_replan(now);return
                self.publish_status('IDLE',{'reason':'No mission; send /swarm/request_line or request_circle'});return
            for d in self.ids:
                if d in self.states:self.planner.update(self.states[d])
            if self.planner.status=='WAVE' and self.wave_since is None:self.wave_since=now
            if self.planner.status=='WAVE' and self.auto_stop>0 and self.wave_since is not None and now-self.wave_since>self.auto_stop:
                self.planner.stop()
            try:out=self.planner.step(now)
            except (ValueError,RuntimeError) as ex:
                if self.hold_active(now,'planner exception: '+str(ex)):return
                self.publish_status('BLOCKED',{'reason':'Planner exception: '+str(ex)});return
            if out.status in ('BLOCKED','REPLAN_REQUIRED'):
                why=f'{out.status}: {out.info.get("reason",self.planner.reason if hasattr(self.planner,"reason") else "")}'
                if out.status!=self.last_status:self.get_logger().info('Planner state: '+why)
                if self.hold_active(now,why):return
            elif out.setpoints and out.status in ('ACQUIRE','WAVE','COMPLETE','RECOVERY'):
                self.hold_pos=None
                if out.status=='WAVE':self.auto_replans=0;self.was_complete=False
                if out.status=='COMPLETE':self.was_complete=True
            self.publish_status(out.status,{'info':out.info})
            if out.setpoints and out.status in ('ACQUIRE','WAVE','COMPLETE','RECOVERY'):
                self.publish_refs(out)
            if out.status=='RECOVERY' and out.info.get('replan_ready',False) and self.future is None:
                self.get_logger().info('Swarm safely settled in RECOVERY; triggering automatic replanning...')
                snapshot={d:self.states[d] for d in self.ids}
                self.future=self.pool.submit(make_plan,snapshot,self.ids,self.task,now,self.lead,None,{'acquisition_schedule':self.schedule})
            if out.status!=self.last_status:
                self.get_logger().info('Planner state: '+out.status+' '+str(out.info.get('reason','')))
            self.last_status=out.status
    rclpy.init();node=PlannerNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.pool.shutdown(wait=False,cancel_futures=True)
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
