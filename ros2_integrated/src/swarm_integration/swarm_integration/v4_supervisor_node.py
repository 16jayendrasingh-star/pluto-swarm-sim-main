#!/usr/bin/env python3
"""v4 independent graded fault supervisor as a ROS 2 reference gate.

Wraps swarm_cascaded_controller.supervisor.FaultSupervisor unchanged:
  CONTINUE -> HOLD -> LAND (latched) per swarm, NOMINAL/HOLD/LAND/DISARMED per drone; DISARM only after touchdown,
  or for ONE drone with extreme tilt (>= 60 deg) / flyaway beyond the geofence kill margin.

  executive --/swarm/mission_trajectory--> [supervisor] --/swarm/desired_trajectory--> controller
  executive --/swarm/mission_status (phase)-->           --/swarm/formation_status {status: controller phase}-->
  executive --/swarm/supervisor_request (hold/land/release)-->
                                                          --/swarm/arm_cmd (disarm)--> plant
                                                          --/swarm/supervisor_status--> executive, logs

Inputs are estimates, detection receive times, controller diagnostics and attitude/link telemetry -- never truth.
Also implements the executive's controller-block escalation: 25 consecutive BLOCKED ticks in flight -> HOLD,
100 -> LAND (swarm_mission/executive.py).
"""
import json
import time

import numpy as np

from swarm_cascaded_controller.supervisor import FaultSupervisor, SupervisorConfig, SupervisorInput
from .v4_common import EstimateCache, make_traj_msg, read_traj_msg, json_msg

GATED_PHASES = ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND')


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from trajectory_msgs.msg import MultiDOFJointTrajectory

    rclpy.init(args=args)

    class V4SupervisorNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_supervisor')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('rate_hz', 50.0), ('command_delay_s', 0.03),
                         ('max_mission_ref_age_s', 0.08), ('block_hold_ticks', 25), ('block_land_ticks', 100)]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            self.lead = float(g('command_delay_s'))
            self.max_ref_age = float(g('max_mission_ref_age_s'))
            self.block_hold, self.block_land = int(g('block_hold_ticks')), int(g('block_land_ticks'))
            self.sup = FaultSupervisor(self.ids, SupervisorConfig())
            self.est = EstimateCache(self.ids)
            self.last_det = {d: None for d in self.ids}
            self.att, self.link, self.armed = {}, {}, {}
            self.phase = 'IDLE'
            self.mission_refs = None     # (recv_t, stamp, {id: (p,v,a)})
            self.ctl_diag = None
            self.blocked = 0
            self.last_ctl_status = None
            self.disarm_sent = set()
            self.faults_out = []
            self.tick_ms = []
            for d in self.ids:
                self.create_subscription(Odometry, f'/swarm/{d}/estimated_state',
                                         lambda m, d=d: self.est.on_odom(d, m, self.now()), 10)
                self.create_subscription(String, f'/swarm/{d}/estimator_health', lambda m, d=d: self.est.on_health(d, m), 10)
                self.create_subscription(String, f'/swarm/{d}/telemetry', lambda m, d=d: self.on_tel(d, m), 10)
            self.create_subscription(String, '/swarm/perception/detections', self.on_det, 20)
            self.create_subscription(String, '/swarm/control_status', self.on_ctl, 10)
            self.create_subscription(String, '/swarm/mission_status', self.on_mission, 10)
            self.create_subscription(String, '/swarm/supervisor_request', self.on_request, 10)
            self.create_subscription(MultiDOFJointTrajectory, '/swarm/mission_trajectory', self.on_mission_traj, 10)
            self.ref_pub = self.create_publisher(MultiDOFJointTrajectory, '/swarm/desired_trajectory', 10)
            self.form_pub = self.create_publisher(String, '/swarm/formation_status', 10)
            self.status_pub = self.create_publisher(String, '/swarm/supervisor_status', 10)
            self.arm_pub = self.create_publisher(String, '/swarm/arm_cmd', 10)
            self.create_timer(1.0 / float(g('rate_hz')), self.tick)
            self.get_logger().info('FaultSupervisor gate active (CONTINUE -> HOLD -> LAND; DISARM only after touchdown '
                                   'or single-drone extreme tilt / flyaway)')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        # ------------------------------------------------------------------ inputs
        def on_det(self, m):
            t = self.now()
            try:
                for x in json.loads(m.data).get('detections', []):
                    if x.get('drone_id') in self.last_det:
                        self.last_det[x['drone_id']] = t
            except (ValueError, AttributeError):
                pass

        def on_tel(self, d, m):
            try:
                x = json.loads(m.data)
            except ValueError:
                return
            self.att[d] = (float(x['roll']), float(x['pitch']))
            self.link[d] = bool(x.get('link_ok', True))
            self.armed[d] = bool(x.get('armed', False))

        def on_ctl(self, m):
            try:
                x = json.loads(m.data)
            except ValueError:
                return
            st = x.get('status')
            if st == 'SAFE_CANDIDATE':
                self.ctl_diag = x.get('diagnostics') or None
                self.blocked = 0
            else:
                self.ctl_diag = None
                if x.get('mission') in GATED_PHASES:
                    self.blocked += 1
            self.last_ctl_status = (st, x.get('reason', ''))

        def on_mission(self, m):
            """The executive states which phase its references belong to (e.g. SETTLE-hover while planning)."""
            try:
                x = json.loads(m.data)
                self.phase = str(x.get('controller_phase') or x.get('phase', 'IDLE'))
            except ValueError:
                pass

        def on_mission_traj(self, m):
            r = read_traj_msg(m)
            if r is not None and set(r[1]) == set(self.ids):
                self.mission_refs = (self.now(), r[0], r[1])

        def on_request(self, m):
            try:
                x = json.loads(m.data)
            except ValueError:
                return
            fused = self.est.all()
            if fused is None:
                self.get_logger().error(f'supervisor request {x} ignored: no estimates yet')
                return
            t = self.now()
            cmd = x.get('cmd')
            if cmd == 'hold':
                self.sup.request_hold(t, fused, x.get('reason', ''))
            elif cmd == 'land':
                self.sup.request_land(t, fused, x.get('reason', ''), drones=x.get('drones'))
            elif cmd == 'release':
                self.sup.release_hold()
            self.get_logger().info(f'executive request: {cmd} ({x.get("reason", "")}) -> swarm_mode={self.sup.swarm_mode}')

        # ------------------------------------------------------------------ main tick
        def tick(self):
            w0 = time.perf_counter()
            now = self.now()
            fused = self.est.all()
            if fused is None:
                self.form_pub.publish(json_msg({'status': 'WAITING_FOR_GCS', 'stamp': now, 'source': 'v4_supervisor'}))
                self.status_pub.publish(json_msg({'stamp': now, 'swarm_mode': self.sup.swarm_mode,
                                                  'drone_mode': dict(self.sup.mode), 'waiting_for_estimates': True,
                                                  'resume_ok': False, 'disarmed': sorted(self.sup.disarmed),
                                                  'faults': [], 'stats': self.sup.stats}))
                return
            # controller-block escalation (executive.py: 25 -> HOLD, 100 -> LAND)
            if self.blocked == self.block_hold and self.sup.swarm_mode == 'CONTINUE' and self.phase in GATED_PHASES:
                self.sup.request_hold(now, fused, f'CONTROLLER_BLOCKED {self.last_ctl_status}')
            if self.blocked == self.block_land and self.sup.swarm_mode != 'LAND' and self.phase in GATED_PHASES:
                self.sup.request_land(now, fused, f'CONTROLLER_BLOCKED_PERSISTS {self.last_ctl_status}')
            dec = self.sup.update(SupervisorInput(now, self.phase, fused, self.last_det, self.ctl_diag,
                                                  self.att or None, self.link or None, self.armed or None))
            for r in dec.new_faults:
                self.faults_out.append([round(r.t, 3), r.drone, r.kind, r.severity, r.detail])
                txt = f'{r.severity} {r.kind} {r.drone or "swarm"}: {r.detail}'
                if r.severity in ('INFO', 'WARN'):      # rclpy: one call site must keep one severity
                    self.get_logger().info(txt)
                else:
                    self.get_logger().warning(txt)
            new_disarm = {d for d in dec.disarm if d not in self.disarm_sent}
            if new_disarm:
                self.disarm_sent |= new_disarm
                self.arm_pub.publish(json_msg({'drones': {d: False for d in new_disarm}, 'source': 'supervisor',
                                               'reason': ','.join(f'{d}:{dec.drone_mode[d]}' for d in new_disarm)}))
            t_exec = now + self.lead
            refs = None
            ctl_phase = self.phase
            mr = self.mission_refs
            fresh = mr is not None and now - mr[0] <= self.max_ref_age
            if dec.swarm_mode != 'CONTINUE':
                refs = {}
                for d in self.ids:
                    if d in dec.overrides:
                        refs[d] = dec.overrides[d]
                    else:
                        refs[d] = (fused[d].position.copy(), np.zeros(3), np.zeros(3))
                ctl_phase = dec.controller_phase
                stamp = t_exec
            elif fresh and self.phase in GATED_PHASES:
                refs = dict(mr[2])
                stamp = mr[1]
                # A fresh stationary target has no trajectory phase to preserve.
                # Give it the current execution time; never retimestamp moving paths.
                if all(np.allclose(v, 0., atol=1e-12) and np.allclose(a, 0., atol=1e-12)
                       for _, v, a in refs.values()):
                    stamp = t_exec
                for d, o in dec.overrides.items():
                    refs[d] = o
            if refs is not None:
                self.ref_pub.publish(make_traj_msg(self.ids, refs, stamp))
                self.form_pub.publish(json_msg({'status': ctl_phase, 'mission_phase': self.phase, 'stamp': now,
                                                'swarm_mode': dec.swarm_mode, 'source': 'v4_supervisor'}))
            else:
                # nothing to fly (ground / calibration / planning without hover refs): controller stays inactive
                self.form_pub.publish(json_msg({'status': 'IDLE' if self.phase in GATED_PHASES else self.phase,
                                                'mission_phase': self.phase, 'stamp': now,
                                                'swarm_mode': dec.swarm_mode, 'source': 'v4_supervisor'}))
            self.tick_ms.append((time.perf_counter() - w0) * 1e3)
            del self.tick_ms[:-200]
            self.status_pub.publish(json_msg({
                'stamp': now, 'swarm_mode': dec.swarm_mode, 'drone_mode': dec.drone_mode,
                'controller_phase': ctl_phase, 'resume_ok': bool(dec.resume_ok), 'disarmed': sorted(dec.disarm),
                'landed': sorted(self.sup.landed),
                'faults': [[round(f.t, 3), f.drone, f.kind, f.severity, f.detail] for f in self.sup.faults],
                'stats': self.sup.stats,
                'controller_blocked_ticks': self.blocked, 'mission_refs_fresh': bool(fresh),
                'tick_ms_mean': round(float(np.mean(self.tick_ms)), 2)}))

    node = V4SupervisorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        # Humble may fail to convert an in-flight message during SIGINT teardown.
        if rclpy.ok() or 'Unable to convert call argument to Python object' not in str(exc):
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
