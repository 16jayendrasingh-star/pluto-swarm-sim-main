"""Record ground truth vs planner reference for N seconds and print error stats per phase."""
import sys, time, json, numpy as np, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from trajectory_msgs.msg import MultiDOFJointTrajectory
from geometry_msgs.msg import Vector3Stamped

N = int(sys.argv[1]); SECS = float(sys.argv[2])
ids = [f'D{i+1}' for i in range(N)]


class R(Node):
    def __init__(self):
        super().__init__('rec')
        self.gt = {d: None for d in ids}; self.rpy = {d: None for d in ids}; self.ref = None; self.phase = 'NA'
        self.rows = []; self.t0 = time.time()
        for d in ids:
            self.create_subscription(Odometry, f'/swarm/{d}/ground_truth', lambda m, d=d: self.gt.__setitem__(d, np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])), 10)
            self.create_subscription(Vector3Stamped, f'/swarm/{d}/ground_truth_rpy', lambda m, d=d: self.rpy.__setitem__(d, np.degrees([m.vector.x, m.vector.y, m.vector.z])), 10)
        self.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory', self.on_ref, 10)
        self.create_subscription(String, '/swarm/formation_status', lambda m: setattr(self, 'phase', json.loads(m.data)['status']), 10)
        self.create_timer(0.05, self.tick)

    def on_ref(self, m):
        self.ref = {n: np.array([t.translation.x, t.translation.y, t.translation.z]) for n, t in zip(m.joint_names, m.points[0].transforms)}

    def tick(self):
        if self.ref is None or any(v is None for v in self.gt.values()): return
        e = {d: self.gt[d] - self.ref[d] for d in ids}
        err = max(np.linalg.norm(v) for v in e.values())
        tilt = max(np.hypot(*self.rpy[d][:2]) for d in ids if self.rpy[d] is not None) if all(self.rpy[d] is not None for d in ids) else 0
        sep = min(np.linalg.norm(self.gt[a] - self.gt[b]) for i, a in enumerate(ids) for b in ids[i + 1:])
        self.rows.append((time.time() - self.t0, self.phase, err, tilt, sep))


rclpy.init(); n = R(); end = time.time() + SECS
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
rows = n.rows
print('samples', len(rows))
last = None; seg = []
def flush():
    if seg:
        a = np.array([[s[2], s[3], s[4]] for s in seg])
        print('%-14s n=%4d  err max %.3f mean %.3f m | tilt max %.1f deg | min sep %.3f m' % (seg[0][1], len(seg), a[:, 0].max(), a[:, 0].mean(), a[:, 1].max(), a[:, 2].min()))
for r in rows:
    if r[1] != last: flush(); seg = []; last = r[1]
    seg.append(r)
flush()
