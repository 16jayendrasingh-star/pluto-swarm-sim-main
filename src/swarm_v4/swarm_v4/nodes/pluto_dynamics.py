"""Pluto 1.2 (Primus V5) 6-DoF rigid-body + motor + flight-controller model.

Pure numpy (no ROS, no PyBullet) so it can be unit-tested and reused by any viewer.

What comes from the supplied SDF (``models/pluto_1_2/model.sdf``, measured/CAD):
  * total mass (weighed, 54.0 g), full 3x3 inertia about the centre of mass,
  * rotor hub positions relative to the centre of mass,
  * collision box (ground-contact height, camera-marker height).

What is NOT in the SDF and is therefore an explicit, adjustable ASSUMPTION
(``MotorParams`` / ``FcParams``) until measured on a thrust stand / log:
  * thrust-to-weight ratio, rotor-speed limit, torque/thrust ratio, motor time constant,
  * drag coefficients, flight-controller angle/rate gains, gyro/attitude noise.

The flight controller emulator reproduces what an on-board angle-mode FC does with
an RC packet: angle P loop -> body-rate PID -> X-quad mixer -> rotor-speed command.
"""
import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np

G = 9.80665

# Values copied from the supplied SDF; used only if the file cannot be found.
_FALLBACK = dict(
    mass=0.0540,
    rotor_pos=np.array([[0.0454771, -0.0463099, 0.0110283],
                        [0.0454771, 0.0456233, 0.0110273],
                        [-0.0463944, 0.0456233, 0.0112438],
                        [-0.0463944, -0.0463099, 0.0102428]]),
    J=np.diag([6.43e-5, 6.61e-5, 1.2413e-4]),
    rotor_Jz=6.57e-8,
    box_size=np.array([0.164421, 0.163539, 0.0484287]),
    box_pose=np.array([-0.000727873, -0.000256825, 0.000993846]),
)


def find_model_sdf():
    """Locate pluto_1_2/model.sdf (installed share dir first, then source tree)."""
    cands = []
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.append(os.path.join(get_package_share_directory('swarm_v4'),
                                  'models', 'pluto_1_2', 'model.sdf'))
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))          # .../src/swarm_v4/swarm_v4/nodes
    cands.append(os.path.abspath(os.path.join(here, '..', '..', 'models', 'pluto_1_2', 'model.sdf')))
    for c in cands:
        if os.path.exists(c):
            return c
    return None


def _floats(txt):
    return np.array([float(t) for t in txt.split()], float)


def load_sdf_params(path=None):
    """Parse the SDF and return mass, COM-referenced inertia and rotor geometry."""
    path = path or find_model_sdf()
    if path is None or not os.path.exists(path):
        d = dict(_FALLBACK)
        d['source'] = 'embedded-fallback'
        d.update(_derive_geometry(d['box_size'], d['box_pose'], np.zeros(3)))
        return d
    root = ET.parse(path).getroot()
    links = {}
    for ln in root.iter('link'):
        name = ln.get('name')
        pose = _floats(ln.findtext('pose', '0 0 0 0 0 0'))
        inert = ln.find('inertial')
        if inert is None:
            continue
        ipose = _floats(inert.findtext('pose', '0 0 0 0 0 0'))
        if np.abs(pose[3:]).max() > 1e-9 or np.abs(ipose[3:]).max() > 1e-9:
            raise ValueError('SDF link rotations are not supported (all zero in Pluto 1.2)')
        m = float(inert.findtext('mass'))
        i = inert.find('inertia')
        ixx, iyy, izz = (float(i.findtext(k)) for k in ('ixx', 'iyy', 'izz'))
        ixy, ixz, iyz = (float(i.findtext(k, '0')) for k in ('ixy', 'ixz', 'iyz'))
        I = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        col = ln.find('collision')
        links[name] = dict(m=m, I=I, pose=pose[:3], com=pose[:3] + ipose[:3], col=col)
    M = sum(l['m'] for l in links.values())
    com = sum(l['m'] * l['com'] for l in links.values()) / M
    J = np.zeros((3, 3))
    for l in links.values():
        d = l['com'] - com
        J += l['I'] + l['m'] * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    rotor_names = sorted(n for n in links if n.startswith('rotor_'))
    rotor_pos = np.array([links[n]['pose'] - com for n in rotor_names])
    out = dict(mass=M, J=J, rotor_pos=rotor_pos,
               rotor_Jz=float(np.mean([links[n]['I'][2, 2] for n in rotor_names])),
               com_offset=com, source=path)
    col = links['base_link']['col']
    box_size = _floats(col.find('geometry/box/size').text)
    box_pose = _floats(col.findtext('pose', '0 0 0 0 0 0'))[:3]
    out['box_size'] = box_size
    out['box_pose'] = box_pose
    out.update(_derive_geometry(box_size, box_pose, com))
    return out


def _derive_geometry(box_size, box_pose, com):
    c = np.asarray(box_pose, float) - com
    return dict(ground_clearance_m=float(box_size[2] / 2 - c[2]),
                marker_height_m=float(c[2] + box_size[2] / 2))


@dataclass
class MotorParams:
    """Propulsion ASSUMPTIONS (not in the SDF) - replace with thrust-stand data."""
    twr: float = 2.0            # max total thrust / weight
    omega_max: float = 3000.0   # rad/s at 100 % command
    c_q: float = 0.012          # torque / thrust ratio per rotor, metres
    tau_motor_s: float = 0.030  # first-order rotor speed time constant
    drag_lin: float = 0.010     # N / (m/s)
    drag_quad: float = 0.012    # N / (m/s)^2
    rot_drag: float = 2e-6      # N m / (rad/s)
    spin: tuple = (1.0, -1.0, 1.0, -1.0)   # alternating prop directions, rotor_0..3
    thrust_scale: float = 1.0   # <1 simulates weak battery / mis-calibrated hover throttle


@dataclass
class FcParams:
    """Emulated on-board angle-mode flight controller (ASSUMED gains)."""
    rc_per_rad_roll: float = 350.0     # must match swarm_cascaded_controller RC mapping
    rc_per_rad_pitch: float = 350.0
    rc_per_radps_yaw: float = 100.0
    rc_per_mps2_thrust: float = 75.0
    hover_rc: float = 1500.0
    roll_sign: float = 1.0
    pitch_sign: float = 1.0
    yaw_sign: float = 1.0
    k_angle: float = 10.0              # 1/s, angle error -> rate setpoint
    rate_max: float = 6.0              # rad/s
    kp_rate: float = 35.0              # rad/s^2 per rad/s
    ki_rate: float = 25.0
    kd_rate: float = 0.25
    kp_yaw: float = 20.0
    ki_yaw: float = 10.0
    i_limit: float = 40.0              # rad/s^2
    gyro_sigma: float = 0.004          # rad/s
    att_sigma: float = 0.0035          # rad (~0.2 deg)
    d_lpf_hz: float = 60.0


def quat_to_R(q):
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((q.shape[0], 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z)
    R[:, 0, 1] = 2 * (x * y - z * w)
    R[:, 0, 2] = 2 * (x * z + y * w)
    R[:, 1, 0] = 2 * (x * y + z * w)
    R[:, 1, 1] = 1 - 2 * (x * x + z * z)
    R[:, 1, 2] = 2 * (y * z - x * w)
    R[:, 2, 0] = 2 * (x * z - y * w)
    R[:, 2, 1] = 2 * (y * z + x * w)
    R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def euler_zyx(R):
    """roll, pitch, yaw for R = Rz(yaw) Ry(pitch) Rx(roll)."""
    roll = np.arctan2(R[:, 2, 1], R[:, 2, 2])
    pitch = -np.arcsin(np.clip(R[:, 2, 0], -1.0, 1.0))
    yaw = np.arctan2(R[:, 1, 0], R[:, 0, 0])
    return roll, pitch, yaw


def quat_mul(a, b):
    aw, ax, ay, az = a.T
    bw, bx, by, bz = b.T
    return np.stack([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw], axis=1)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class PlutoSwarm:
    """Vectorised N-drone physics + FC. All arrays are shaped (N, ...)."""

    def __init__(self, n, init_pos, sdf=None, motor=None, fc=None, seed=0):
        self.n = n
        self.sdf = sdf or load_sdf_params()
        self.mp = motor or MotorParams()
        self.fp = fc or FcParams()
        self.rng = np.random.default_rng(seed)
        self.m = float(self.sdf['mass'])
        self.J = np.asarray(self.sdf['J'], float)
        self.Jinv = np.linalg.inv(self.J)
        self.rpos = np.asarray(self.sdf['rotor_pos'], float)
        self.Jr = float(self.sdf['rotor_Jz'])
        self.s = np.asarray(self.mp.spin, float)
        self.t_max = self.mp.twr * self.m * G / 4.0
        self.kT = self.t_max / self.mp.omega_max ** 2
        self.kQ = self.mp.c_q * self.kT
        self.ground_z = float(self.sdf['ground_clearance_m'])
        self.marker_h = float(self.sdf['marker_height_m'])
        # X-quad mixer: [T, tau_x, tau_y, tau_z] = A @ [T_0..T_3]
        A = np.empty((4, 4))
        A[0] = 1.0
        A[1] = self.rpos[:, 1]                    # tau_x = sum y_i T_i
        A[2] = -self.rpos[:, 0]                   # tau_y = -sum x_i T_i
        A[3] = -self.s * self.mp.c_q              # reaction torque of prop spin
        self.A_inv = np.linalg.inv(A)
        # state
        self.p = np.array(init_pos, float).copy()
        self.v = np.zeros((n, 3))
        self.q = np.tile(np.array([1.0, 0, 0, 0]), (n, 1))
        self.w = np.zeros((n, 3))
        hover_om = math.sqrt(self.m * G / 4.0 / self.kT)
        self.om = np.full((n, 4), hover_om)
        self.om_cmd = self.om.copy()
        self.i_term = np.zeros((n, 3))
        self.gyro_f = np.zeros((n, 3))
        self.gyro_prev = np.zeros((n, 3))
        self.d_f = np.zeros((n, 3))
        self.sat_frac = np.zeros(n)
        self.on_ground = np.zeros(n, bool)
        self.yaw_bias = self.rng.normal(0, 0.002, n)       # slow heading drift rate, rad/s

    def settle(self, seconds=4.0, dt=0.002):
        """Pre-flight trim: let the FC integrators absorb the airframe's static torque
        imbalance (rotor positions are not perfectly symmetric about the COM), then put the
        drone back at its start pose. Models drones that were already hovering stably."""
        p0, hover = self.p.copy(), np.tile([1500.0, 1500.0, 1500.0, self.fp.hover_rc], (self.n, 1))
        zero_wind = np.zeros((self.n, 3))
        for _ in range(int(seconds / dt)):
            self.step(hover, dt, zero_wind)
        self.p, self.v, self.w = p0, np.zeros((self.n, 3)), np.zeros((self.n, 3))
        self.q = np.tile(np.array([1.0, 0, 0, 0]), (self.n, 1))
        self.on_ground[:] = False

    # ------------------------------------------------------------------ FC
    def fc_step(self, rc, dt):
        """rc: (N,4) [roll, pitch, yaw, throttle] in us. Updates self.om_cmd."""
        f = self.fp
        R = quat_to_R(self.q)
        roll, pitch, _ = euler_zyx(R)
        roll = roll + self.rng.normal(0, f.att_sigma, self.n)
        pitch = pitch + self.rng.normal(0, f.att_sigma, self.n)
        gyro = self.w + self.rng.normal(0, f.gyro_sigma, (self.n, 3))

        roll_c = (rc[:, 0] - 1500.0) / (f.roll_sign * f.rc_per_rad_roll)
        pitch_c = (rc[:, 1] - 1500.0) / (f.pitch_sign * f.rc_per_rad_pitch)
        yawrate_c = (rc[:, 2] - 1500.0) / (f.yaw_sign * f.rc_per_radps_yaw)
        t_spec = G + (rc[:, 3] - f.hover_rc) / f.rc_per_mps2_thrust

        rate_sp = np.stack([f.k_angle * (roll_c - roll),
                            f.k_angle * (pitch_c - pitch),
                            yawrate_c], axis=1)
        rate_sp[:, :2] = np.clip(rate_sp[:, :2], -f.rate_max, f.rate_max)
        err = rate_sp - gyro
        a = dt / (dt + 1.0 / (2 * math.pi * f.d_lpf_hz))
        d_raw = (gyro - self.gyro_prev) / dt
        self.d_f += a * (d_raw - self.d_f)
        self.gyro_prev = gyro
        kp = np.array([f.kp_rate, f.kp_rate, f.kp_yaw])
        ki = np.array([f.ki_rate, f.ki_rate, f.ki_yaw])
        kd = np.array([f.kd_rate, f.kd_rate, 0.0])
        # anti-windup: freeze integral while mixer is saturated
        grow = (self.sat_frac < 0.999)[:, None]
        self.i_term = np.clip(self.i_term + grow * ki * err * dt, -f.i_limit, f.i_limit)
        alpha_cmd = kp * err + self.i_term - kd * self.d_f
        tau = (self.J @ alpha_cmd.T).T                       # N m
        thrust = np.clip(self.m * t_spec, 0.0, 4 * self.t_max)

        base = np.repeat((thrust / 4.0)[:, None], 4, axis=1)            # T/4 each
        d_all = (self.A_inv[:, 1:] @ tau.T).T                           # differential thrust
        d_yaw = (self.A_inv[:, 3:4] @ tau[:, 2:3].T).T
        d_rp = d_all - d_yaw
        k_rp1 = self._max_scale(base, d_rp)
        k_y = self._max_scale(base + d_rp * k_rp1[:, None], d_yaw)
        ti = base + d_rp * k_rp1[:, None] + d_yaw * k_y[:, None]
        self.sat_frac = 1.0 - np.minimum(k_rp1, k_y)
        ti = np.clip(ti, 0.0, self.t_max)
        self.om_cmd = np.minimum(np.sqrt(ti / self.kT), self.mp.omega_max)

    def _max_scale(self, base, delta):
        """Largest k in [0,1] with 0 <= base + k*delta <= t_max (per drone)."""
        with np.errstate(divide='ignore', invalid='ignore'):
            up = np.where(delta > 1e-12, (self.t_max - base) / delta, np.inf)
            dn = np.where(delta < -1e-12, (0.0 - base) / delta, np.inf)
        k = np.minimum(up, dn).min(axis=1)
        return np.clip(k, 0.0, 1.0)

    # ------------------------------------------------------------- physics
    def physics_step(self, dt, wind):
        mp = self.mp
        ap = 1.0 - math.exp(-dt / mp.tau_motor_s)
        om_old = self.om
        self.om = om_old + ap * (self.om_cmd - om_old)
        dom = (self.om - om_old) / dt
        thrust_i = self.kT * self.om ** 2 * mp.thrust_scale
        Q_i = self.kQ * self.om ** 2 * mp.thrust_scale
        R = quat_to_R(self.q)
        f_body = np.zeros((self.n, 3))
        f_body[:, 2] = thrust_i.sum(axis=1)
        v_rel = self.v - wind
        sp = np.linalg.norm(v_rel, axis=1, keepdims=True)
        drag = -(mp.drag_lin + mp.drag_quad * sp) * v_rel
        acc = np.einsum('nij,nj->ni', R, f_body) / self.m + drag / self.m
        acc[:, 2] -= G
        # torques (body)
        tau = np.zeros((self.n, 3))
        tau[:, 0] = (self.rpos[:, 1] * thrust_i).sum(axis=1)
        tau[:, 1] = -(self.rpos[:, 0] * thrust_i).sum(axis=1)
        tau[:, 2] = -(self.s * Q_i).sum(axis=1) - self.Jr * (self.s * dom).sum(axis=1)
        h_rot = np.zeros((self.n, 3))
        h_rot[:, 2] = self.Jr * (self.s * self.om).sum(axis=1)
        gyro_t = -np.cross(self.w, self.w @ self.J.T) - np.cross(self.w, h_rot)
        wdot = (tau + gyro_t - mp.rot_drag * self.w) @ self.Jinv.T
        # integrate (semi-implicit Euler is stable at 2 ms)
        self.v += acc * dt
        self.p += self.v * dt
        self.w += wdot * dt
        ang = self.w * dt
        n_ang = np.linalg.norm(ang, axis=1, keepdims=True)
        half = 0.5 * n_ang
        axis = np.where(n_ang > 1e-12, ang / np.maximum(n_ang, 1e-12), 0.0)
        dq = np.concatenate([np.cos(half), axis * np.sin(half)], axis=1)
        self.q = quat_mul(self.q, dq)
        self.q /= np.linalg.norm(self.q, axis=1, keepdims=True)
        self._ground(acc)

    def _ground(self, acc):
        low = self.p[:, 2] <= self.ground_z
        if not low.any():
            return
        self.p[low, 2] = self.ground_z
        landing = low & (self.v[:, 2] < 0.0)
        self.v[landing, 2] = 0.0
        resting = low & (acc[:, 2] <= 0.0)
        self.on_ground = resting
        if resting.any():
            self.v[resting, :2] *= 0.8
            self.w[resting] *= 0.5

    def step(self, rc, dt, wind):
        """Advance FC + physics by dt (FC and physics share the sub-step)."""
        self.fc_step(rc, dt)
        self.physics_step(dt, wind)

    # ------------------------------------------------------------- outputs
    def rotation(self):
        return quat_to_R(self.q)

    def rpy(self):
        return np.stack(euler_zyx(self.rotation()), axis=1)

    def marker_position(self):
        """World position of the camera marker on top of the airframe."""
        R = self.rotation()
        return self.p + R[:, :, 2] * self.marker_h
