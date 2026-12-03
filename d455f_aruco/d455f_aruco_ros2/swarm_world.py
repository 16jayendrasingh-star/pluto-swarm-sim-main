"""Geometry and calibration for a fixed, floor-mounted ArUco reference."""
from collections import deque
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class Pose:
    rotation: np.ndarray  # marker axes expressed in RGB optical coordinates
    translation: np.ndarray
    error: float
    jacobian: np.ndarray | None = None
    rotation_vector: np.ndarray | None = None

    def world(self, point):
        return self.rotation.T @ (point - self.translation)


def square_pose(corners, size, matrix, distortion, max_error=2.0, depth_hint=None,
                *, relative_error=0.0, with_jacobian=False):
    half = size / 2
    square = np.array([[-half, half, 0], [half, half, 0],
                       [half, -half, 0], [-half, -half, 0]])
    _, rotations, translations, _ = cv2.solvePnPGeneric(
        square, np.asarray(corners, dtype=np.float64), matrix, distortion,
        flags=cv2.SOLVEPNP_IPPE_SQUARE)
    def valid_poses(rotations, translations, error_limit):
        choices = []
        for rv, tv in zip(rotations, translations):
            r, t = cv2.Rodrigues(rv)[0], tv.ravel()
            if not np.isfinite(r).all() or not np.isfinite(t).all() or min((square @ r.T + t)[:, 2]) <= 0:
                continue
            projected, jacobian = cv2.projectPoints(square, rv, tv, matrix, distortion)
            projected = projected.reshape(4, 2)
            error = float(np.sqrt(np.mean(np.sum((projected-corners)**2, axis=1))))
            if error <= error_limit and np.dot(r[:, 2], t) < 0:
                score = error if depth_hint is None else error + abs(t[2]-depth_hint)*20
                choices.append((score, Pose(r, t, error,
                                            jacobian[:, :6].copy() if with_jacobian else None,
                                            rv.ravel().copy() if with_jacobian else None)))
        return [pose for _, pose in sorted(choices, key=lambda item: item[0])]

    poses = valid_poses(rotations, translations, max_error)
    if poses:
        return poses
    # IPPE can degenerate at exact fronto-parallel symmetry. An iterative
    # fit also minimizes the pixel residual when a print has a slight bend.
    ok, rv, tv = cv2.solvePnP(square, np.asarray(corners, dtype=np.float64),
                             matrix, distortion, flags=cv2.SOLVEPNP_ITERATIVE)
    mean_side = np.mean(np.linalg.norm(corners-np.roll(corners,1,axis=0),axis=1))
    error_limit = max(max_error, min(2*max_error, relative_error*mean_side))
    return valid_poses([rv], [tv], error_limit) if ok else []


def floor_fit(points, pose, tolerance, minimum, rng):
    """RANSAC near the surveyed marker plane, then least-squares refinement."""
    normal = pose.rotation[:, 2]
    distance = (points-pose.translation) @ normal
    nearby = points[np.abs(distance) < max(.10, tolerance*4)]
    if len(nearby) < minimum:
        return None
    best = np.zeros(len(nearby), dtype=bool)
    for _ in range(24):
        a,b,c = nearby[rng.choice(len(nearby), 3, replace=False)]
        n = np.cross(b-a, c-a)
        length = np.linalg.norm(n)
        if length < 1e-6:
            continue
        n /= length
        if abs(n @ normal) < math.cos(math.radians(8)):
            continue
        mask = np.abs((nearby-a) @ n) <= tolerance
        if np.count_nonzero(mask) > np.count_nonzero(best):
            best = mask
    if np.count_nonzero(best) < minimum:
        return None
    support = nearby[best]
    center = support.mean(axis=0)
    _, singular, vh = np.linalg.svd(support-center, full_matrices=False)
    if singular[1] / np.sqrt(len(support)) < .10:
        return None  # require support over a surface, not a narrow stripe
    n = vh[-1]
    if n @ normal < 0:
        n = -n
    rms = float(np.sqrt(np.mean(((support-center) @ n)**2)))
    marker_gap = abs(float((pose.translation-center) @ n))
    angle = math.degrees(math.acos(np.clip(n @ normal, -1, 1)))
    if rms > tolerance or marker_gap > tolerance*2 or angle > 4:
        return None
    return dict(normal=n.tolist(), height_m=float(-center @ n), rms_m=rms,
                inliers=len(support), valid_samples=len(points), marker_gap_m=marker_gap,
                angle_deg=angle)


def pose_difference(a, b):
    angle = math.degrees(math.acos(np.clip((np.trace(a.rotation.T @ b.rotation)-1)/2, -1, 1)))
    return angle, float(np.linalg.norm(a.world(np.zeros(3))-b.world(np.zeros(3))))


class WorldLock:
    """Keep the reference coordinate system fixed while re-estimating camera pose."""
    def __init__(self, args):
        self.cfg = args
        self.samples = deque(maxlen=max(120, args.min_samples*3, math.ceil(args.sample_history*30)))
        self.anchor = None
        self.recovery = deque(maxlen=max(120, args.min_samples*3, math.ceil(args.sample_history*30)))
        self.state = 'CALIBRATING'
        self.reason = 'awaiting floor and reference'
        self.evidence = {}

    def update(self, now, candidate):
        if candidate is None:
            self.recovery.clear()
            self.state = 'TEMPORARY_REFERENCE_LOSS' if self.anchor else 'CALIBRATING'
            self.reason = 'no agreeing floor and fixed reference'
            return None
        cfg = self.cfg
        if self.anchor is None:
            while self.samples and now-self.samples[0][0] > cfg.sample_history:
                self.samples.popleft()
            self.samples.append((now, candidate))
            # Find a stable consensus without deleting samples on a brief shake.
            poses = list(self.samples)
            centers = np.array([p.world(np.zeros(3)) for _,p in poses])
            rotations = np.array([p.rotation.ravel() for _,p in poses])
            center = np.median(centers, axis=0)
            scores = np.linalg.norm(centers-center, axis=1) + np.linalg.norm(
                rotations-np.median(rotations, axis=0), axis=1)
            median = poses[int(np.argmin(scores))][1]
            good = []
            for stamp,p in poses:
                angle, move = pose_difference(median,p)
                if angle <= min(2., cfg.calibration_vibration_tolerance_deg) and move <= cfg.pose_shift:
                    good.append(stamp)
            angle, move = pose_difference(median,candidate)
            self.evidence = dict(samples=len(poses), consensus=len(good), angle_deg=angle,
                                 displacement_m=move, stable_span_s=good[-1]-good[0] if good else 0)
            self.reason = 'accumulating consensus'
            if (len(good) < cfg.min_samples or good[-1]-good[0] < cfg.stable_window
                    or not good or good[-1] != now or len(good)/len(poses) < .6):
                return None
            self.anchor = median
            self.state, self.reason = 'CALIBRATION_LOCKED', 'initial floor/reference consensus'
            return candidate
        angle, move = pose_difference(self.anchor, candidate)
        self.evidence = dict(angle_deg=angle, displacement_m=move)
        if angle <= cfg.calibration_vibration_tolerance_deg and move <= cfg.pose_shift:
            self.recovery.clear()
            self.state, self.reason = 'TRACKING', 'fresh agreeing floor/reference'
            return candidate
        if self.recovery:
            a, d = pose_difference(self.recovery[0][1], candidate)
            if a > 2 or d > cfg.pose_shift:
                self.recovery.clear()
        self.recovery.append((now,candidate))
        self.state, self.reason = 'RELOCALIZING', 'pose departure from last lock'
        self.evidence['duration_s'] = now-self.recovery[0][0]
        if len(self.recovery) >= cfg.min_samples and self.evidence['duration_s'] >= cfg.relocalize_seconds:
            self.anchor = candidate
            self.recovery.clear()
            self.state, self.reason = 'CALIBRATION_LOCKED', 'sustained pose confirmed against fixed reference'
            return candidate
        return None


def observation_state(now, measurement, observed, last_measurement, horizon, speed_limit):
    if observed is None or now-observed > horizon:
        return 'LOST' if measurement is None else 'DETECTED'
    # Gate observed displacement so both outputs accept the same samples.
    if (measurement is not None
            and np.linalg.norm(measurement-last_measurement) <= speed_limit*(now-observed)+.12):
        return 'TRACKED'
    return 'PREDICTED'


class RawTrack:
    """Expose accepted observations and finite-difference velocity."""
    def __init__(self):
        self.observed = self.last_measurement = None

    def step(self, now, measurement, sigma, horizon, speed_limit):
        state = observation_state(now,measurement,self.observed,self.last_measurement,horizon,speed_limit)
        if state not in ('DETECTED','TRACKED'):
            return state, None, None, None
        velocity = None
        if state == 'TRACKED' and now > self.observed:
            velocity = (measurement-self.last_measurement)/(now-self.observed)
        self.observed = now
        self.last_measurement = measurement.copy()
        return state, measurement, velocity, sigma


class MotionTrack:
    """Constant-velocity Kalman estimate with time-limited predictions."""
    def __init__(self, dimensions=3, *, acceleration_std=8., innovation_gate=None):
        self.dimensions = dimensions
        self.axes = np.eye(dimensions)
        self.acceleration_variance = acceleration_std**2
        self.innovation_gate = innovation_gate
        self.innovation_sq = None
        self.rejection = None
        self.x = self.p = self.time = self.observed = None
        self.last_measurement = None

    def step(self, now, measurement, sigma, horizon, speed_limit):
        n = self.dimensions
        self.innovation_sq = self.rejection = None
        status = observation_state(now,measurement,self.observed,self.last_measurement,horizon,speed_limit)
        if status == 'LOST':
            self.x = self.p = self.time = None
            return status, None, None, None
        if status == 'DETECTED':
            self.x = np.r_[measurement, np.zeros(n)]
            self.p = np.eye(2*n)*4.
            self.p[:n,:n] = self.axes*sigma**2 if np.isscalar(sigma) else sigma
            self.time = self.observed = now
            self.last_measurement = np.copy(measurement)
            return status, self.x[:n], None, float(np.sqrt(max(np.diag(self.p)[:n])))
        dt = max(0., now-self.time)
        f = np.eye(2*n)
        f[:n,n:] = self.axes*dt
        g = np.vstack((self.axes*dt**2/2, self.axes*dt))
        self.x = f @ self.x
        self.p = f @ self.p @ f.T + g @ g.T * self.acceleration_variance
        self.time = now
        if status == 'TRACKED':
            delta = measurement-self.x[:n]
            measurement_covariance = self.axes*sigma**2 if np.isscalar(sigma) else sigma
            s = self.p[:n,:n] + measurement_covariance
            if self.innovation_gate is not None:
                self.innovation_sq = float(delta @ np.linalg.solve(s, delta))
            if self.innovation_sq is not None and self.innovation_sq > self.innovation_gate:
                status, self.rejection = 'PREDICTED', 'innovation gate rejected observation'
            else:
                k = np.linalg.solve(s, self.p[:n,:].copy()).T
                self.x += k @ delta
                # Joseph form keeps the reported covariance symmetric and positive.
                a = np.eye(2*n)
                a[:,:n] -= k
                self.p = a @ self.p @ a.T + k @ measurement_covariance @ k.T
                self.p = (self.p+self.p.T)/2
                self.observed = now
                self.last_measurement = np.copy(measurement)
        elif measurement is not None:
            self.rejection = 'motion gate rejected observation'
        return status, self.x[:n].copy(), self.x[n:].copy(), float(np.sqrt(max(np.diag(self.p)[:n])))


def plane_pose(normal, height):
    """Floor origin is the perpendicular projection of the camera onto the plane."""
    up = np.asarray(normal, dtype=float)
    up /= np.linalg.norm(up)
    right = np.array([1., 0., 0.])
    right -= (right @ up)*up
    right /= np.linalg.norm(right)
    return Pose(np.column_stack((right, np.cross(up,right), up)), -height*up, 0.)


def floor_depth_tolerance(height, args):
    # Stereo distance error grows as disparity shrinks. Keep the near-range
    # tolerance and allow a wider band for long-range floor samples.
    return args.plane_residual * min(4., max(1., (height/3.)**2))


def automatic_floor(points, args, rng, anchor=None):
    """Fit a broad dominant surface facing an overhead camera."""
    points = np.asarray(points)
    if len(points) < args.min_floor_points:
        return None, None
    if anchor is not None:
        # A sheet held in front of the camera can outvote the actual floor.
        residual = (points-anchor.translation) @ anchor.rotation[:, 2]
        height = -anchor.translation @ anchor.rotation[:, 2]
        agreeing = points[np.abs(residual) < floor_depth_tolerance(height,args)]
        if len(agreeing) >= args.min_floor_points:
            pose, fit = fit_floor_surface(agreeing,len(points),args,'saved_floor_depth')
            if pose is not None:
                return pose, fit
    hint = getattr(args,'floor_height_hint',None) if anchor is None else None
    best = np.zeros(len(points), dtype=bool)
    for _ in range(64):
        a,b,c = points[rng.choice(len(points),3,replace=False)]
        normal = np.cross(b-a,c-a)
        length = np.linalg.norm(normal)
        if length < 1e-6:
            continue
        normal /= length
        if normal[2] > 0:
            normal = -normal
        height = -float(normal @ a)
        if normal[2] > -.7 or not args.min_height <= height <= args.max_height:
            continue
        if hint is not None and abs(height-hint) > max(.3,.15*hint):
            continue
        mask = np.abs(np.einsum('ij,j->i',points,normal)+height) < floor_depth_tolerance(height,args)
        if mask.sum() > best.sum():
            best = mask
    count = int(best.sum())
    fraction = .22 if hint is not None else .45
    if count < max(args.min_floor_points, len(points)*fraction):
        return None, None
    surface = points[best]
    if hint is not None:
        # Require measured support on several sides of the optical axis.
        quadrants = 2*(surface[:,0]>0).astype(int) + (surface[:,1]>0)
        if np.count_nonzero(np.bincount(quadrants,minlength=4) >= max(6,.05*count)) < 3:
            return None, None
    return fit_floor_surface(surface,len(points),args,'dominant_depth_plane')


def fit_floor_surface(surface, total, args, source):
    count = len(surface)
    center = surface.mean(axis=0)
    _,singular,vh = np.linalg.svd(surface-center,full_matrices=False)
    span = float(singular[1]/np.sqrt(count))
    if span < .12:
        return None, None
    normal = vh[-1]
    if normal[2] > 0:
        normal = -normal
    height = -float(normal @ center)
    rms = float(np.sqrt(np.mean((surface @ normal+height)**2)))
    if (normal[2] > -.7 or not args.min_height <= height <= args.max_height
            or rms > floor_depth_tolerance(height,args)):
        return None, None
    fit = dict(normal=normal.tolist(),height_m=height,rms_m=rms,inliers=count,
               valid_samples=total,span_m=span,source=source)
    return plane_pose(normal,height),fit


class FloorCalibration:
    """One startup floor lock for a fixed mount. In-plane displacement is unobservable."""
    def __init__(self,args):
        from copy import copy
        cfg = copy(args)
        cfg.stable_window = args.calibration_seconds
        cfg.sample_history = max(args.sample_history,args.calibration_seconds*2)
        self.cfg = cfg
        self.consensus = WorldLock(cfg)
        self.anchor = None
        self.saved_floor = None
        self.state = 'CALIBRATING'
        self.reason = 'Point at bare floor; collecting depth'
        self.evidence = {}
        self.changed_since = None
        self.changed_pose = None
        self.last_floor_agreed = False
        self.invalidated = False

    def update(self,now,candidate,fit,*,synchronized=True):
        if self.invalidated:
            self.state = 'CALIBRATION_INVALID'
            self.reason = 'Mount moved; restart to establish a new floor frame'
            return None
        if not synchronized:
            self.changed_since = None
            self.state = 'DEPTH_UNSYNC'
            self.reason = 'Waiting for synchronized RGB/depth frames'
            return None
        if self.anchor is None:
            result = self.consensus.update(now,candidate)
            self.state,self.reason,self.evidence = self.consensus.state,self.consensus.reason,self.consensus.evidence
            span = self.evidence.get('stable_span_s',0)
            self.reason = f"Floor calibration {min(span,self.cfg.calibration_seconds):.1f}/{self.cfg.calibration_seconds:g}s"
            if candidate is None:
                self.reason += ' | insufficient broad floor depth'
            if result is None:
                return None
            # Average the agreeing plane normals and robustly estimate distance.
            anchor = self.consensus.anchor
            normals,heights = [],[]
            for _,p in self.consensus.samples:
                angle,move = pose_difference(anchor,p)
                if angle <= 2 and move <= self.cfg.pose_shift:
                    normals.append(p.rotation[:,2])
                    heights.append(-p.rotation[:,2] @ p.translation)
            normal = np.mean(normals,axis=0)
            height = float(np.median(heights))
            self.anchor = plane_pose(normal,height)
            self.saved_floor = dict(fit,normal=self.anchor.rotation[:,2].tolist(),height_m=height)
            self.last_floor_agreed = True
            self.state = 'CALIBRATION_LOCKED'
            self.reason = 'Floor saved | fixed ceiling mount assumed'
            return self.anchor
        if candidate is None:
            self.changed_since = None
            if self.last_floor_agreed:
                self.state = 'FLOOR_OCCLUDED'
                self.reason = 'Floor obscured | using saved floor on fixed mount'
                return self.anchor
            self.state = 'UNCERTAIN'
            self.reason = 'Floor changed | waiting for floor to reappear'
            return None
        cosine = candidate.rotation[:,2] @ self.anchor.rotation[:,2]
        angle = math.degrees(math.acos(np.clip(cosine,-1,1)))
        height_delta = abs(fit['height_m']-self.saved_floor['height_m'])
        # A noisy or partially visible surface gives a less precise angle.
        rms = max(fit['rms_m'],self.saved_floor['rms_m'])
        span = fit.get('span_m')
        angle_noise = min(2.5,math.degrees(math.atan2(2*rms,span))) if span else 0.
        angle_limit = self.cfg.floor_motion_deg + angle_noise
        height_limit = max(self.cfg.floor_motion_m,2*rms)
        self.evidence = dict(angle_deg=angle,height_delta_m=height_delta,
                             angle_limit_deg=angle_limit,height_limit_m=height_limit)
        if angle > angle_limit or height_delta > height_limit:
            self.last_floor_agreed = False
            if self.changed_since is not None:
                change_angle, change_distance = pose_difference(self.changed_pose,candidate)
                if change_angle > angle_limit or change_distance > height_limit:
                    self.changed_since = None
            if self.changed_since is None:
                self.changed_since = now
                self.changed_pose = candidate
            self.state = 'UNCERTAIN'
            self.reason = 'Floor changed; checking camera motion'
            if now-self.changed_since >= self.cfg.relocalize_seconds:
                self.invalidated = True
                self.state = 'CALIBRATION_INVALID'
                self.reason = 'Persistent floor change; restart after fixing mount'
            return None
        self.changed_since = None
        self.last_floor_agreed = True
        self.state = 'TRACKING'
        self.reason = 'Floor saved | fixed ceiling mount assumed'
        return self.anchor
