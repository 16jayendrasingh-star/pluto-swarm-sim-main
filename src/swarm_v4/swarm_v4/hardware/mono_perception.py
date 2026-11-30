"""Marker perception from ONE RGB camera (no depth image): ArUco -> world position and yaw of each drone.

Detection and marker pose follow the validated D455f tracker (see hardware/aruco_detection.py for the port):

  detect     long-range ArUco parameters with sub-pixel corners; motion-guided crops around each marker's last
             corners (crop detection first, deskew + re-decode as its fallback) with a full-frame pass every
             `full_every` frames and an immediate full-frame fallback; a contrast-enhanced (CLAHE), lens-corrected,
             upscaled recovery pass for expected IDs that are still missing (backed off to every
             `recovery_backoff_s` while it finds nothing, because at 1080p it costs ~150-200 ms)
  pose       corners -> ideal pixels with the lens model, then IPPE_SQUARE; every branch must have all corners in
             front of the camera, face the camera and reproject within max_reproj_px (RMS corner distance). If IPPE
             degenerates (a fronto-parallel marker straight below the camera), an iterative fit is used instead
  branches   a small square has two mirror pose branches. As in the reference: branches within `ambiguity_px` of
             the best reprojection compete. The reference breaks the tie with stereo depth; this camera has none,
             so the level-flight prior takes that slot (keep branches no more than 8 deg more tilted than the most
             level one, if that one is within max_tilt_deg). Then: near-identical rotations (< 10 deg) -> best
             reprojection; else continuity with the last resolved world attitude (<= 0.2 s old); else AMBIGUOUS:
             the position is still published if every branch centre agrees within `ambiguity_position_m`, and the
             yaw only if every branch yaw agrees within YAW_AGREEMENT_DEG (sigma widened by the spread);
             otherwise yaw = None (withheld, never guessed)

  position   camera-frame centre -> world with the camera pose, minus the marker's height above the airframe centre
  sigma      range from marker size is the weak axis:  sigma_Z = Z^2 / (f * side) * pixel_sigma
             (a 6 cm marker 2.7 m away at f = 1400 px: about 4 cm). The estimator also fuses each drone's own
             barometer for height, so the camera's z only has to anchor the baro bias.
             sigma_xy = pixel noise + (off-axis ray slope * sigma_Z) + camera calibration error
             A pose accepted by the relaxed iterative limit has its sigma scaled by error / max_reproj_px.
  yaw        direction of the marker's TOP edge in the world frame + the drone's marker_yaw_offset_deg
             (convention: the marker's top edge faces the drone's nose)

Rejected (and counted) instead of guessed: unknown ids, an id seen twice in one frame, markers that are too small,
without a valid pose, outside the camera range, ambiguous in position, too tilted, or outside the arena volume.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from swarm_v4.hardware import aruco_detection as AD
from swarm_v4.state_layer.rgbd_perception import EstimatedCamera, PerceptionStats

ADAPTIVE_WINDOW_MAX = 43        # reference long-range uses 53; see aruco_detection.detector_for
LEVEL_MARGIN_DEG = 8.0          # a branch this much more tilted than the most level one is the mirror solution
SIMILAR_ROTATION_DEG = 10.0     # reference: competing branches closer than this are the same attitude
CONTINUITY_BASE_DEG = 12.0      # reference: allowed attitude change = base + rate * age
CONTINUITY_MARGIN_DEG = 8.0     # reference: the runner-up must be at least this much further from the prior
YAW_AGREEMENT_DEG = 5.0         # unresolved branches whose yaws agree this well still give a yaw


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class MonoMeasurement:
    drone_id: str
    marker_id: int
    t_capture: float
    t_arrival: float
    position: np.ndarray       # airframe centre, world frame [m]
    sigma: np.ndarray          # 1-sigma x, y, z [m]
    quality: float
    yaw: float | None          # nose direction in the world frame [rad]; None = pose branch ambiguous
    yaw_sigma: float | None
    side_px: float
    reproj_px: float
    tilt_deg: float
    marker_uv: np.ndarray
    corners_px: np.ndarray
    pose_quality: str = 'single'

    def as_detection(self) -> dict:
        """The /swarm/perception/detections entry (same keys as the RGB-D pipeline, plus yaw)."""
        return {'drone_id': self.drone_id, 'marker_id': int(self.marker_id),
                'position': [float(v) for v in self.position], 'sigma': [float(v) for v in self.sigma],
                'quality': float(self.quality), 'n_depth_px': 0,
                'yaw': None if self.yaw is None else float(self.yaw),
                'yaw_sigma': None if self.yaw_sigma is None else float(self.yaw_sigma),
                'side_px': round(float(self.side_px), 1),
                'reproj_px': round(float(self.reproj_px), 2), 'tilt_deg': round(float(self.tilt_deg), 1),
                'pose_quality': self.pose_quality}


def aruco_dictionary(name: str):
    return AD.dictionary_for(name)


def make_detector(dictionary, image_size=None, min_side_px=None, long_range: bool = True):
    """The reference detector (image_size / min_side_px are kept for old callers; size is gated in process)."""
    return AD.detector_for(dictionary, long_range, ADAPTIVE_WINDOW_MAX)


class MonoMarkerPerception:
    def __init__(self, cam: EstimatedCamera, marker_to_drone: dict, cfg: dict, yaw_offsets_deg: dict | None = None,
                 *, long_range: bool = True, full_every: int = 5, ambiguity_px: float = .35,
                 ambiguity_position_m: float = .015, prediction_s: float = .20, attitude_rate_deg_s: float = 720.,
                 max_range_m: float = 7.5, recovery_backoff_s: float = 1.0):
        self.cam = cam
        self.m2d = {int(k): v for k, v in marker_to_drone.items()}
        self.side = float(cfg['marker']['size_m'])
        self.lift = float(cfg['marker']['height_above_com_m'])
        p = cfg['perception']
        self.pixel_sigma = float(p['pixel_sigma'])
        self.min_side_px = float(p['min_side_px'])
        self.max_tilt = float(p['max_tilt_deg'])
        self.max_reproj = float(p['max_reproj_px'])
        hx, hy = cfg['arena']['size_x_m'] / 2.0, cfg['arena']['size_y_m'] / 2.0
        m = float(p['xy_margin_m'])
        self.xy_box = (-hx - m, hx + m, -hy - m, hy + m)
        self.z_range = (-float(p['z_margin_m']), float(cam.C[2]) - float(p['z_margin_m']))
        self.yaw_offset = {d: math.radians(float(v)) for d, v in (yaw_offsets_deg or {}).items()}
        self.floor_ids = {int(t['id']) for t in cfg['camera']['floor_tags']}
        self.dictionary = aruco_dictionary(cfg['marker']['dictionary'])
        self.long_range = bool(long_range)
        self.detector = make_detector(self.dictionary, long_range=self.long_range)
        self.contrast = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self.rectification = AD.Rectification.for_intrinsics(cam.intr)
        self.expected = sorted(set(self.m2d) | self.floor_ids)
        if full_every < 1:
            raise ValueError('full_every must be >= 1')
        self.full_every = int(full_every)
        self.ambiguity_px = float(ambiguity_px)
        self.ambiguity_position_m = float(ambiguity_position_m)
        self.prediction_s = float(prediction_s)
        self.attitude_rate = float(attitude_rate_deg_s)
        self.max_range = float(max_range_m)
        h = self.side / 2.0
        # ArUco corner order: top-left, top-right, bottom-right, bottom-left (marker frame: x right, y up, z out)
        self.obj = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
        self.K, self.D = cam.intr.K, cam.intr.D
        self.stats = PerceptionStats()
        self.last_floor_corners = {}
        self.history = {}            # marker id -> (t, 4x2 corners, pixel velocity)   (crop search)
        self.attitudes = {}          # marker id -> (t, R_world_marker)               (branch continuity)
        self.processed = 0
        self.last_t = None
        self.recovery_backoff_s = float(recovery_backoff_s)
        self.recovery_idle_until = -math.inf

    # ------------------------------------------------------------------------------------------- detection
    def _detect(self, image, now=None):
        """Detection dicts {id, corners (native px), center, duplicate}. now=None: one stateless full-frame pass."""
        if now is None:
            detections = AD.detect_markers(image, self.detector)
            missing = set(self.expected).difference(d['id'] for d in detections)
            if missing:
                detections += AD.recover_markers(image, self.detector, self.contrast, self.rectification, missing,
                                                 upscale=self.long_range)
            return detections
        now = float(now)
        if self.last_t is not None and now < self.last_t:       # capture clock went backwards: history is invalid
            self.history.clear()
            self.attitudes.clear()
            self.recovery_idle_until = -math.inf
        self.last_t = now
        detections = AD.search(image, self.detector, self.dictionary, self.expected, self.history, now,
                               self.processed % self.full_every == 0,
                               contrast=self.contrast if self.long_range else None, reread_first=False)
        missing = set(self.expected).difference(d['id'] for d in detections)
        recovery_due = self.processed % (self.full_every if self.long_range else 2) == 0
        if (missing and (recovery_due or (not self.long_range and missing.intersection(self.history)))
                and now >= self.recovery_idle_until):
            recovered = AD.recover_markers(image, self.detector, self.contrast, self.rectification, missing,
                                           upscale=self.long_range)
            detections += recovered
            # A full-frame CLAHE pass costs ~150-200 ms at 1080p. While it finds nothing (an expected marker is
            # simply out of view), repeat it at most every recovery_backoff_s instead of every full_every frames.
            self.recovery_idle_until = now if recovered else now + self.recovery_backoff_s
        self.processed += 1
        found = {d['id']: d for d in detections if d['id'] in self.expected}
        keep = .5 if self.long_range else .15
        history = {mid: entry for mid, entry in self.history.items() if mid not in found and now - entry[0] < keep}
        for mid, d in found.items():
            if not d['duplicate']:
                old = self.history.get(mid)
                speed = ((d['corners'] - old[1]).mean(axis=0) / max(.01, now - old[0]) if old else np.zeros(2))
                history[mid] = (now, d['corners'], speed)
        self.history = history
        return detections

    def _detect_safe(self, image, now=None):
        """_detect, but a failure in the tracking / recovery path drops back to one plain full-frame detection
        (the reference drops a failed frame and carries on; an exception here would stop the vision node)."""
        try:
            return self._detect(image, now)
        except (cv2.error, ValueError, TypeError, IndexError, AttributeError):
            self.stats.reject('detector_error')
            self.history.clear()
            return AD.detect_markers(image, self.detector)

    def detect(self, image, t_capture=None):
        """Raw ArUco detection -> [(marker id, 4x2 corners)]. Pass t_capture to use the crop tracking."""
        return [(d['id'], np.asarray(d['corners'], np.float64).reshape(4, 2))
                for d in self._detect_safe(image, t_capture)]

    # ------------------------------------------------------------------------------------------- pose
    def _marker_yaw(self, R):
        top = self.cam.R_cw.T @ R[:, 1]              # marker "up" (towards its top edge) in the world frame
        return math.atan2(top[1], top[0])

    def _tilt(self, R):
        up = float((self.cam.R_cw.T @ R[:, 2])[2])      # world-z part of the marker normal (1 = level)
        return math.degrees(math.acos(max(-1.0, min(1.0, up))))

    def _candidates(self, c4):
        """Valid IPPE (or iterative fallback) poses inside the camera range, best reprojection first."""
        ideal = AD.pose_pixels(c4, self.K, self.D)
        options = AD.square_pose(ideal, self.side, self.K, np.zeros(5), self.max_reproj, relative_error=.02)
        return options, [o for o in options if .15 <= o.translation[2] <= self.max_range]

    def _choose(self, mid, now, options):
        """Reference choose_pose with the level-flight prior in place of the stereo-depth check."""
        best_px = min(o.error for o in options)
        close = [o for o in options if o.error <= best_px + self.ambiguity_px]
        level_resolved = False
        if len(close) > 1:
            most_level = min(self._tilt(o.rotation) for o in close)
            if most_level <= self.max_tilt:
                narrowed = [o for o in close if self._tilt(o.rotation) <= most_level + LEVEL_MARGIN_DEG]
                level_resolved = len(narrowed) < len(close)
                close = narrowed
        choice = min(close, key=lambda o: o.error)
        if len(close) == 1:
            quality = ('single' if len(options) == 1 else
                       'level-resolved' if level_resolved else 'reprojection-resolved')
            return choice, quality, []
        others = [o for o in close if o is not choice]
        if all(AD.rotation_distance(choice.rotation, o.rotation) < SIMILAR_ROTATION_DEG for o in close):
            return choice, 'similar-candidates', others
        prior = self.attitudes.get(mid) if mid is not None else None
        if now is not None and prior is not None and 0 <= now - prior[0] <= self.prediction_s:
            world_from_camera = self.cam.R_cw.T
            ranked = sorted((AD.rotation_distance(prior[1], world_from_camera @ o.rotation), i)
                            for i, o in enumerate(close))
            angle, index = ranked[0]
            plausible = CONTINUITY_BASE_DEG + self.attitude_rate * (now - prior[0])
            if angle <= plausible and ranked[1][0] - angle >= CONTINUITY_MARGIN_DEG:
                return close[index], 'continuity-resolved', []
        return choice, 'ambiguous', others

    def _pose(self, c4):
        """Best planar pose of one marker: (R_marker_to_camera, t, reprojection error px, up) or None."""
        _, options = self._candidates(np.asarray(c4, float).reshape(4, 2))
        if not options:
            return None
        choice, _, _ = self._choose(None, None, options)
        R = choice.rotation
        return R, choice.translation, choice.error, float((self.cam.R_cw.T @ R[:, 2])[2])

    def _measure(self, ident, c4, t_capture, t_arrival):
        st = self.stats
        side_px = float(np.mean([np.linalg.norm(c4[i] - c4[(i + 1) % 4]) for i in range(4)]))
        if side_px < self.min_side_px:
            st.reject('too_small')
            return None
        solved, options = self._candidates(c4)
        if not solved:
            st.reject('unreliable_pose')
            return None
        if not options:
            st.reject('out_of_range')
            return None
        pose, quality, alternatives = self._choose(ident, t_capture, options)
        if any(np.linalg.norm(o.translation - pose.translation) > self.ambiguity_position_m for o in alternatives):
            st.reject('ambiguous_pose')
            return None
        known = quality != 'ambiguous'
        R, t, err = pose.rotation, pose.translation, pose.error
        # An unresolved attitude is not judged by the arbitrary branch: reject only if every branch is too tilted.
        tilt = self._tilt(R) if known else min(self._tilt(o.rotation) for o in [pose, *alternatives])
        if tilt > self.max_tilt:
            st.reject('tilt')
            return None
        drone = self.m2d[ident]
        Pw = self.cam.cam_to_world(t) - np.array([0.0, 0.0, self.lift])
        if not (self.xy_box[0] <= Pw[0] <= self.xy_box[1] and self.xy_box[2] <= Pw[1] <= self.xy_box[3]
                and self.z_range[0] <= Pw[2] <= self.z_range[1]):
            st.reject('outside_arena')
            return None
        Z = float(t[2])
        f = 0.5 * (self.cam.intr.fx + self.cam.intr.fy)
        sz = math.sqrt((Z * Z / (f * self.side) * self.pixel_sigma) ** 2 + self.cam.sigma_z_m ** 2)
        slope = math.hypot(t[0], t[1]) / Z
        sxy = math.sqrt((self.pixel_sigma * Z / f) ** 2 + (slope * sz) ** 2 + self.cam.sigma_xy_m ** 2)
        sigma = np.array([sxy, sxy, sz])
        if err > self.max_reproj:                    # accepted by the relaxed iterative-fallback limit
            sigma *= err / self.max_reproj
        yaw = yaw_sigma = None
        branch_yaws = [self._marker_yaw(o.rotation) for o in [pose, *alternatives]] if not known else []
        spread = max((abs(_wrap(a - b)) for a in branch_yaws for b in branch_yaws), default=0.0)
        if known or spread <= math.radians(YAW_AGREEMENT_DEG):
            # Ambiguous branches that agree on yaw differ only in which way the marker leans: the yaw is still
            # measured (same rule the reference applies to the position), with the spread added to its sigma.
            yaw = _wrap(self._marker_yaw(R) + self.yaw_offset.get(drone, 0.0))
            yaw_sigma = math.hypot(math.sqrt(2.0) * self.pixel_sigma / side_px, 0.5 * spread)
        if known:
            self.attitudes[ident] = (float(t_capture), self.cam.R_cw.T @ R)
        st.detections += 1
        return MonoMeasurement(
            drone, ident, float(t_capture), float(t_arrival), Pw, sigma,
            float(min(1.0, side_px / 20.0) * max(0.3, 1.0 - err / self.max_reproj)),
            yaw, yaw_sigma, side_px, err, tilt, np.asarray(AD.marker_center(c4)), c4, quality)

    def process(self, image, t_capture: float, t_arrival: float) -> list[MonoMeasurement]:
        st = self.stats
        st.frames += 1
        seen = {}
        for d in self._detect_safe(image, t_capture):
            seen.setdefault(d['id'], []).append(d)
        self.last_floor_corners = {i: np.asarray(v[0]['corners'], np.float64).reshape(4, 2)
                                   for i, v in seen.items()
                                   if i in self.floor_ids and len(v) == 1 and not v[0]['duplicate']}
        out = []
        for ident, group in seen.items():
            if ident in self.floor_ids:
                continue
            if ident not in self.m2d:
                st.unknown_ids[ident] = st.unknown_ids.get(ident, 0) + 1
                continue
            if len(group) != 1 or group[0]['duplicate']:
                st.reject('duplicate_id')
                continue
            m = self._measure(ident, np.asarray(group[0]['corners'], np.float64).reshape(4, 2), t_capture, t_arrival)
            if m is not None:
                out.append(m)
        return out

    def overlay(self, image, meas, width: int = 0):
        """Debug image: marker outlines, drone id, height and yaw arrow. Optionally resized to `width`."""
        img = image.copy() if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        for m in meas:
            c = m.corners_px.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [c], True, (0, 220, 0) if m.yaw is not None else (0, 180, 255), 2)
            centre = m.marker_uv
            tip = centre + (m.corners_px[:2].mean(0) - centre) * 2.2          # towards the marker's top edge
            if m.yaw is not None:
                cv2.arrowedLine(img, tuple(int(v) for v in centre), tuple(int(v) for v in tip), (0, 160, 255), 2)
            cv2.putText(img, f'{m.drone_id} z={m.position[2]:.2f}', (int(centre[0]) + 10, int(centre[1]) - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        if width and img.shape[1] > width:
            img = cv2.resize(img, (int(width), int(round(img.shape[0] * width / img.shape[1]))),
                             interpolation=cv2.INTER_AREA)
        return img


def render_scene(cam: EstimatedCamera, cfg: dict, drones: dict, background: int = 170, floor_tags=True):
    """Synthetic camera image for tests and bench runs: draw each marker where the camera model projects it.

    drones: {marker id: (x, y, z, yaw_rad)} = airframe centre and nose direction; the marker sits
    `height_above_com_m` higher, level. Uses the SAME camera model as the perception, so it validates the geometry
    code (projection, pose, yaw convention), not a real lens.
    """
    W, H = cam.intr.width, cam.intr.height
    img = np.full((H, W), background, np.uint8)
    dictionary = aruco_dictionary(cfg['marker']['dictionary'])
    rvec, _ = cv2.Rodrigues(np.asarray(cam.R_cw, float))
    tvec = (-np.asarray(cam.R_cw, float) @ np.asarray(cam.C, float)).reshape(3, 1)

    def paste(marker_id, centre, yaw, side):
        cells = 8                                   # 6 marker cells + 1 white quiet cell each side
        px = 40
        tex = np.full((cells * px, cells * px), 255, np.uint8)
        tex[px:-px, px:-px] = cv2.aruco.generateImageMarker(dictionary, int(marker_id), 6 * px)
        half = side * cells / 6.0 / 2.0
        c, s = math.cos(yaw), math.sin(yaw)
        # plate corners in the world: texture top edge faces the marker's "top" direction (yaw), z level
        fwd, right = np.array([c, s, 0.0]), np.array([s, -c, 0.0])
        world = np.array([centre + half * fwd - half * right, centre + half * fwd + half * right,
                          centre - half * fwd + half * right, centre - half * fwd - half * right])
        uv, _ = cv2.projectPoints(world, rvec, tvec, cam.intr.K, cam.intr.D)
        src = np.array([[0, 0], [tex.shape[1] - 1, 0], [tex.shape[1] - 1, tex.shape[0] - 1], [0, tex.shape[0] - 1]],
                       np.float32)
        Hm = cv2.getPerspectiveTransform(src, uv.reshape(4, 2).astype(np.float32))
        warped = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_AREA, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (W, H), flags=cv2.INTER_NEAREST, borderValue=0)
        img[mask > 0] = warped[mask > 0]

    if floor_tags:
        for t in cfg['camera']['floor_tags']:
            paste(t['id'], np.array([float(t['x']), float(t['y']), 0.0]), math.pi / 2,
                  float(cfg['camera']['floor_tag_size_m']))
    for marker_id, (x, y, z, yaw) in sorted(drones.items(), key=lambda kv: kv[1][2]):     # low drones first
        paste(marker_id, np.array([x, y, z + float(cfg['marker']['height_above_com_m'])]), yaw,
              float(cfg['marker']['size_m']))
    return img
