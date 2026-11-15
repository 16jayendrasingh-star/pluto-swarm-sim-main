"""Marker perception from ONE RGB camera (no depth image): ArUco -> world position and yaw of each drone.

The simulator's perception reads range from a depth image. A webcam has none, so range comes from the marker's
known physical size: cv2.solvePnP (IPPE_SQUARE) on the four corners gives the marker centre in the camera frame.

  position   camera-frame centre -> world with the camera pose, minus the marker's height above the airframe centre
  sigma      range from marker size is the weak axis:  sigma_Z = Z^2 / (f * side) * pixel_sigma
             (a 6 cm marker 2.7 m away at f = 1400 px: about 4 cm). The estimator also fuses each drone's own
             barometer for height, so the camera's z only has to anchor the baro bias.
             sigma_xy = pixel noise + (off-axis ray slope * sigma_Z) + camera calibration error
  yaw        direction of the marker's TOP edge in the world frame + the drone's marker_yaw_offset_deg
             (convention: the marker's top edge faces the drone's nose)

A planar square has two mirror-image pose solutions when it is small in the image. Drones fly close to level, so
the solution whose normal points most nearly straight up is taken; the centre position barely differs between them.

Rejected (and counted) instead of guessed: unknown ids, an id seen twice in one frame, markers that are too small,
too tilted, badly reprojected, or outside the arena volume.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from swarm_v4.state_layer import cv_aruco_compat  # noqa: F401  (OpenCV 4.6 ArUco API adapters)
from swarm_v4.state_layer.rgbd_perception import EstimatedCamera, PerceptionStats


@dataclass
class MonoMeasurement:
    drone_id: str
    marker_id: int
    t_capture: float
    t_arrival: float
    position: np.ndarray       # airframe centre, world frame [m]
    sigma: np.ndarray          # 1-sigma x, y, z [m]
    quality: float
    yaw: float                 # nose direction in the world frame [rad]
    yaw_sigma: float
    side_px: float
    reproj_px: float
    tilt_deg: float
    marker_uv: np.ndarray
    corners_px: np.ndarray

    def as_detection(self) -> dict:
        """The /swarm/perception/detections entry (same keys as the RGB-D pipeline, plus yaw)."""
        return {'drone_id': self.drone_id, 'marker_id': int(self.marker_id),
                'position': [float(v) for v in self.position], 'sigma': [float(v) for v in self.sigma],
                'quality': float(self.quality), 'n_depth_px': 0, 'yaw': float(self.yaw),
                'yaw_sigma': float(self.yaw_sigma), 'side_px': round(float(self.side_px), 1),
                'reproj_px': round(float(self.reproj_px), 2), 'tilt_deg': round(float(self.tilt_deg), 1)}


def aruco_dictionary(name: str):
    if not hasattr(cv2.aruco, name):
        raise ValueError(f'unknown ArUco dictionary {name!r}')
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def make_detector(dictionary, image_size, min_side_px: float):
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 3                   # markers are only ~25-40 px: keep the window small
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 23
    params.adaptiveThreshWinSizeStep = 4
    # smallest marker considered: perimeter relative to the larger image side
    params.minMarkerPerimeterRate = max(0.005, 4.0 * float(min_side_px) / float(max(image_size)))
    params.minCornerDistanceRate = 0.02
    return cv2.aruco.ArucoDetector(dictionary, params)


class MonoMarkerPerception:
    def __init__(self, cam: EstimatedCamera, marker_to_drone: dict, cfg: dict, yaw_offsets_deg: dict | None = None):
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
        self.detector = make_detector(self.dictionary, (cam.intr.width, cam.intr.height), self.min_side_px)
        h = self.side / 2.0
        # ArUco corner order: top-left, top-right, bottom-right, bottom-left (marker frame: x right, y up, z out)
        self.obj = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
        self.K, self.D = cam.intr.K, cam.intr.D
        self.stats = PerceptionStats()
        self.last_floor_corners = {}

    def detect(self, image):
        """Raw ArUco detection -> [(marker id, 4x2 corners)]."""
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2).astype(np.float64)) for c, i in zip(corners, np.asarray(ids).ravel())]

    def _pose(self, c4):
        """Best planar pose of one marker: (R_marker_to_camera, t, reprojection error px) or None."""
        try:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(self.obj, c4.reshape(4, 1, 2), self.K, self.D,
                                                        flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error:
            return None
        if not n:
            return None
        best = None
        errs = np.asarray(errs, float).ravel() if errs is not None else np.zeros(n)
        floor = float(np.min(errs)) if len(errs) else 0.0
        for k in range(n):
            R, _ = cv2.Rodrigues(rvecs[k])
            t = np.asarray(tvecs[k], float).ravel()
            if t[2] <= 0 or not np.all(np.isfinite(t)):
                continue
            err = float(errs[k]) if k < len(errs) else 0.0
            if err > max(2.0 * floor, floor + 0.5):
                continue                      # clearly the worse of the two mirror solutions
            up = float((self.cam.R_cw.T @ R[:, 2])[2])      # world-z part of the marker normal (1 = level)
            if best is None or up > best[3]:
                best = (R, t, err, up)
        return best

    def process(self, image, t_capture: float, t_arrival: float) -> list[MonoMeasurement]:
        st = self.stats
        st.frames += 1
        found = self.detect(image)
        seen = {}
        for ident, c4 in found:
            seen.setdefault(ident, []).append(c4)
        self.last_floor_corners = {i: v[0] for i, v in seen.items() if i in self.floor_ids and len(v) == 1}
        out = []
        for ident, group in seen.items():
            if ident in self.floor_ids:
                continue
            if ident not in self.m2d:
                st.unknown_ids[ident] = st.unknown_ids.get(ident, 0) + 1
                continue
            if len(group) != 1:
                st.reject('duplicate_id')
                continue
            c4 = group[0]
            side_px = float(np.mean([np.linalg.norm(c4[i] - c4[(i + 1) % 4]) for i in range(4)]))
            if side_px < self.min_side_px:
                st.reject('too_small')
                continue
            pose = self._pose(c4)
            if pose is None:
                st.reject('no_pose')
                continue
            R, t, err, up = pose
            if err > self.max_reproj:
                st.reject('reprojection')
                continue
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, up))))
            if tilt > self.max_tilt:
                st.reject('tilt')
                continue
            drone = self.m2d[ident]
            Pw = self.cam.cam_to_world(t) - np.array([0.0, 0.0, self.lift])
            if not (self.xy_box[0] <= Pw[0] <= self.xy_box[1] and self.xy_box[2] <= Pw[1] <= self.xy_box[3]
                    and self.z_range[0] <= Pw[2] <= self.z_range[1]):
                st.reject('outside_arena')
                continue
            Z = float(t[2])
            f = 0.5 * (self.cam.intr.fx + self.cam.intr.fy)
            sz = math.sqrt((Z * Z / (f * self.side) * self.pixel_sigma) ** 2 + self.cam.sigma_z_m ** 2)
            slope = math.hypot(t[0], t[1]) / Z
            sxy = math.sqrt((self.pixel_sigma * Z / f) ** 2 + (slope * sz) ** 2 + self.cam.sigma_xy_m ** 2)
            top = self.cam.R_cw.T @ R[:, 1]              # marker "up" (towards its top edge) in the world frame
            yaw = math.atan2(top[1], top[0]) + self.yaw_offset.get(drone, 0.0)
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            out.append(MonoMeasurement(
                drone, ident, float(t_capture), float(t_arrival), Pw, np.array([sxy, sxy, sz]),
                float(min(1.0, side_px / 20.0) * max(0.3, 1.0 - err / self.max_reproj)),
                yaw, math.sqrt(2.0) * self.pixel_sigma / side_px, side_px, err, tilt, c4.mean(0), c4))
            st.detections += 1
        return out

    def overlay(self, image, meas, width: int = 0):
        """Debug image: marker outlines, drone id, height and yaw arrow. Optionally resized to `width`."""
        img = image.copy() if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        for m in meas:
            c = m.corners_px.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(img, [c], True, (0, 220, 0), 2)
            centre = m.marker_uv
            tip = centre + (m.corners_px[:2].mean(0) - centre) * 2.2          # towards the marker's top edge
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
