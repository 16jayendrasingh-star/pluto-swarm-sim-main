"""Finite-FOV synthetic overhead IMAGE -> actual OpenCV ArUco detection -> map XY.

This is an image-level test, not PyBullet rendering: the marker sprite is projected
into a raster image. Camera intrinsics/extrinsics, marker dimensions, and height
measurements are synthetic assumptions, not data from real Pluto hardware.
Never substitute the source positions for detection output in a vision test.

WHAT THIS FILE DOES:
  A small pinhole overhead camera model plus a real ArUco detection round trip: render markers into an
  image, detect them with OpenCV, and convert detections back to map X/Y.

HOW IT WORKS:
  CameraConfig holds intrinsics/pose and does project()/unproject() between world and pixels. ArucoImageCamera.render()
  draws marker sprites, detect() finds them and unprojects the centres using a height that must come from a
  SEPARATE sensor (never ground truth), and annotate() draws the results for debugging.
"""

from __future__ import annotations
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class CameraConfig:
    width: int = 1280
    height: int = 960
    camera_z_m: float = 5.0
    horizontal_fov_deg: float = 100.0
    center_x_m: float = 0.0
    center_y_m: float = 0.0
    marker_side_m: float = 0.16  # hypothetical; measure max printable marker on Pluto
    image_noise_sd: float = 0.0
    blur_kernel: int = 0

    @property
    def fx(self):
        return self.width / (2 * math.tan(math.radians(self.horizontal_fov_deg) / 2))

    @property
    def fy(self):
        return self.fx

    # Width/height of the floor area visible at a given altitude.
    def footprint(self, altitude_m: float):
        """World-width and height visible on plane at given altitude."""
        depth = self.camera_z_m - altitude_m
        if depth <= 0:
            raise ValueError('Camera must be above markers')
        return (self.width * depth / self.fx, self.height * depth / self.fy)

    # World point -> pixel coordinates.
    def project(self, xyz):
        x, y, z = map(float, xyz)
        depth = self.camera_z_m - z
        if depth <= 0:
            raise ValueError('Marker at/above camera')
        u = self.width / 2 + (x - self.center_x_m) * self.fx / depth
        v = self.height / 2 - (y - self.center_y_m) * self.fy / depth
        pixel_side = self.marker_side_m * self.fx / depth
        return (u, v, pixel_side)

    # Pixel + estimated height -> world X/Y.
    def unproject(self, uv, z_est_m):
        u, v = map(float, uv)
        d = self.camera_z_m - float(z_est_m)
        return np.array(
            [
                self.center_x_m + (u - self.width / 2) * d / self.fx,
                self.center_y_m - (v - self.height / 2) * d / self.fy,
            ],
            float,
        )

    # XY rectangle fully visible at an altitude (minus a safety buffer).
    def visible_bounds(self, altitude_m, buffer_m=0.0):
        w, h = self.footprint(altitude_m)
        return (
            self.center_x_m - w / 2 + buffer_m,
            self.center_x_m + w / 2 - buffer_m,
            self.center_y_m - h / 2 + buffer_m,
            self.center_y_m + h / 2 - buffer_m,
        )

    # True if a circle of given radius stays inside the camera view.
    def covers_circle(self, center, radius, z_max_m, buffer_m=0.0):
        w, h = self.footprint(z_max_m)
        cx, cy = center
        return (
            abs(cx - self.center_x_m) + radius + buffer_m <= w / 2
            and abs(cy - self.center_y_m) + radius + buffer_m <= h / 2
        )


class ArucoImageCamera:
    """Render one overhead marker per drone and actually detect it in the image.

    Drone IDs are NOT supplied by detection automatically. The caller passes the
    documented physical marker ID -> drone radio ID mapping obtained at preflight.
    """

    def __init__(self, cfg=CameraConfig()):
        import cv2

        if not hasattr(cv2, 'aruco'):
            raise RuntimeError('Install opencv-contrib-python with ArUco support')
        self.cv2 = cv2
        self.cfg = cfg
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, cv2.aruco.DetectorParameters())
        self.marker_templates = {i: cv2.aruco.generateImageMarker(self.dictionary, i, 192) for i in range(50)}

    # Draw one marker per drone at its (x, y, z) into a synthetic image.
    def render(self, marker_id_to_xyz, seed=0):
        cv2 = self.cv2
        c = self.cfg
        image = np.full((c.height, c.width), 232, dtype=np.uint8)
        projections = {}
        for marker_id, pos in marker_id_to_xyz.items():
            u, v, side = c.project(pos)
            # A 2-cell white margin avoids merging the border with dark backgrounds.
            side_px = max(1, int(round(side)))
            pad = max(2, int(round(side_px * 0.18)))
            u0 = int(round(u - side_px / 2))
            v0 = int(round(v - side_px / 2))
            projections[marker_id] = dict(
                uv=[u, v],
                side_px=side,
                inside=(
                    u0 - pad >= 0 and v0 - pad >= 0 and u0 + side_px + pad < c.width and v0 + side_px + pad < c.height
                ),
            )
            if not projections[marker_id]['inside']:
                continue
            image[v0 - pad : v0 + side_px + pad, u0 - pad : u0 + side_px + pad] = 255
            marker = cv2.resize(
                self.marker_templates[int(marker_id)], (side_px, side_px), interpolation=cv2.INTER_NEAREST
            )
            image[v0 : v0 + side_px, u0 : u0 + side_px] = marker
        if c.blur_kernel > 1:
            kernel = c.blur_kernel if c.blur_kernel % 2 else c.blur_kernel + 1
            image = cv2.GaussianBlur(image, (kernel, kernel), 0)
        if c.image_noise_sd:
            rng = np.random.default_rng(seed)
            image = np.clip(image.astype(float) + rng.normal(0, c.image_noise_sd, image.shape), 0, 255).astype(np.uint8)
        return image, projections

    # Run the OpenCV detector and return map-frame XY per drone using externally supplied heights.
    def detect(self, image, heights_by_marker_id, marker_to_drone):
        """z must come from a separate sensor/estimator, NEVER ground-truth plant z.

        For validation, the caller can use synthetic height samples that mimic
        barometer readings; their error contributes to XY reprojection error.
        """
        corners, ids, rejected = self.detector.detectMarkers(image)
        detections = {}
        unknown = []
        if ids is None:
            return detections, unknown
        for ident, c in zip(ids.flatten().tolist(), corners):
            if ident not in marker_to_drone or ident not in heights_by_marker_id:
                unknown.append(int(ident))
                continue
            uv = np.mean(np.asarray(c).reshape(4, 2), axis=0)
            xy = self.cfg.unproject(uv, heights_by_marker_id[ident])
            detections[marker_to_drone[ident]] = dict(
                marker_id=ident, xy_m=xy, uv=uv, corners_px=np.asarray(c).reshape(4, 2)
            )
        return detections, unknown

    # Overlay detections on the image for visual debugging.
    def annotate(self, image, detections):
        img = self.cv2.cvtColor(image, self.cv2.COLOR_GRAY2BGR)
        for d, det in detections.items():
            corners = det['corners_px'].astype(np.int32).reshape(-1, 1, 2)
            self.cv2.polylines(img, [corners], True, (0, 170, 0), 2)
            uv = det['uv'].astype(int)
            self.cv2.putText(img, d, tuple(uv + [7, -8]), self.cv2.FONT_HERSHEY_SIMPLEX, 0.52, (10, 70, 160), 2)
        return img
