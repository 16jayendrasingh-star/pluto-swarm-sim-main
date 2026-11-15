"""Perspective-warped ArUco sprites -> raster frame -> OpenCV detector.

Truth state is input ONLY to the image renderer, never to detector/unprojection or
SwarmFusion. This is a deterministic raster camera, NOT Gazebo optics / ISP.

WHAT THIS FILE DOES:
  Draws what the overhead camera would see: each drone's ArUco marker, warped by perspective into a
  grey-scale image, with blur and noise, ready for the real OpenCV detector.

HOW IT WORKS:
  PhysicalMarkerCamera.render_bodies() projects each marker's 4 corners (using the drone's true position and
  tilt) into pixels, skips markers cut off by the image border, warps the marker sprite into that quad, then
  adds blur/noise. Truth is used only here, to draw the picture - never by the detector.
"""

from __future__ import annotations
import numpy as np
from .marker_vision import ArucoImageCamera, CameraConfig
from .rigid_body import rotation


class PhysicalMarkerCamera(ArucoImageCamera):
    # Render all drone markers into one camera image; returns (image, visible marker corner pixels).
    def render_bodies(self, bodies, marker_ids, seed=0):
        cv2 = self.cv2
        c = self.cfg
        frame = np.full((c.height, c.width), 230, dtype=np.uint8)
        visible = {}
        for drone_id, body in bodies.items():
            marker_id = marker_ids[drone_id]
            half = c.marker_side_m / 2
            local = np.array(
                [
                    [-half, half, body.q.marker_height_above_com_m],
                    [half, half, body.q.marker_height_above_com_m],
                    [half, -half, body.q.marker_height_above_com_m],
                    [-half, -half, body.q.marker_height_above_com_m],
                ]
            )
            corners = local @ rotation(body.angles).T + body.p
            try:
                uv = np.array([c.project(pt)[:2] for pt in corners], np.float32)
            except ValueError:
                continue
            # Reject clipping: real camera loses part of the marker.
            if (
                np.any(uv[:, 0] < 8)
                or np.any(uv[:, 0] > c.width - 8)
                or np.any(uv[:, 1] < 8)
                or np.any(uv[:, 1] > c.height - 8)
            ):
                continue
            minx = max(0, int(np.floor(uv[:, 0].min())) - 4)
            maxx = min(c.width, int(np.ceil(uv[:, 0].max())) + 5)
            miny = max(0, int(np.floor(uv[:, 1].min())) - 4)
            maxy = min(c.height, int(np.ceil(uv[:, 1].max())) + 5)
            if maxx <= minx or maxy <= miny:
                continue
            sprite = self.marker_templates[marker_id]
            size = sprite.shape[0]
            src = np.array([[0, 0], [size - 1, 0], [size - 1, size - 1], [0, size - 1]], np.float32)
            dst = uv - np.array([minx, miny], np.float32)
            H = cv2.getPerspectiveTransform(src, dst)
            roi = frame[miny:maxy, minx:maxx]
            # Distinct white quiet-zone, marker black border and perspective geometry.
            cv2.fillConvexPoly(roi, dst.astype(np.int32), 255)
            warped = cv2.warpPerspective(
                sprite,
                H,
                (maxx - minx, maxy - miny),
                flags=cv2.INTER_NEAREST,
                borderMode=cv2.BORDER_CONSTANT,
                borderValue=255,
            )
            mask = np.zeros_like(roi, dtype=np.uint8)
            cv2.fillConvexPoly(mask, dst.astype(np.int32), 255)
            roi[mask > 0] = warped[mask > 0]
            visible[drone_id] = uv.tolist()
        if c.blur_kernel > 1:
            kernel = c.blur_kernel | 1
            frame = cv2.GaussianBlur(frame, (kernel, kernel), 0)
        if c.image_noise_sd > 0:
            rng = np.random.default_rng(seed)
            frame = np.clip(frame.astype(float) + rng.normal(0, c.image_noise_sd, frame.shape), 0, 255).astype(np.uint8)
        return frame, visible
