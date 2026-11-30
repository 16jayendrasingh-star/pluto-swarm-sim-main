"""RGB-only marker perception: ArUco corners -> pixel RAY + marker-size RANGE per drone (no depth image).

Built on the existing monocular pipeline (hardware/mono_perception.py: same ArUco detector, IPPE_SQUARE pose,
rejection rules) which is imported, not modified. What is new is the OUTPUT. The old pipeline returns one world point
(camera-frame translation -> world); its x/y inherit the weak range axis. Here the pose is split into

    ray     origin C (camera centre, world), unit direction d to the marker centre, angular sigma  ~ sigma_px / f
    range   rho = |t|, sigma_rho = rho^2 / (f * side) * sigma_px   (marker apparent size; tilt / reprojection inflated)

and the legacy `position` / `sigma` fields are still filled in, so the detections message stays a superset of what the
RGB-D estimator and the supervisor already read.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares

from swarm_v4.hardware.mono_perception import MonoMarkerPerception, MonoMeasurement
from swarm_v4.state_layer.rgbd_perception import EstimatedCamera

# Empirical factors from the Monte-Carlo in tools/rgb_estimator_bench.py (solvePnP IPPE on noisy corners):
# the analytic 1-corner formulas are optimistic / pessimistic by these amounts.
RANGE_SIGMA_FACTOR = 1.0
ANG_SIGMA_FACTOR = 1.0
LEVEL_TILT_BUDGET_DEG = 3.0         # the level-plane assumption is wrong by about this much in normal flight


@dataclass
class RgbMeasurement(MonoMeasurement):
    origin: np.ndarray = None          # camera centre in the world
    direction: np.ndarray = None       # unit vector camera -> marker centre (world)
    sigma_ang: float = 0.0             # angular 1-sigma of the direction [rad]
    range_m: float = 0.0               # |camera -> marker centre|
    sigma_range_m: float = 0.0
    lift_m: float = 0.0

    def as_detection(self) -> dict:
        d = super().as_detection()
        d['ray'] = {'o': [float(v) for v in self.origin], 'd': [float(v) for v in self.direction],
                    'sigma_ang': float(self.sigma_ang), 'range_m': float(self.range_m),
                    'sigma_range_m': float(self.sigma_range_m), 'lift_m': float(self.lift_m)}
        return d


def make_cfg(marker_side_m: float, lift_m: float, arena_x_m: float, arena_y_m: float, *, dictionary='DICT_4X4_50',
             pixel_sigma=0.35, min_side_px=10.0, max_tilt_deg=40.0, max_reproj_px=2.5, xy_margin_m=0.6,
             z_margin_m=0.6, floor_tag_ids=()) -> dict:
    """The config dict MonoMarkerPerception expects, built from the few numbers that matter."""
    return {'marker': {'size_m': marker_side_m, 'height_above_com_m': lift_m, 'dictionary': dictionary},
            'perception': {'pixel_sigma': pixel_sigma, 'min_side_px': min_side_px, 'max_tilt_deg': max_tilt_deg,
                           'max_reproj_px': max_reproj_px, 'xy_margin_m': xy_margin_m, 'z_margin_m': z_margin_m},
            'arena': {'size_x_m': arena_x_m, 'size_y_m': arena_y_m},
            'camera': {'floor_tags': [{'id': int(i)} for i in floor_tag_ids]}}


class RgbMarkerPerception(MonoMarkerPerception):
    """MonoMarkerPerception + level-plane constrained pose fit and ray/range output.

    Why a constrained fit: IPPE solves for a free 3-D orientation. For a marker only ~20-40 px wide the tilt is poorly
    determined, noise makes |tilt| look larger than it is, and the fitted range then comes out too SHORT (measured:
    -3.6 cm mean at 0.3 px corner noise, 20 px marker, 4 m range; bias grows with noise). Drones fly nearly level, so the
    marker plane normal is taken as vertical (a few degrees of error is budgeted into the range sigma) and only the
    centre (3) and the rotation about the normal (1) are fitted. The covariance comes from the fit Jacobian.
    """

    def _seed(self, c4):
        """Closed-form starting point (marker centre in the world, yaw) from the corners alone: used when IPPE is degenerate
        (it fails for a marker exactly on the optical axis facing the camera)."""
        cam = self.cam
        ctr = c4.mean(0)
        ray = cam.pixel_to_ray(ctr.reshape(1, 2))[0]
        side_px = float(np.mean([np.linalg.norm(c4[i] - c4[(i + 1) % 4]) for i in range(4)]))
        f = 0.5 * (cam.intr.fx + cam.intr.fy)
        z = f * self.side / max(side_px, 1e-6)
        t0 = np.array([ray[0] * z, ray[1] * z, z])
        top_px = 0.5 * (c4[0] + c4[1]) - 0.5 * (c4[2] + c4[3])           # bottom edge -> top edge, in the image
        top_w = cam.R_cw.T @ np.array([top_px[0], top_px[1], 0.0])
        return cam.cam_to_world(t0), math.atan2(top_w[1], top_w[0])

    def _fit_level(self, c4, P0, psi0):
        """Least-squares (x, y, z of the marker centre in the WORLD, yaw about vertical) on the 4 corners."""
        cam = self.cam
        Rcw = np.asarray(cam.R_cw, float)
        C = np.asarray(cam.C, float)
        rvec, _ = cv2.Rodrigues(Rcw)
        tvec = (-Rcw @ C).reshape(3, 1)
        K, D = self.K, self.D
        obj = self.obj
        meas = np.asarray(c4, float).reshape(4, 2)

        def corners_world(th):
            c, s = math.cos(th[3]), math.sin(th[3])
            # marker frame: x right, y up (towards the top edge, direction psi); level plane
            Rm = np.array([[s, c, 0.0], [-c, s, 0.0], [0.0, 0.0, 1.0]])
            return th[:3] + obj @ Rm.T

        def resid(th):
            uv, _ = cv2.projectPoints(corners_world(th), rvec, tvec, K, D)
            return (uv.reshape(4, 2) - meas).ravel()

        # yaw convention: R[:,1] (top edge) = (cos psi, sin psi, 0)  ->  Rm = [[s, c],[-c, s]] columns x=(s,-c), y=(c,s)
        th0 = np.array([P0[0], P0[1], P0[2], psi0])
        sol = least_squares(resid, th0, method='lm', x_scale=[0.05, 0.05, 0.05, 0.05], max_nfev=60)
        th = sol.x
        r = sol.fun
        J = sol.jac
        dof = max(8 - 4, 1)
        rms = float(math.sqrt(np.sum(r ** 2) / 8.0))
        try:
            cov = np.linalg.inv(J.T @ J)               # per unit pixel variance
        except np.linalg.LinAlgError:
            return None
        return th, rms, cov[:3, :3], dof

    def measure_corners(self, ident: int, c4: np.ndarray, t_capture: float, t_arrival: float):
        """One marker's 4 image corners -> RgbMeasurement (or None, with the reason counted in self.stats)."""
        st = self.stats
        if ident not in self.m2d:
            st.unknown_ids[ident] = st.unknown_ids.get(ident, 0) + 1
            return None
        c4 = np.asarray(c4, float).reshape(4, 2)
        side_px = float(np.mean([np.linalg.norm(c4[i] - c4[(i + 1) % 4]) for i in range(4)]))
        if side_px < self.min_side_px:
            st.reject('too_small')
            return None
        pose = self._pose(c4)                                   # free IPPE pose: seeds the fit, gives the legacy point
        ok_pose = (pose is not None and all(np.all(np.isfinite(v)) for v in (pose[0], pose[1]))
                   and pose[3] > 0.3 and pose[2] < 6.0)
        if ok_pose:
            R, t, _, up = pose
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, up))))
            P0 = self.cam.cam_to_world(t)
            top = self.cam.R_cw.T @ R[:, 1]
            psi0 = math.atan2(top[1], top[0])
        else:                                                   # IPPE degenerate / failed: closed-form seed
            R, t, tilt = None, None, 0.0
            P0, psi0 = self._seed(c4)
        if tilt > 60.0:
            st.reject('tilt')
            return None
        fit = self._fit_level(c4, P0, psi0)
        if fit is None:
            st.reject('no_pose')
            return None
        th, rms, cov_unit, _ = fit
        if rms > self.max_reproj:
            st.reject('reprojection')
            return None
        Pw = (self.cam.cam_to_world(t) if t is not None else th[:3]) - np.array([0.0, 0.0, self.lift])   # legacy point
        if not (self.xy_box[0] <= Pw[0] <= self.xy_box[1] and self.xy_box[2] <= Pw[1] <= self.xy_box[3]
                and self.z_range[0] <= Pw[2] <= self.z_range[1]):
            st.reject('outside_arena')
            return None
        drone = self.m2d[ident]
        marker = th[:3]
        rel = marker - np.asarray(self.cam.C, float)
        rho = float(np.linalg.norm(rel))
        d_world = rel / rho
        cov = cov_unit * self.pixel_sigma ** 2                              # metric covariance of the marker centre
        sig_r2 = float(d_world @ cov @ d_world)
        perp = cov - sig_r2 * np.outer(d_world, d_world)
        sig_t2 = float(np.trace(perp)) / 2.0                                # tangential variance per axis
        tilt_budget = math.radians(max(LEVEL_TILT_BUDGET_DEG, 0.5 * tilt))
        sig_r2 += (rho * (1.0 - math.cos(tilt_budget))) ** 2
        infl = 1.0 + rms / max(self.max_reproj, 1e-6)
        sigma_range = RANGE_SIGMA_FACTOR * math.sqrt(sig_r2) * infl
        sigma_ang = ANG_SIGMA_FACTOR * math.sqrt(sig_t2) / rho * infl
        f = 0.5 * (self.cam.intr.fx + self.cam.intr.fy)
        tc = t if t is not None else self.cam.R_cw @ (th[:3] - np.asarray(self.cam.C, float))
        Z = float(tc[2])
        sz = math.sqrt((Z * Z / (f * self.side) * self.pixel_sigma) ** 2 + self.cam.sigma_z_m ** 2)
        slope = math.hypot(tc[0], tc[1]) / max(Z, 1e-6)
        sxy = math.sqrt((self.pixel_sigma * Z / f) ** 2 + (slope * sz) ** 2 + self.cam.sigma_xy_m ** 2)
        yaw = (psi0 if R is None else math.atan2(*(self.cam.R_cw.T @ R[:, 1])[1::-1])) + self.yaw_offset.get(drone, 0.0)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        st.detections += 1
        return RgbMeasurement(
            drone, ident, float(t_capture), float(t_arrival), Pw, np.array([sxy, sxy, sz]),
            float(min(1.0, side_px / 20.0) * max(0.3, 1.0 - rms / self.max_reproj)),
            yaw, math.sqrt(2.0) * self.pixel_sigma / side_px, side_px, rms, tilt, c4.mean(0), c4,
            origin=np.asarray(self.cam.C, float).copy(), direction=d_world, sigma_ang=sigma_ang, range_m=rho,
            sigma_range_m=sigma_range, lift_m=float(self.lift))

    def process(self, image, t_capture: float, t_arrival: float):
        st = self.stats
        st.frames += 1
        seen = {}
        for ident, c4 in self.detect(image, t_capture):
            seen.setdefault(ident, []).append(c4)
        self.last_floor_corners = {i: v[0] for i, v in seen.items() if i in self.floor_ids and len(v) == 1}
        out = []
        for ident, group in seen.items():
            if ident in self.floor_ids:
                continue
            if ident in self.m2d and len(group) != 1:
                st.reject('duplicate_id')
                continue
            m = self.measure_corners(ident, group[0], t_capture, t_arrival)
            if m is not None:
                out.append(m)
        return out
